#!/usr/bin/env python3
"""Planificador global A* sobre la grilla de ocupación. Python puro + numpy.

Resuelve lo que la evasión reactiva no puede: trampas en U, pasillos que doblan,
habitaciones con una sola puerta. Se replanifica cada `nav.replan_period`
segundos con el mapa que se va construyendo, así que el camino mejora a medida
que el dron ve más.

Detalles que importan:

- Se planifica a una resolución más gruesa que el mapa (`plan.resolution`) y
  sólo en una ventana alrededor de inicio y objetivo: A* en Python sobre la
  grilla completa a 0.15 m sería demasiado lento para la Jetson.
- Los obstáculos se inflan `inflation_radius` (radio del dron + margen) y
  además hay un costo suave hasta `cost_radius`: el camino prefiere ir por el
  medio de un pasillo en vez de rozar una pared.
- Lo desconocido se puede cruzar pero cuesta más (`unknown_penalty`): es la
  hipótesis optimista que necesita la exploración. Si resulta haber una pared,
  la próxima replanificación la esquiva.
- Si el dron ya está dentro de la zona inflada (pasa al bordear de cerca), se
  arranca desde la celda libre más cercana en vez de fallar.
- La distancia a los obstáculos se mide en la grilla FINA (la del mapa) y
  recién después se baja a la gruesa: medirla entre celdas gruesas "comía"
  hasta media celda de cada lado de una puerta, y con inflado 0.9 m el ancho
  mínimo de paso era ~2.4 m. Ahora es ≈ 2·(inflation_radius + resolution/2).
"""

import heapq
import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

SQRT2 = math.sqrt(2.0)
_MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


@dataclass
class PlanResult:
    path: list = field(default_factory=list)   # [(n, e), ...] incluyendo inicio y objetivo
    ok: bool = False
    reason: str = ''
    expansions: int = 0
    goal_adjusted: bool = False
    narrow: bool = False      # el camino pasa por un hueco más angosto que el margen del VFH
    clearance: float = float('inf')   # m: distancia mínima a un obstáculo a lo largo del camino


def _dilate(mask):
    out = mask.copy()
    out[1:, :] |= mask[:-1, :]
    out[:-1, :] |= mask[1:, :]
    out[:, 1:] |= mask[:, :-1]
    out[:, :-1] |= mask[:, 1:]
    return out


def _dilate8(mask):
    out = _dilate(mask)
    out[1:, 1:] |= mask[:-1, :-1]
    out[1:, :-1] |= mask[:-1, 1:]
    out[:-1, 1:] |= mask[1:, :-1]
    out[:-1, :-1] |= mask[1:, 1:]
    return out


def distance_cells(occupied, max_cells):
    """Distancia aproximada (en celdas) a la celda ocupada más cercana.

    Dilataciones alternando vecindad 4 y 8: da un octógono, bastante parecido a
    la distancia euclídea y sin necesitar scipy.
    """
    dist = np.full(occupied.shape, np.inf)
    frontier = occupied.copy()
    dist[frontier] = 0.0
    for k in range(1, max_cells + 1):
        grown = _dilate8(frontier) if k % 2 else _dilate(frontier)
        new = grown & ~np.isfinite(dist)
        dist[new] = k
        frontier = grown
        if not np.any(new):
            break
    return dist


def _path_length(path):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:-1], path[1:]))


class GridPlanner:

    def __init__(self, resolution=0.3, inflation_radius=0.65, cost_radius=2.0,
                 proximity_weight=2.0, unknown_penalty=0.5, occupied_threshold=65,
                 max_expansions=60000, window_margin=12.0, goal_tolerance=1.5,
                 narrow_inflation_radius=0.0, narrow_clearance=0.0):
        self.resolution = float(resolution)
        self.inflation_radius = float(inflation_radius)
        self.cost_radius = max(float(cost_radius), self.inflation_radius)
        self.proximity_weight = float(proximity_weight)
        self.unknown_penalty = float(unknown_penalty)
        self.occupied_threshold = int(occupied_threshold)
        self.max_expansions = int(max_expansions)
        self.window_margin = float(window_margin)
        self.goal_tolerance = float(goal_tolerance)
        # Segundo intento con un margen mínimo (radio del dron + poco) cuando no
        # hay camino con el normal: puertas y pasillos angostos. La misión cruza
        # esos tramos más despacio y con la evasión ajustada (`PlanResult.narrow`).
        self.narrow_inflation_radius = float(narrow_inflation_radius)
        # Despeje (m, desde el centro del dron) por debajo del cual un camino
        # cuenta como "paso angosto": el radio + margen de la evasión reactiva.
        self.narrow_clearance = float(narrow_clearance)

    # ------------------------------------------------------------------
    def _window(self, snapshot, start, goal):
        """Recorte de la grilla alrededor de inicio y objetivo, a resolución gruesa.

        Lo que cae fuera de la grilla cuenta como desconocido: el objetivo puede
        estar en una zona que todavía nadie vio.
        """
        factor = max(1, int(round(self.resolution / snapshot.resolution)))
        res = snapshot.resolution * factor
        n0 = min(start[0], goal[0]) - self.window_margin
        e0 = min(start[1], goal[1]) - self.window_margin
        n1 = max(start[0], goal[0]) + self.window_margin
        e1 = max(start[1], goal[1]) + self.window_margin
        # Alinear al grillado fino para que las celdas gruesas coincidan con el mapa.
        r0 = int(math.floor((n0 - snapshot.origin_n) / snapshot.resolution))
        c0 = int(math.floor((e0 - snapshot.origin_e) / snapshot.resolution))
        rows = int(math.ceil((n1 - n0) / res)) * factor
        cols = int(math.ceil((e1 - e0) / res)) * factor
        fine = np.full((rows, cols), -1, dtype=np.int16)
        vr0, vc0 = max(0, r0), max(0, c0)
        vr1 = min(snapshot.values.shape[0], r0 + rows)
        vc1 = min(snapshot.values.shape[1], c0 + cols)
        if vr0 < vr1 and vc0 < vc1:
            fine[vr0 - r0:vr1 - r0, vc0 - c0:vc1 - c0] = snapshot.values[vr0:vr1, vc0:vc1]
        shape = (rows // factor, factor, cols // factor, factor)
        occupied = (fine >= self.occupied_threshold).reshape(shape).any(axis=(1, 3))
        unknown = (fine < 0).reshape(shape).all(axis=(1, 3))
        origin_n = snapshot.origin_n + r0 * snapshot.resolution
        origin_e = snapshot.origin_e + c0 * snapshot.resolution
        self._fine = (fine >= self.occupied_threshold, factor, snapshot.resolution)
        return occupied, unknown, origin_n, origin_e, res

    def _clearance(self, occupied, res):
        """Distancia (m) de cada celda gruesa al obstáculo más cercano, medida
        en la grilla fina: mínimo del bloque más media celda gruesa (≈ la
        distancia desde el centro de la celda)."""
        fine_occ, factor, fine_res = self._fine
        if factor <= 1:
            return distance_cells(occupied, int(math.ceil(self.cost_radius / res)) + 1) * res
        dist = distance_cells(fine_occ, int(math.ceil(self.cost_radius / fine_res)) + 2) * fine_res
        rows, cols = occupied.shape
        block = dist.reshape(rows, factor, cols, factor).min(axis=(1, 3))
        out = block + res / 2.0
        out[occupied] = 0.0
        return out

    def plan(self, snapshot, start_ne, goal_ne):
        result = self._plan(snapshot, start_ne, goal_ne, self.inflation_radius)
        if result.ok and result.clearance < self.narrow_clearance:
            # El camino normal existe pero pasa por un hueco más angosto que lo
            # que pide la evasión reactiva: sin avisarle, el VFH ve el hueco
            # tapado y el dron oscila frente a él (QA 2b, puerta de 1.5 m).
            result.narrow = True
        narrow = self.narrow_inflation_radius
        if not (0.0 < narrow < self.inflation_radius):
            return result
        straight = math.hypot(goal_ne[0] - start_ne[0], goal_ne[1] - start_ne[1])
        # Probar el paso angosto si no hay camino, o si el camino normal es un
        # rodeo largo (una pared de 60 m con una puerta de 1.5 m en el medio):
        # si no, el modo angosto se prende y se apaga entre replanificaciones.
        detour = result.ok and _path_length(result.path) > 1.5 * straight + 3.0
        if result.ok and not detour:
            return result
        squeezed = self._plan(snapshot, start_ne, goal_ne, narrow)
        if squeezed.ok and (not result.ok
                            or _path_length(squeezed.path) < 0.6 * _path_length(result.path)):
            squeezed.narrow = True
            squeezed.reason = 'ok (paso angosto)'
            return squeezed
        return result

    def _plan(self, snapshot, start_ne, goal_ne, inflation):
        start_ne = (float(start_ne[0]), float(start_ne[1]))
        goal_ne = (float(goal_ne[0]), float(goal_ne[1]))
        occupied, unknown, on, oe, res = self._window(snapshot, start_ne, goal_ne)
        rows, cols = occupied.shape

        infl_cells = int(math.ceil(inflation / res))
        dist = self._clearance(occupied, res)
        blocked = dist < inflation
        proximity = np.clip((self.cost_radius - dist) / max(self.cost_radius - inflation, 1e-3),
                            0.0, 1.0) * self.proximity_weight
        proximity[~np.isfinite(dist)] = 0.0
        step_cost = 1.0 + proximity + np.where(unknown, self.unknown_penalty, 0.0)

        def cell(p):
            return (int(math.floor((p[0] - on) / res)), int(math.floor((p[1] - oe) / res)))

        def center(rc):
            return (on + (rc[0] + 0.5) * res, oe + (rc[1] + 0.5) * res)

        start = cell(start_ne)
        goal = cell(goal_ne)
        result = PlanResult()
        if not (0 <= start[0] < rows and 0 <= start[1] < cols):
            result.reason = 'inicio fuera de la ventana'
            return result

        prefix = []
        if blocked[start]:
            escape = self._nearest_free(blocked, occupied, start, max(infl_cells * 3, 4))
            if escape is None:
                result.reason = 'el dron está rodeado de obstáculos inflados'
                return result
            prefix = [start_ne]
            start = escape

        if blocked[goal]:
            moved = self._nearest_free(blocked, None, goal,
                                       int(math.ceil(self.goal_tolerance / res)))
            if moved is None:
                result.reason = 'el objetivo está dentro de un obstáculo'
                return result
            goal = moved
            result.goal_adjusted = True

        came_from, expansions = self._astar(blocked, step_cost, start, goal)
        result.expansions = expansions
        if goal not in came_from:
            result.reason = ('sin camino' if expansions < self.max_expansions
                             else f'búsqueda cortada a {self.max_expansions} expansiones')
            return result

        cells = []
        node = goal
        while node is not None:
            cells.append(node)
            node = came_from[node]
        cells.reverse()
        cells = self._shortcut(cells, blocked, unknown)
        path = prefix + [start_ne if not prefix else center(cells[0])]
        path += [center(rc) for rc in cells[1:-1]]
        path.append(goal_ne if not result.goal_adjusted else center(cells[-1]))
        result.path = path
        result.ok = True
        result.reason = 'ok'
        # Despeje mínimo a lo largo del camino, contando sólo los PASOS: puntos
        # con obstáculo a los dos lados (una puerta, un pasillo angosto). Un
        # camino que bordea una sola pared no es un paso angosto; si se lo
        # tratara así, la evasión bajaría sus márgenes junto a cualquier pared.
        clear = math.inf
        reach = int(math.ceil((self.narrow_clearance + 0.3) / res)) if self.narrow_clearance > 0 else 0
        for idx, (a, b) in enumerate(zip(cells[:-1], cells[1:])):
            steps = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) * 2 + 1
            rr = np.rint(np.linspace(a[0], b[0], steps)).astype(int)
            cc = np.rint(np.linspace(a[1], b[1], steps)).astype(int)
            if idx == 0:   # el dron puede arrancar ya cerca de algo
                rr, cc = rr[steps // 3:], cc[steps // 3:]
            if rr.size == 0 or reach == 0:
                continue
            seg = np.array([b[0] - a[0], b[1] - a[1]], dtype=float)
            norm = float(np.hypot(*seg))
            if norm < 1e-9:
                continue
            perp = np.array([-seg[1], seg[0]]) / norm
            for r, c in zip(rr, cc):
                if dist[r, c] >= self.narrow_clearance:
                    continue
                sides = []
                for sign in (1.0, -1.0):
                    hit = False
                    for k in range(1, reach + 1):
                        pr = int(round(r + sign * perp[0] * k))
                        pc = int(round(c + sign * perp[1] * k))
                        if not (0 <= pr < rows and 0 <= pc < cols):
                            break
                        if occupied[pr, pc]:
                            hit = True
                            break
                    sides.append(hit)
                if all(sides):
                    clear = min(clear, float(dist[r, c]))
        result.clearance = clear
        return result

    def _nearest_free(self, blocked, passable, origin, max_radius):
        """BFS a la celda no bloqueada más cercana (atravesando sólo `passable`)."""
        rows, cols = blocked.shape
        seen = {origin}
        queue = deque([(origin, 0)])
        while queue:
            (r, c), depth = queue.popleft()
            if not blocked[r, c]:
                return (r, c)
            if depth >= max_radius:
                continue
            for dr, dc, _ in _MOVES:
                nr, nc = r + dr, c + dc
                if 0 <= nr < rows and 0 <= nc < cols and (nr, nc) not in seen:
                    if passable is not None and passable[nr, nc]:
                        continue
                    seen.add((nr, nc))
                    queue.append(((nr, nc), depth + 1))
        return None

    def _astar(self, blocked, step_cost, start, goal):
        rows, cols = blocked.shape
        g = {start: 0.0}
        came_from = {start: None}
        heap = [(0.0, 0.0, start)]
        closed = set()
        expansions = 0
        gr, gc = goal
        while heap:
            _, cost, node = heapq.heappop(heap)
            if node in closed:
                continue
            if node == goal:
                break
            closed.add(node)
            expansions += 1
            if expansions >= self.max_expansions:
                break
            r, c = node
            for dr, dc, length in _MOVES:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < rows and 0 <= nc < cols) or blocked[nr, nc]:
                    continue
                if dr and dc and (blocked[r + dr, c] or blocked[r, c + dc]):
                    continue    # no cortar esquinas en diagonal
                new_cost = cost + length * step_cost[nr, nc]
                if new_cost < g.get((nr, nc), math.inf):
                    g[(nr, nc)] = new_cost
                    came_from[(nr, nc)] = node
                    dr_h, dc_h = abs(nr - gr), abs(nc - gc)
                    h = (dr_h + dc_h) + (SQRT2 - 2.0) * min(dr_h, dc_h)
                    heapq.heappush(heap, (new_cost + h, new_cost, (nr, nc)))
        return came_from, expansions

    def _line_free(self, a, b, blocked, unknown):
        steps = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) * 2 + 1
        rr = np.rint(np.linspace(a[0], b[0], steps)).astype(int)
        cc = np.rint(np.linspace(a[1], b[1], steps)).astype(int)
        # El atajo no puede cruzar obstáculos ni meterse más en lo desconocido
        # que el camino original (si no, se perdería el costo de lo desconocido).
        return not np.any(blocked[rr, cc]) and not np.any(unknown[rr, cc] & ~unknown[a] & ~unknown[b])

    def _shortcut(self, cells, blocked, unknown):
        if len(cells) <= 2:
            return cells
        out = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self._line_free(cells[i], cells[j], blocked, unknown):
                j -= 1
            out.append(cells[j])
            i = j
        return out


def _project_on_path(pts, pos):
    """Tramo `i` y fracción `t` del punto del camino más cercano al dron."""
    best_i, best_t, best_d = 0, 0.0, math.inf
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        ab = b - a
        denom = float(ab @ ab)
        t = 0.0 if denom < 1e-9 else min(1.0, max(0.0, float((pos - a) @ ab) / denom))
        d = float(np.hypot(*(a + t * ab - pos)))
        if d < best_d:
            best_i, best_t, best_d = i, t, d
    return best_i, best_t


def path_lookahead(path, position_ne, lookahead):
    """Punto del camino a `lookahead` metros por delante de la proyección del dron."""
    if not path:
        return None
    if len(path) == 1:
        return path[0]
    pts = np.asarray(path, dtype=float)
    best_i, best_t = _project_on_path(pts, np.asarray(position_ne, dtype=float))
    remaining = lookahead
    point = pts[best_i] + best_t * (pts[best_i + 1] - pts[best_i])
    i = best_i
    while i < len(pts) - 1:
        seg_end = pts[i + 1]
        seg = float(np.hypot(*(seg_end - point)))
        if seg >= remaining:
            direction = (seg_end - point) / max(seg, 1e-9)
            return tuple(point + direction * remaining)
        remaining -= seg
        point = seg_end
        i += 1
    return tuple(pts[-1])


# ----------------------------------------------------------------------
# Ruta sobre un mapa ya escaneado: se valida ENTERA antes de despegar
# ----------------------------------------------------------------------
# Libre conocido: el mapa previo sembrado deja lo libre en ~27 % y lo dudoso
# (camino recorrido, bordes vistos una vez) en 50 %.
ROUTE_FREE_VALUE = 49
ROUTE_REJECTIONS = {
    'sin_mapa': 'no hay mapa: cargar un mapa guardado primero',
    'sin_puntos': 'la ruta no tiene puntos',
    'no_finito': 'el punto {i} no es un número válido',
    'geocerca': 'el punto {i} ({n:.1f}, {e:.1f}) queda fuera de la geocerca',
    'desconocido': 'el punto {i} ({n:.1f}, {e:.1f}) cae en una zona sin mapear',
    'ocupado': 'el punto {i} ({n:.1f}, {e:.1f}) cae sobre una pared u obstáculo',
    'pegado': ('el punto {i} ({n:.1f}, {e:.1f}) está a menos de {margen:.2f} m de un '
               'obstáculo: el dron no entra'),
    'inalcanzable': 'no hay camino hasta el punto {i} ({n:.1f}, {e:.1f}): {motivo}',
    'zona_sin_mapear': ('el camino hasta el punto {i} pasa {pct:.0f} % por zona sin mapear '
                        '(máximo {max_pct:.0f} %)'),
}


@dataclass
class RouteCheck:
    ok: bool
    message: str
    legs: list = field(default_factory=list)   # un camino A* [(n, e), ...] por tramo
    length: float = 0.0                         # m en total
    failed_index: int = -1                      # punto que no pasó (-1 = ninguno)

    def path(self):
        """Todos los tramos unidos, para dibujarlos en el panel."""
        out = []
        for leg in self.legs:
            out.extend(leg if not out else leg[1:])
        return out


def _reject(key, index=-1, **values):
    return RouteCheck(ok=False, message=ROUTE_REJECTIONS[key].format(i=index, **values),
                      failed_index=index)


def unknown_fraction(snapshot, path):
    """Fracción del largo del camino que pasa por celdas desconocidas."""
    if len(path) < 2:
        return 0.0
    pts = np.asarray(path, dtype=float)
    step = snapshot.resolution / 2.0
    samples = []
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(2, int(math.ceil(float(np.hypot(*(b - a))) / step)))
        samples.append(a + np.linspace(0.0, 1.0, n)[:, None] * (b - a))
    pts = np.vstack(samples)
    unknown = sum(1 for n, e in pts if snapshot.value_at(n, e) < 0)
    return unknown / len(pts)


def validate_route(planner, snapshot, start_ne, points_ne, fence=None,
                   max_unknown_fraction=0.25):
    """¿Se puede volar esta ruta sobre el mapa que hay? Antes de despegar.

    Cada punto tiene que caer en espacio libre CONOCIDO, a más del inflado del
    A* de cualquier obstáculo, dentro de la geocerca (n0, e0, n1, e1
    absolutos) y alcanzable desde el anterior por un camino que no pase
    mayormente por zona sin mapear. El primer tramo sale de `start_ne`.
    El primer problema encontrado se devuelve como mensaje para el usuario.
    """
    if snapshot is None:
        return _reject('sin_mapa')
    if not points_ne:
        return _reject('sin_puntos')
    legs, total, previous = [], 0.0, (float(start_ne[0]), float(start_ne[1]))
    for i, point in enumerate(points_ne):
        try:
            n, e = float(point[0]), float(point[1])
        except (TypeError, ValueError, IndexError):
            return _reject('no_finito', i)
        if not (math.isfinite(n) and math.isfinite(e)):
            return _reject('no_finito', i)
        if fence is not None and not (fence[0] <= n <= fence[2] and fence[1] <= e <= fence[3]):
            return _reject('geocerca', i, n=n, e=e)
        value = snapshot.value_at(n, e)
        if value < 0:
            return _reject('desconocido', i, n=n, e=e)
        if value > ROUTE_FREE_VALUE:
            return _reject('ocupado', i, n=n, e=e)
        result = planner.plan(snapshot, previous, (n, e))
        if not result.ok:
            return _reject('inalcanzable', i, n=n, e=e, motivo=result.reason)
        if result.goal_adjusted:
            return _reject('pegado', i, n=n, e=e, margen=planner.inflation_radius)
        fraction = unknown_fraction(snapshot, result.path)
        if fraction > max_unknown_fraction:
            return _reject('zona_sin_mapear', i, pct=100 * fraction,
                           max_pct=100 * max_unknown_fraction)
        legs.append([(float(p[0]), float(p[1])) for p in result.path])
        total += _path_length(result.path)
        previous = (n, e)
    return RouteCheck(ok=True, message=f'ruta válida: {len(points_ne)} puntos, {total:.1f} m',
                      legs=legs, length=total)


def path_remaining_length(path, position_ne):
    """Metros que faltan por el camino, desde la proyección del dron hasta el
    final, más lo que el dron está corrido del camino.

    Sirve para medir el progreso: cuando el camino rodea una pared (volver al
    despegue por la puerta), la distancia en línea recta al objetivo CRECE
    aunque el dron avance bien, y la misión lo daba por trabado."""
    pts = np.asarray(path, dtype=float)
    pos = np.asarray(position_ne, dtype=float)
    if len(pts) == 1:
        return float(np.hypot(*(pts[0] - pos)))
    i, t = _project_on_path(pts, pos)
    point = pts[i] + t * (pts[i + 1] - pts[i])
    rest = np.diff(np.vstack([point, pts[i + 1:]]), axis=0)
    return float(np.hypot(*(point - pos)) + np.hypot(rest[:, 0], rest[:, 1]).sum())
