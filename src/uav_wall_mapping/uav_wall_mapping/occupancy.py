#!/usr/bin/env python3
"""Grilla de ocupación 2D (log-odds) y mapa 3D de vóxeles. Python puro + numpy.

La grilla 2D es el "plano" que se dibuja: cada celda guarda la evidencia
acumulada de que hay algo sólido en la franja de alturas configurada
(`map.min_height`..`map.max_height`). Proyectar toda esa franja a 2D es lo que
hace que una pared irregular (con salientes, inclinada, con huecos a distintas
alturas) quede dibujada con su huella completa y no sólo con el corte a la
altura de vuelo.

Indexado: `log_odds[fila, columna]` con fila = norte y columna = este. Así el
array aplanado en orden C es exactamente el `data` de un `nav_msgs/OccupancyGrid`
en ENU (filas = y = norte, columnas = x = este), sin transponer nada.
"""

import math
from dataclasses import dataclass

import numpy as np


# "Impactos" que se le dan a una celda ocupada del mapa previo: muchos, para
# que el olvido de lo efímero (`forget_transient`, <= 10 impactos) no la borre.
# La vacían los rayos que la atraviesan, como a cualquier otra.
PRIOR_HIT_COUNT = 1000


def logit(p):
    return math.log(p / (1.0 - p))


@dataclass
class GridSnapshot:
    """Foto inmutable de la grilla, en el formato de `nav_msgs/OccupancyGrid`.

    `values`: int8 (filas=norte, columnas=este); -1 desconocido, 0..100 ocupado.
    Es lo que consume la misión (planificador y exploración): la arma tanto el
    mapper (directo, en las pruebas) como el nodo de misión (desde el tópico /map).
    """

    values: np.ndarray
    resolution: float
    origin_n: float
    origin_e: float
    stamp: float = 0.0

    @property
    def shape(self):
        return self.values.shape

    def world_to_cell(self, north, east):
        return (int(math.floor((north - self.origin_n) / self.resolution)),
                int(math.floor((east - self.origin_e) / self.resolution)))

    def cell_to_world(self, row, col):
        return (self.origin_n + (row + 0.5) * self.resolution,
                self.origin_e + (col + 0.5) * self.resolution)

    def in_bounds(self, row, col):
        return 0 <= row < self.values.shape[0] and 0 <= col < self.values.shape[1]

    def value_at(self, north, east):
        row, col = self.world_to_cell(north, east)
        if not self.in_bounds(row, col):
            return -1
        return int(self.values[row, col])


class OccupancyGrid2D:
    """Grilla log-odds que crece sola a medida que el dron explora."""

    def __init__(self, resolution=0.15, initial_size=40.0, max_size=400.0,
                 hit_logodds=0.85, miss_logodds=-0.4, min_logodds=-2.0,
                 max_logodds=3.5, occupied_threshold=0.65, free_threshold=0.35,
                 grow_step=10.0, occupied_miss_scale=0.3, weak_protect_sec=2.0,
                 pass_over_margin=0.05):
        self.resolution = float(resolution)
        self.max_cells = int(math.ceil(max_size / self.resolution))
        self.grow_cells = max(1, int(math.ceil(grow_step / self.resolution)))
        self.hit = float(hit_logodds)
        self.miss = float(miss_logodds)
        self.min_l = float(min_logodds)
        self.max_l = float(max_logodds)
        self.occ_l = logit(occupied_threshold)
        self.free_l = logit(free_threshold)
        # Una celda ya confirmada como ocupada se vacía más despacio. En una
        # grilla 2D que proyecta una franja de alturas, un rayo que pasa POR
        # ENCIMA de un objeto bajo (una caja de 1.5 m con el dron a 2.5 m) o
        # rasante a una pared lejana atraviesa celdas que sí están ocupadas. Sin
        # esto, los objetos bajos y las paredes vistas de costado se borran.
        self.occupied_miss_scale = float(occupied_miss_scale)
        # s durante los que un rayo "sin eco" no vacía una celda con impactos
        # (ver `update`, `weak_ends_ne`).
        self.weak_protect_sec = float(weak_protect_sec)
        # m: un rayo que en esa celda iba más de esto POR ENCIMA del punto más
        # alto que se vio ahí no la vacía. Un lidar con -7° de campo hacia
        # abajo deja de ver una caja de 1.2 m a menos de ~4 m (con el dron a
        # 1.6 m): sus haces pasan por arriba y chocan la pared del fondo. Sin
        # esto la caja se borraba del mapa justo cuando el dron se acercaba, la
        # evasión dejaba de verla y el dron pasaba por encima a 0.4 m (caso 16).
        # <= 0 = desactivado (comportamiento anterior).
        self.pass_over_margin = float(pass_over_margin)

        cells = max(2, int(math.ceil(initial_size / self.resolution)))
        cells = min(cells, self.max_cells)
        half = cells * self.resolution / 2.0
        # El origen se alinea a la resolución para que la celda de un punto no
        # dependa de cuándo creció la grilla.
        self.origin_n = math.floor(-half / self.resolution) * self.resolution
        self.origin_e = self.origin_n
        self.log_odds = np.zeros((cells, cells), dtype=np.float32)
        self.known = np.zeros((cells, cells), dtype=bool)
        # Suma de las direcciones (horizontales, unitarias) desde las que el
        # sensor vio cada celda ocupada. Le dice al extractor de paredes de qué
        # lado de una pared está cada celda (ver walls.py).
        self.view = np.zeros((cells, cells, 2), dtype=np.float32)
        # Para el olvido de lo efímero: cuántas nubes tuvieron un impacto en la
        # celda (saturado) y cuándo fue el último.
        self.hit_count = np.zeros((cells, cells), dtype=np.int16)
        self.last_hit = np.full((cells, cells), -np.inf, dtype=np.float64)
        # Altura (sobre el despegue) del impacto más alto de cada celda.
        self.top = np.full((cells, cells), -np.inf, dtype=np.float32)
        self.dropped_points = 0

    # ------------------------------------------------------------------
    # Índices
    # ------------------------------------------------------------------
    @property
    def shape(self):
        return self.log_odds.shape

    def to_cells(self, points_ne):
        pts = np.asarray(points_ne, dtype=float).reshape(-1, 2)
        rows = np.floor((pts[:, 0] - self.origin_n) / self.resolution).astype(np.int64)
        cols = np.floor((pts[:, 1] - self.origin_e) / self.resolution).astype(np.int64)
        return rows, cols

    def cell_centers(self, rows, cols):
        return np.column_stack((self.origin_n + (np.asarray(rows) + 0.5) * self.resolution,
                                self.origin_e + (np.asarray(cols) + 0.5) * self.resolution))

    def ensure_contains(self, points_ne, margin=2.0):
        """Agranda la grilla para que entren estos puntos (con margen).

        Crece de a `grow_step` metros para no realocar en cada nube, y nunca
        más allá de `max_size`: lo que quede afuera se descarta (y se cuenta en
        `dropped_points`) en vez de llenar la RAM de la Jetson.
        """
        pts = np.asarray(points_ne, dtype=float).reshape(-1, 2)
        if pts.shape[0] == 0:
            return
        rows, cols = self.to_cells(pts)
        m = int(math.ceil(margin / self.resolution))
        need_top = max(0, -(int(rows.min()) - m))
        need_left = max(0, -(int(cols.min()) - m))
        need_bottom = max(0, int(rows.max()) + m + 1 - self.shape[0])
        need_right = max(0, int(cols.max()) + m + 1 - self.shape[1])
        if not (need_top or need_left or need_bottom or need_right):
            return

        def chunk(n):
            return 0 if n == 0 else int(math.ceil(n / self.grow_cells)) * self.grow_cells

        top, left, bottom, right = chunk(need_top), chunk(need_left), chunk(need_bottom), chunk(need_right)
        # Respetar el tamaño máximo recortando el crecimiento.
        while self.shape[0] + top + bottom > self.max_cells and (top or bottom):
            if bottom >= top and bottom > 0:
                bottom = max(0, bottom - self.grow_cells)
            else:
                top = max(0, top - self.grow_cells)
        while self.shape[1] + left + right > self.max_cells and (left or right):
            if right >= left and right > 0:
                right = max(0, right - self.grow_cells)
            else:
                left = max(0, left - self.grow_cells)
        if not (top or left or bottom or right):
            return
        self.log_odds = np.pad(self.log_odds, ((top, bottom), (left, right)))
        self.known = np.pad(self.known, ((top, bottom), (left, right)))
        self.view = np.pad(self.view, ((top, bottom), (left, right), (0, 0)))
        self.hit_count = np.pad(self.hit_count, ((top, bottom), (left, right)))
        self.last_hit = np.pad(self.last_hit, ((top, bottom), (left, right)),
                               constant_values=-np.inf)
        self.top = np.pad(self.top, ((top, bottom), (left, right)), constant_values=-np.inf)
        self.origin_n -= top * self.resolution
        self.origin_e -= left * self.resolution

    # ------------------------------------------------------------------
    # Actualización
    # ------------------------------------------------------------------
    def update(self, sensor_ne, hits_ne, ray_ends_ne, stamp=None, weak_ends_ne=None,
               hit_heights=None, sensor_height=None, end_heights=None):
        """Integra una observación.

        `hits_ne`: puntos sólidos (N, 2) -> sus celdas suben hacia "ocupado".
        `ray_ends_ne`: extremos (M, 2) de los rayos de espacio libre; todas las
        celdas entre el sensor y cada extremo (sin incluirlo) bajan hacia
        "libre". Cada celda se actualiza una sola vez por observación aunque
        la crucen muchos rayos: si no, una celda cerca del dron se vaciaría
        cien veces más rápido que una lejana.

        Alturas (opcionales, metros sobre el despegue): `hit_heights` (N,) de
        cada impacto, `sensor_height` y `end_heights` (M,) del impacto que
        define cada rayo con eco. Con ellas un rayo no vacía las celdas que
        cruzó por encima de lo que se vio ahí (`pass_over_margin`); un rayo sin
        eco se toma a la altura del sensor.
        """
        sensor = np.asarray(sensor_ne, dtype=float).reshape(2)
        hits = np.asarray(hits_ne, dtype=float).reshape(-1, 2)
        ends = np.asarray(ray_ends_ne, dtype=float).reshape(-1, 2)
        weak_in = (np.zeros((0, 2)) if weak_ends_ne is None
                   else np.asarray(weak_ends_ne, dtype=float).reshape(-1, 2))
        if hits.shape[0] == 0 and ends.shape[0] == 0 and weak_in.shape[0] == 0:
            return
        self.ensure_contains(np.vstack((hits, ends, weak_in, sensor[None, :])))

        hit_all = self._flat_in_bounds(hits, count_dropped=True)
        hit_flat = np.unique(hit_all)
        if hit_all.size:
            rel = hits - sensor
            norm = np.hypot(rel[:, 0], rel[:, 1])
            units = rel / np.maximum(norm, 1e-6)[:, None]
            rows, cols = self.to_cells(hits)
            ok = (rows >= 0) & (rows < self.shape[0]) & (cols >= 0) & (cols < self.shape[1])
            view = self.view.reshape(-1, 2)
            np.add.at(view, hit_all, units[ok].astype(np.float32))
            if hit_heights is not None:
                h = np.asarray(hit_heights, dtype=np.float32).reshape(-1)[ok]
                np.maximum.at(self.top.reshape(-1), hit_all, h)

        heights_on = (self.pass_over_margin > 0.0 and sensor_height is not None
                      and math.isfinite(float(sensor_height)))

        if ends.shape[0]:
            if heights_on:
                # Altura del rayo en cada celda: recto del sensor al impacto
                # (sin la altura del impacto, horizontal a la del sensor).
                eh = (np.full(ends.shape[0], float(sensor_height)) if end_heights is None
                      else np.asarray(end_heights, dtype=float).reshape(-1))
                eh = np.where(np.isfinite(eh), eh, float(sensor_height))
                free_flat, floor = self._ray_cells(sensor, ends, float(sensor_height), eh)
                free_flat = self._drop_passed_over(free_flat, floor)
            else:
                free_flat = self._ray_cells(sensor, ends)
            if hit_flat.size:
                free_flat = np.setdiff1d(free_flat, hit_flat, assume_unique=True)
            if free_flat.size:
                lo = self.log_odds.reshape(-1)
                current = lo[free_flat]
                miss = np.where(current >= self.occ_l, self.miss * self.occupied_miss_scale, self.miss)
                lo[free_flat] = np.clip(current + miss, self.min_l, self.max_l)
                self.known.reshape(-1)[free_flat] = True

        weak = (np.zeros((0, 2)) if weak_ends_ne is None
                else np.asarray(weak_ends_ne, dtype=float).reshape(-1, 2))
        if weak.shape[0]:
            # Rayos "sin retorno": sólo vacían celdas sin evidencia de ocupación
            # (log-odds <= 0). Un sector sin eco no prueba que no haya nada: un
            # cable fino visto de vez en cuando, una superficie oscura o un vidrio
            # no devuelven eco en cada escaneo, y sin esto se borraban del mapa
            # entre dos detecciones (caso QA 1d_cable_fase: el dron chocaba).
            if heights_on:
                weak_flat, floor = self._ray_cells(sensor, weak, float(sensor_height),
                                                   np.full(weak.shape[0], float(sensor_height)))
                weak_flat = self._drop_passed_over(weak_flat, floor)
            else:
                weak_flat = self._ray_cells(sensor, weak)
            if hit_flat.size:
                weak_flat = np.setdiff1d(weak_flat, hit_flat, assume_unique=True)
            if weak_flat.size:
                lo = self.log_odds.reshape(-1)
                current = lo[weak_flat]
                # Una celda con impactos recientes (< `weak_protect_sec`) no se
                # toca: el cable intermitente se re-detecta cada pocas décimas.
                # Pasado ese tiempo sin re-confirmación, el rayo sin eco la vacía
                # normal: así una persona o una caja que se fue no queda como
                # fantasma bloqueando el camino.
                recent = np.zeros(weak_flat.shape, dtype=bool)
                if stamp is not None:
                    recent = self.last_hit.reshape(-1)[weak_flat] >= float(stamp) - self.weak_protect_sec
                lo[weak_flat] = np.where(recent & (current > 0.0), current,
                                         np.clip(current + self.miss, self.min_l, self.max_l))
                self.known.reshape(-1)[weak_flat] = True

        if hit_flat.size:
            lo = self.log_odds.reshape(-1)
            lo[hit_flat] = np.clip(lo[hit_flat] + self.hit, self.min_l, self.max_l)
            self.known.reshape(-1)[hit_flat] = True
            counts = self.hit_count.reshape(-1)
            counts[hit_flat] = np.minimum(counts[hit_flat] + 1, 30000)
            if stamp is not None:
                self.last_hit.reshape(-1)[hit_flat] = float(stamp)

    def mark_traversed(self, center_ne, radius):
        """Marca como conocidas (neutras) las celdas DESCONOCIDAS a menos de
        `radius` del punto: es espacio por el que el dron pasó, así que no hay
        nada sólido. Las celdas ya observadas no se tocan (nunca borra un
        obstáculo). Sin esto, con una cámara de 87° y alcance mínimo de 0.3 m,
        lo que queda pegado al dron nunca se ve y la exploración vuelve una y
        otra vez a esas "fronteras" junto a su propio camino (QA 9c). Es lo
        que hacen voxblox (esfera de 1-1.5 m) y el entorno de CMU.
        """
        if radius <= 0.0:
            return
        center = np.asarray(center_ne, dtype=float).reshape(2)
        self.ensure_contains(np.array([center - radius, center + radius]))
        r = int(math.ceil(radius / self.resolution))
        rows, cols = self.to_cells(center[None, :])
        r0, c0 = int(rows[0]), int(cols[0])
        rr0, rr1 = max(0, r0 - r), min(self.shape[0], r0 + r + 1)
        cc0, cc1 = max(0, c0 - r), min(self.shape[1], c0 + r + 1)
        if rr0 >= rr1 or cc0 >= cc1:
            return
        gr, gc = np.mgrid[rr0:rr1, cc0:cc1]
        centers = self.cell_centers(gr.reshape(-1), gc.reshape(-1))
        inside = (np.hypot(centers[:, 0] - center[0], centers[:, 1] - center[1]) <= radius
                  ).reshape(gr.shape)
        known = self.known[rr0:rr1, cc0:cc1]
        target = inside & ~known
        self.log_odds[rr0:rr1, cc0:cc1][target] = 0.0
        known[target] = True

    def seed(self, origin_n, origin_e, logodds, known, top=None, views=None):
        """Escribe un mapa previo en las celdas que los sensores todavía no vieron.

        `logodds`/`known`/`top` vienen alineados al grillado de esta grilla
        (`prior_map.resample`), con su esquina en (`origin_n`, `origin_e`).
        `views`: (K, 4) n, e, vista_n, vista_e de las celdas ocupadas, para que
        el extractor sepa de qué lado se vio cada pared. Lo ya visto en vivo no
        se toca: el sensor manda. Las celdas ocupadas sembradas no son
        "efímeras" (`forget_transient`): se las da por vistas muchas veces.
        Devuelve cuántas celdas sembró.
        """
        logodds = np.asarray(logodds, dtype=np.float32)
        rows, cols = logodds.shape
        res = self.resolution
        self.ensure_contains(np.array([[origin_n, origin_e],
                                       [origin_n + rows * res, origin_e + cols * res]]),
                             margin=res)
        r0 = int(round((origin_n - self.origin_n) / res))
        c0 = int(round((origin_e - self.origin_e) / res))
        rr0, cc0 = max(0, r0), max(0, c0)
        rr1, cc1 = min(self.shape[0], r0 + rows), min(self.shape[1], c0 + cols)
        if rr0 >= rr1 or cc0 >= cc1:
            return 0
        src = (slice(rr0 - r0, rr1 - r0), slice(cc0 - c0, cc1 - c0))
        dst = (slice(rr0, rr1), slice(cc0, cc1))
        target = np.asarray(known, dtype=bool)[src] & ~self.known[dst]
        self.log_odds[dst][target] = logodds[src][target]
        self.known[dst][target] = True
        occupied = target & (logodds[src] >= self.occ_l)
        self.hit_count[dst][occupied] = PRIOR_HIT_COUNT
        if top is not None:
            self.top[dst][target] = np.asarray(top, dtype=np.float32)[src][target]
        if views is not None and len(views):
            v = np.asarray(views, dtype=float).reshape(-1, 4)
            vr, vc = self.to_cells(v[:, :2])
            ok = (vr >= 0) & (vr < self.shape[0]) & (vc >= 0) & (vc < self.shape[1])
            vr, vc, v = vr[ok], vc[ok], v[ok]
            fresh = self.hit_count[vr, vc] == PRIOR_HIT_COUNT
            self.view[vr[fresh], vc[fresh]] = v[fresh, 2:4].astype(np.float32)
        return int(np.count_nonzero(target))

    def forget_transient(self, now, max_age, max_hits, center_ne=None, radius=None):
        """Olvida (vuelve a desconocido) celdas ocupadas que se vieron pocas
        veces (`hit_count` <= max_hits) y hace más de `max_age` s, a menos de
        `radius` m de `center_ne` (donde el sensor las seguiría viendo si
        estuvieran: una pared vista de pasada lejos no se toca).

        Es lo que deja un obstáculo que se movió (una persona, una caja que la
        empujaron) donde los rayos no llegan a vaciarlo: más allá de
        `no_hit_free_range`, detrás de otra cosa o fuera del campo de una
        cámara. Una pared se ve en cientos de nubes y no se toca. Como
        `OA_DB_EXPIRE` de ArduPilot (10 s) y la edad máxima de PX4-Avoidance
        (20 s), pero sólo para lo efímero, porque esto también es el plano que
        se guarda. Devuelve cuántas celdas olvidó.
        """
        stale = (self.known & (self.log_odds >= self.occ_l) & (self.hit_count <= max_hits)
                 & (self.last_hit < now - max_age))
        if center_ne is not None and radius is not None:
            rows = self.origin_n + (np.arange(self.shape[0]) + 0.5) * self.resolution - center_ne[0]
            cols = self.origin_e + (np.arange(self.shape[1]) + 0.5) * self.resolution - center_ne[1]
            stale &= (rows[:, None] ** 2 + cols[None, :] ** 2) <= radius * radius
        n = int(np.count_nonzero(stale))
        if n:
            self.log_odds[stale] = 0.0
            self.known[stale] = False
            self.view[stale] = 0.0
            self.hit_count[stale] = 0
            self.last_hit[stale] = -np.inf
        return n

    def _flat_in_bounds(self, points_ne, count_dropped=False):
        if points_ne.shape[0] == 0:
            return np.zeros(0, dtype=np.int64)
        rows, cols = self.to_cells(points_ne)
        ok = (rows >= 0) & (rows < self.shape[0]) & (cols >= 0) & (cols < self.shape[1])
        if count_dropped:
            self.dropped_points += int(np.count_nonzero(~ok))
        return rows[ok] * self.shape[1] + cols[ok]

    def _drop_passed_over(self, flat, floor):
        """Saca las celdas con algo visto que el rayo cruzó por encima."""
        if flat.size == 0:
            return flat
        top = self.top.reshape(-1)[flat]
        over = (self.log_odds.reshape(-1)[flat] > 0.0) & np.isfinite(top) & (
            top < floor - self.pass_over_margin)
        return flat[~over]

    def _ray_cells(self, sensor, ends, start_height=None, end_heights=None):
        """Celdas recorridas por los rayos sensor->extremo, sin la celda final.

        Con `start_height` (sensor) y `end_heights` (M,) devuelve también, por
        celda, la menor altura a la que la cruzó un rayo (interpolada en línea
        recta a lo largo de cada uno).
        """
        floors = None if start_height is None else np.asarray(end_heights, dtype=float)
        delta = ends - sensor
        lengths = np.hypot(delta[:, 0], delta[:, 1])
        keep = lengths > self.resolution
        if not np.any(keep):
            empty = np.zeros(0, dtype=np.int64)
            return empty if floors is None else (empty, np.zeros(0))
        delta, lengths = delta[keep], lengths[keep]
        units = delta / lengths[:, None]
        step = self.resolution * 0.5
        max_steps = int(math.ceil(lengths.max() / step))
        t = np.arange(max_steps) * step
        # Se frena una celda antes del impacto: esa celda es la pared.
        mask = t[None, :] < (lengths[:, None] - self.resolution)
        north = sensor[0] + units[:, 0:1] * t[None, :]
        east = sensor[1] + units[:, 1:2] * t[None, :]
        pts = np.column_stack((north[mask], east[mask]))
        if floors is None:
            return np.unique(self._flat_in_bounds(pts))
        frac = t[None, :] / lengths[:, None]
        h_end = floors[keep][:, None]
        ray_floor = (start_height + (h_end - start_height) * frac)[mask]
        rows, cols = self.to_cells(pts)
        ok = (rows >= 0) & (rows < self.shape[0]) & (cols >= 0) & (cols < self.shape[1])
        flat = rows[ok] * self.shape[1] + cols[ok]
        ray_floor = ray_floor[ok]
        if flat.size == 0:
            return flat, ray_floor
        order = np.lexsort((ray_floor, flat))      # por celda, la menor altura primero
        flat, ray_floor = flat[order], ray_floor[order]
        first = np.ones(flat.size, dtype=bool)
        first[1:] = flat[1:] != flat[:-1]
        return flat[first], ray_floor[first]

    # ------------------------------------------------------------------
    # Lectura
    # ------------------------------------------------------------------
    def probabilities(self):
        return 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))

    def occupied_mask(self):
        return self.known & (self.log_odds >= self.occ_l)

    def free_mask(self):
        return self.known & (self.log_odds <= self.free_l)

    def unknown_mask(self):
        return ~self.known

    def occupancy_values(self):
        values = np.rint(self.probabilities() * 100.0).astype(np.int8)
        values[~self.known] = -1
        return values

    def snapshot(self, stamp=0.0):
        return GridSnapshot(values=self.occupancy_values(), resolution=self.resolution,
                            origin_n=self.origin_n, origin_e=self.origin_e, stamp=stamp)

    def occupied_points(self, with_views=False):
        """Centros de las celdas ocupadas (y, opcional, su dirección de
        observación media normalizada)."""
        rows, cols = np.nonzero(self.occupied_mask())
        centers = self.cell_centers(rows, cols)
        if not with_views:
            return centers
        view = self.view[rows, cols].astype(float)
        norm = np.hypot(view[:, 0], view[:, 1])
        # Unitario; queda en cero si la celda se vio igual desde lados opuestos
        # (pared de una celda de espesor): esas no aportan lado.
        units = np.where(norm[:, None] > 1e-3, view / np.maximum(norm, 1e-6)[:, None], 0.0)
        return centers, units

    def clear(self):
        self.log_odds[:] = 0.0
        self.known[:] = False
        self.view[:] = 0.0
        self.hit_count[:] = 0
        self.last_hit[:] = -np.inf
        self.top[:] = -np.inf
        self.dropped_points = 0


class VoxelMap3D:
    """Mapa 3D disperso: por vóxel, cantidad de impactos y su posición media.

    Guardar la media (y no sólo el centro del vóxel) elimina el ruido de
    cuantización: un plano a 45° visto en vóxeles de 20 cm tendría un rms de
    ~8 cm sólo por la escalera de los centros, y no pasaría por plano.

    Sirve para la vista 3D y para medir altura e inclinación de cada pared. No
    borra espacio libre (no hay ray casting 3D): es un mapa de lo que se vio,
    pensado para escenas estáticas. Para filtrar ruido se piden `min_hits`.
    """

    _OFFSET = 1 << 20   # índices de -1M..1M por eje entran en 21 bits

    def __init__(self, resolution=0.2, max_voxels=2_000_000):
        self.resolution = float(resolution)
        self.max_voxels = int(max_voxels)
        self.table = {}          # clave -> [impactos, Σn, Σe, Σd, Σvista_n, Σvista_e, último]
        self.full_warned = False

    def _keys(self, points):
        idx = np.floor(np.asarray(points, dtype=float).reshape(-1, 3) / self.resolution).astype(np.int64)
        idx += self._OFFSET
        return (idx[:, 0] << 42) | (idx[:, 1] << 21) | idx[:, 2]

    def insert(self, points_ned, sensor_origin=None, stamp=0.0):
        """Suma impactos. Con `sensor_origin` también acumula desde qué lado
        (dirección horizontal sensor->punto) se vio cada vóxel."""
        pts = np.asarray(points_ned, dtype=float).reshape(-1, 3)
        if len(pts) == 0:
            return
        keys, inverse, counts = np.unique(self._keys(pts), return_inverse=True, return_counts=True)
        inverse = inverse.reshape(-1)
        data = np.zeros((len(keys), 5))
        np.add.at(data[:, 0:3], inverse, pts)
        if sensor_origin is not None:
            rel = pts[:, :2] - np.asarray(sensor_origin, dtype=float).reshape(-1)[:2]
            units = rel / np.maximum(np.hypot(rel[:, 0], rel[:, 1]), 1e-6)[:, None]
            np.add.at(data[:, 3:5], inverse, units)
        table = self.table
        stamp = float(stamp)
        for key, count, row in zip(keys.tolist(), counts.tolist(), data.tolist()):
            entry = table.get(key)
            if entry is not None:
                entry[0] += count
                for i in range(5):
                    entry[i + 1] += row[i]
                entry[6] = stamp
            elif len(table) < self.max_voxels:
                table[key] = [count] + row + [stamp]
            else:
                self.full_warned = True

    def points(self, min_hits=2, with_views=False):
        """Posición media de cada vóxel con al menos `min_hits` impactos
        (y, opcional, su dirección de observación media normalizada)."""
        if not self.table:
            empty = np.zeros((0, 3))
            return (empty, np.zeros((0, 2))) if with_views else empty
        data = np.array(list(self.table.values()), dtype=float)
        data = data[data[:, 0] >= min_hits, :6]
        means = data[:, 1:4] / data[:, 0:1]
        if not with_views:
            return means
        view = data[:, 4:6]
        norm = np.hypot(view[:, 0], view[:, 1])
        units = np.where(norm[:, None] > 1e-3, view / np.maximum(norm, 1e-6)[:, None], 0.0)
        return means, units

    def forget_transient(self, now, max_age, max_hits, center=None, radius=None):
        """Como en la grilla: borra vóxeles con pocos impactos no vistos hace
        más de `max_age` s (el 3D no tiene tallado de espacio libre, así que
        sin esto un objeto que se movió quedaba para siempre)."""
        limit = now - max_age
        stale = [k for k, v in self.table.items() if v[0] <= max_hits and v[6] < limit
                 and (center is None or (v[1] / v[0] - center[0]) ** 2
                      + (v[2] / v[0] - center[1]) ** 2 <= radius * radius)]
        for key in stale:
            del self.table[key]
        return len(stale)

    def __len__(self):
        return len(self.table)

    def clear(self):
        self.table.clear()
        self.full_warned = False
