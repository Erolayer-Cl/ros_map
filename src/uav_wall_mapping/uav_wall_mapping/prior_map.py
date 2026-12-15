#!/usr/bin/env python3
"""Mapa previo: volver a volar en una sala ya mapeada. Python puro + numpy.

Un mapeo guarda, además del plano (`export.py`), `<base>_grid.npz`: la grilla
SIN pérdida (valores, altura de lo visto en cada celda y de qué lado se vio
cada celda ocupada) y el punto de despegue. El `.pgm` de nav2 es trinario y no
guarda la altura: con él, una caja baja del mapa previo se borraba con los
rayos que pasan por encima (ver `OccupancyGrid2D.pass_over_margin`).

Cómo se ubica el dron en el mapa (decisión del usuario, 2026-12): **mismo punto
y mismo rumbo de despegue**. El mapa se ancla a donde está el dron, en tierra,
al cargarlo: lo que estaba a 3 m al norte del despegue del vuelo de mapeo queda
a 3 m al norte del dron. Sin brújula (EKF2_MAG_TYPE=5) el rumbo 0 de PX4 es el
del despegue, así que hay que despegar mirando igual que la primera vez.

Como eso puede salir mal (otra marca, el dron girado), `PriorReference` mide
qué fracción de lo que ven los sensores cae sobre una pared del mapa previo
(concordancia). La misión de ruta no sale del despegue si es baja.

El previo entra a la grilla como evidencia MODERADA (`seed_logodds`): los
sensores en vivo pueden vaciar un mueble que se movió o llenar uno nuevo.
Es la "capa estática + capa de obstáculos" de nav2, en una sola grilla.
"""

import json
import math
import os
import re
from dataclasses import dataclass, field

import numpy as np

GRID_SUFFIX = '_grid.npz'
WALLS_SUFFIX = '_walls.json'
FORMAT_VERSION = 2
# Nombres de mapa aceptados: llegan desde el panel, no pueden traer rutas.
NAME_PATTERN = re.compile(r'^[A-Za-z0-9_.-]{1,80}$')
# Umbrales de los valores de OccupancyGrid (0..100) al sembrar.
OCCUPIED_VALUE = 65
FREE_VALUE = 35
# Concordancia: un impacto "coincide" si cae a <= esto de una celda ocupada
# del previo. 2 celdas de 0.15 m: tolera el ruido de la estéreo a 3-4 m y un
# error de despegue de ~10 cm / 2°, pero no 1 m ni 15°.
AGREEMENT_TOLERANCE_CELLS = 2
AGREEMENT_MAX_RANGE = 8.0      # m: más lejos el error angular pesa demasiado
AGREEMENT_WINDOW = 6.0         # s de impactos que entran en la cuenta
AGREEMENT_MIN_HITS = 40        # con menos, la concordancia es "no sé" (NaN)
AGREEMENT_POINTS_PER_CLOUD = 300   # submuestreo: acota la memoria y la búsqueda
# Búsqueda del corrimiento del ancla (`estimate_offset`).
OFFSET_MAX_SHIFT = 2.5         # m
OFFSET_MAX_YAW_DEG = 20.0
OFFSET_YAW_STEP_DEG = 1.0
OFFSET_RING_WEIGHTS = (1.0, 0.5, 0.25)   # sobre la pared, a 1 celda, a 2 celdas
# El mejor ajuste tiene que ganarle al "sin mover" por esto para contar: en una
# sala simétrica o un pasillo largo varios corrimientos empatan.
OFFSET_MIN_GAIN = 1.1
OFFSET_MIN_EXTRA = 0.05


class PriorMapError(Exception):
    """Mapa que no se puede usar (falta, viejo, roto). El mensaje es para el usuario."""


@dataclass
class PriorMap:
    """Un mapa guardado, en el marco NED del vuelo en que se hizo."""
    name: str
    values: np.ndarray            # int8, filas = norte, columnas = este; -1 desconocido
    top: np.ndarray               # float32: altura (sobre el despegue) de lo visto; -inf = nada
    resolution: float
    origin_n: float
    origin_e: float
    home_ne: tuple                # despegue del vuelo de mapeo (marco de ese vuelo)
    occupied_views: np.ndarray = None   # (K, 4): n, e, vista_n, vista_e de las celdas ocupadas
    walls: list = field(default_factory=list)
    meta: dict = field(default_factory=dict)


# ----------------------------------------------------------------------
# Disco
# ----------------------------------------------------------------------
def write_grid(base, snapshot, top, home_ned, occupied_cells=None, occupied_views=None):
    """Guarda `<base>_grid.npz`. `top`: alturas por celda, misma forma que la grilla."""
    path = base + GRID_SUFFIX
    cells = np.zeros((0, 2)) if occupied_cells is None else np.asarray(occupied_cells, float)
    views = np.zeros((0, 2)) if occupied_views is None else np.asarray(occupied_views, float)
    top = np.asarray(top, dtype=np.float32)
    if top.shape != snapshot.values.shape:
        top = np.full(snapshot.values.shape, -np.inf, dtype=np.float32)
    np.savez_compressed(
        path, version=np.int32(FORMAT_VERSION), values=snapshot.values.astype(np.int8),
        top=top, resolution=np.float64(snapshot.resolution),
        origin=np.array([snapshot.origin_n, snapshot.origin_e], dtype=np.float64),
        home_ned=np.asarray(home_ned, dtype=np.float64).reshape(3),
        occupied_views=np.hstack((cells.reshape(-1, 2), views.reshape(-1, 2))).astype(np.float32))
    return path


def check_name(name):
    """El nombre tal cual, o PriorMapError si podría salirse de la carpeta."""
    name = str(name or '').strip()
    if name.endswith(GRID_SUFFIX):
        name = name[:-len(GRID_SUFFIX)]
    if not NAME_PATTERN.match(name) or name.startswith('.'):
        raise PriorMapError(f'nombre de mapa inválido {name!r}: sólo letras, números, _ . -')
    return name


def list_maps(directory):
    """Mapas que se pueden cargar (con `_grid.npz`), el más nuevo primero.

    Cada uno: {name, fecha, planas, irregulares, obstaculos}. Lo usa el panel
    para la lista de "Cargar mapa"; un json roto no impide listar el resto.
    """
    directory = os.path.expanduser(directory or '')
    try:
        entries = os.listdir(directory)
    except OSError:
        return []
    out = []
    for entry in entries:
        if not entry.endswith(GRID_SUFFIX):
            continue
        name = entry[:-len(GRID_SUFFIX)]
        if not NAME_PATTERN.match(name):
            continue
        meta = _read_meta(os.path.join(directory, name + WALLS_SUFFIX))
        out.append({'name': name, 'fecha': meta.get('fecha', ''),
                    'planas': meta.get('paredes_planas'),
                    'irregulares': meta.get('paredes_irregulares'),
                    'obstaculos': meta.get('obstaculos'),
                    'mtime': os.path.getmtime(os.path.join(directory, entry))})
    out.sort(key=lambda m: m['mtime'], reverse=True)
    for m in out:
        del m['mtime']
    return out


def _read_meta(path):
    try:
        with open(path, encoding='utf-8') as fh:
            meta = json.load(fh).get('meta', {})
        return meta if isinstance(meta, dict) else {}
    except (OSError, ValueError, AttributeError):
        return {}


def load_prior(directory, name):
    """Lee un mapa guardado. Lanza PriorMapError con un motivo legible."""
    name = check_name(name)
    base = os.path.join(os.path.expanduser(directory or ''), name)
    path = base + GRID_SUFFIX
    if not os.path.isfile(path):
        if os.path.isfile(base + '.pgm'):
            raise PriorMapError(f'{name}: es un mapa de una versión anterior (sin {GRID_SUFFIX}); '
                                'volver a mapear la sala')
        raise PriorMapError(f'no existe el mapa {name!r} en {directory}')
    try:
        with np.load(path, allow_pickle=False) as data:
            values = np.asarray(data['values'], dtype=np.int8)
            top = np.asarray(data['top'], dtype=np.float32)
            resolution = float(data['resolution'])
            origin = np.asarray(data['origin'], dtype=float).reshape(2)
            home = np.asarray(data['home_ned'], dtype=float).reshape(3)
            views = np.asarray(data['occupied_views'], dtype=float).reshape(-1, 4)
    except (OSError, KeyError, ValueError) as exc:
        raise PriorMapError(f'{name}: archivo dañado ({exc})') from exc
    problems = []
    if values.ndim != 2 or values.size == 0 or top.shape != values.shape:
        problems.append('grilla con forma inválida')
    if not (math.isfinite(resolution) and resolution > 0):
        problems.append(f'resolución {resolution}')
    if not (np.all(np.isfinite(origin)) and np.all(np.isfinite(home))):
        problems.append('origen o despegue no finitos')
    if problems:
        raise PriorMapError(f'{name}: ' + ', '.join(problems))
    walls_doc = {}
    try:
        with open(base + WALLS_SUFFIX, encoding='utf-8') as fh:
            walls_doc = json.load(fh)
    except (OSError, ValueError):
        pass
    views = views[np.all(np.isfinite(views), axis=1)]
    return PriorMap(name=name, values=values, top=top, resolution=resolution,
                    origin_n=float(origin[0]), origin_e=float(origin[1]),
                    home_ne=(float(home[0]), float(home[1])), occupied_views=views,
                    walls=list(walls_doc.get('paredes', []) or []),
                    meta=dict(walls_doc.get('meta', {}) or {}))


# ----------------------------------------------------------------------
# Anclaje: del marco del vuelo de mapeo al del vuelo de hoy
# ----------------------------------------------------------------------
@dataclass
class Anchor:
    """p_hoy = despegue_hoy + desplazamiento + R(giro) · (p_mapa − despegue_mapa).

    `offset_*` y `yaw` son 0 cuando se despega en la misma marca y con el mismo
    rumbo. Distintos de 0: se despegó en otro lugar conocido (o las pruebas
    simulan un despegue corrido).
    """
    old_home: tuple
    new_home: tuple
    offset_n: float = 0.0
    offset_e: float = 0.0
    yaw: float = 0.0              # rad, NED (positivo hacia el este)

    def to_new(self, points_ne):
        p = np.asarray(points_ne, dtype=float).reshape(-1, 2) - self.old_home
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rotated = np.column_stack((c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]))
        return rotated + np.array([self.new_home[0] + self.offset_n,
                                   self.new_home[1] + self.offset_e])

    def to_old(self, points_ne):
        p = np.asarray(points_ne, dtype=float).reshape(-1, 2) - np.array(
            [self.new_home[0] + self.offset_n, self.new_home[1] + self.offset_e])
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        back = np.column_stack((c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1]))
        return back + np.asarray(self.old_home, dtype=float)

    def rotate(self, vectors_ne):
        v = np.asarray(vectors_ne, dtype=float).reshape(-1, 2)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.column_stack((c * v[:, 0] - s * v[:, 1], s * v[:, 0] + c * v[:, 1]))


@dataclass
class Resampled:
    """El previo en el marco de hoy, alineado al grillado de la grilla viva."""
    values: np.ndarray
    top: np.ndarray
    origin_n: float
    origin_e: float
    resolution: float


def resample(prior, anchor, resolution):
    """Pasa el previo al marco de hoy, celda por celda (vecino más cercano).

    Se recorre la grilla de DESTINO y se busca de dónde viene cada celda: así
    un giro no deja agujeros. El origen queda en un múltiplo de `resolution`,
    como el de `OccupancyGrid2D` (si no, cada celda caería entre dos).
    """
    rows, cols = np.nonzero(prior.values >= 0)
    if rows.size == 0:
        raise PriorMapError(f'{prior.name}: el mapa no tiene nada conocido')
    res_old = prior.resolution
    corners_old = np.array([
        [prior.origin_n + rows.min() * res_old, prior.origin_e + cols.min() * res_old],
        [prior.origin_n + (rows.max() + 1) * res_old, prior.origin_e + cols.min() * res_old],
        [prior.origin_n + rows.min() * res_old, prior.origin_e + (cols.max() + 1) * res_old],
        [prior.origin_n + (rows.max() + 1) * res_old, prior.origin_e + (cols.max() + 1) * res_old]])
    corners = anchor.to_new(corners_old)
    n0 = math.floor(corners[:, 0].min() / resolution) * resolution
    e0 = math.floor(corners[:, 1].min() / resolution) * resolution
    n_rows = int(math.ceil((corners[:, 0].max() - n0) / resolution)) + 1
    n_cols = int(math.ceil((corners[:, 1].max() - e0) / resolution)) + 1
    gr, gc = np.mgrid[0:n_rows, 0:n_cols]
    centers = np.column_stack((n0 + (gr.reshape(-1) + 0.5) * resolution,
                               e0 + (gc.reshape(-1) + 0.5) * resolution))
    src = anchor.to_old(centers)
    sr = np.floor((src[:, 0] - prior.origin_n) / res_old).astype(np.int64)
    sc = np.floor((src[:, 1] - prior.origin_e) / res_old).astype(np.int64)
    inside = (sr >= 0) & (sr < prior.values.shape[0]) & (sc >= 0) & (sc < prior.values.shape[1])
    values = np.full(sr.shape, -1, dtype=np.int8)
    top = np.full(sr.shape, -np.inf, dtype=np.float32)
    values[inside] = prior.values[sr[inside], sc[inside]]
    top[inside] = prior.top[sr[inside], sc[inside]]
    return Resampled(values=values.reshape(n_rows, n_cols), top=top.reshape(n_rows, n_cols),
                     origin_n=n0, origin_e=e0, resolution=resolution)


def seed_logodds(values, occupied_l, free_l):
    """Log-odds y máscara de conocidas para sembrar la grilla con el previo.

    Ocupado -> `occupied_l`, libre -> `free_l`, lo dudoso (entre 35 y 65 %,
    p. ej. el camino recorrido) -> 0 conocido. Valores moderados a propósito:
    un mueble que ya no está se vacía en ~1 s de rayos, y uno nuevo aparece
    con el primer impacto (ver `MapperConfig.prior_free_logodds`).
    """
    values = np.asarray(values)
    known = values >= 0
    logodds = np.zeros(values.shape, dtype=np.float32)
    logodds[known & (values >= OCCUPIED_VALUE)] = occupied_l
    logodds[known & (values <= FREE_VALUE)] = free_l
    return logodds, known


# ----------------------------------------------------------------------
# Concordancia: ¿lo que se ve ahora coincide con el mapa?
# ----------------------------------------------------------------------
def _dilate(mask, cells):
    out = mask.copy()
    for _ in range(cells):
        grown = out.copy()
        grown[1:, :] |= out[:-1, :]
        grown[:-1, :] |= out[1:, :]
        grown[:, 1:] |= out[:, :-1]
        grown[:, :-1] |= out[:, 1:]
        out = grown
    return out


@dataclass
class OffsetEstimate:
    """Cuánto hay que mover lo que se ve para que caiga sobre el mapa.

    `shift_*` (m) y `yaw` (rad, alrededor del despegue). Ceros = el mapa está
    donde tiene que estar. Es un chequeo, no una corrección: con un error así
    la misión de ruta no despega (decisión del usuario: sin relocalización).
    """
    shift_n: float
    shift_e: float
    yaw: float
    score: float            # fracción de impactos sobre una pared con el mejor ajuste
    score_zero: float       # ... sin mover nada

    @property
    def distance(self):
        return math.hypot(self.shift_n, self.shift_e)


class PriorReference:
    """Paredes del previo (en el marco de hoy) contra las que se comparan los impactos.

    Dos medidas:
    - `agreement()`: fracción de impactos que cae sobre una pared del previo.
      Barata, pero en una sala rectangular un despegue corrido a lo largo de
      una pared sigue "coincidiendo" con esa pared (1.5 m corrido daba 69 %).
    - `estimate_offset()`: busca el corrimiento y el giro que mejor hacen
      coincidir lo visto con el mapa (correlación por FFT, ±2.5 m y ±20°). Eso
      sí detecta un ancla mal puesta, y dice cuánto.
    """

    def __init__(self, resampled, tolerance_cells=AGREEMENT_TOLERANCE_CELLS):
        occupied = resampled.values >= OCCUPIED_VALUE
        self.near_wall = _dilate(occupied, tolerance_cells)
        # Para la búsqueda del corrimiento: pesos que bajan con la distancia a
        # la pared. Con la máscara engrosada de `near_wall` varios giros
        # empataban (meseta) y 8° reales salían 5° (justo el límite).
        self.wall_weight = np.zeros(occupied.shape, dtype=np.float32)
        grown = occupied
        for weight in OFFSET_RING_WEIGHTS:
            self.wall_weight[grown & (self.wall_weight == 0)] = weight
            grown = _dilate(grown, 1)
        # Sólo cuenta lo que cae donde el previo sabe algo: una zona que no se
        # mapeó no es un desacuerdo.
        self.known = _dilate(resampled.values >= 0, tolerance_cells)
        self.origin_n = resampled.origin_n
        self.origin_e = resampled.origin_e
        self.resolution = resampled.resolution
        self._history = []        # [(stamp, impactos NE de esa nube)]

    def _cells(self, pts):
        rows = np.floor((pts[:, 0] - self.origin_n) / self.resolution).astype(np.int64)
        cols = np.floor((pts[:, 1] - self.origin_e) / self.resolution).astype(np.int64)
        return rows, cols

    def classify(self, hits_ne):
        """(impactos dentro de lo conocido del previo, de esos cuántos sobre una pared)."""
        pts = np.asarray(hits_ne, dtype=float).reshape(-1, 2)
        if pts.shape[0] == 0:
            return 0, 0
        rows, cols = self._cells(pts)
        inside = ((rows >= 0) & (rows < self.known.shape[0])
                  & (cols >= 0) & (cols < self.known.shape[1]))
        rows, cols = rows[inside], cols[inside]
        counted = self.known[rows, cols]
        matched = self.near_wall[rows, cols] & counted
        return int(np.count_nonzero(counted)), int(np.count_nonzero(matched))

    def add(self, stamp, hits_ne, sensor_ne):
        """Guarda los impactos de una nube (sólo los cercanos al sensor, submuestreados)."""
        pts = np.asarray(hits_ne, dtype=float).reshape(-1, 2)
        if pts.shape[0]:
            near = np.hypot(pts[:, 0] - sensor_ne[0], pts[:, 1] - sensor_ne[1]) <= AGREEMENT_MAX_RANGE
            pts = pts[near]
        if pts.shape[0] > AGREEMENT_POINTS_PER_CLOUD:
            pts = pts[::int(math.ceil(pts.shape[0] / AGREEMENT_POINTS_PER_CLOUD))]
        self._history = [h for h in self._history if stamp - AGREEMENT_WINDOW <= h[0] <= stamp]
        if pts.shape[0]:
            self._history.append((float(stamp), pts))

    def points(self):
        if not self._history:
            return np.zeros((0, 2))
        return np.vstack([h[1] for h in self._history])

    def agreement(self):
        """(fracción coincidente, impactos contados). NaN si son pocos: "no sé"."""
        counted, matched = self.classify(self.points())
        if counted < AGREEMENT_MIN_HITS:
            return math.nan, counted
        return matched / counted, counted

    def estimate_offset(self, center_ne, max_shift=OFFSET_MAX_SHIFT,
                        max_yaw=math.radians(OFFSET_MAX_YAW_DEG),
                        yaw_step=math.radians(OFFSET_YAW_STEP_DEG)):
        """Mejor corrimiento y giro (alrededor de `center_ne`, el despegue) que
        llevan los impactos sobre las paredes del previo. None si hay pocos.

        Para cada giro, la cuenta de impactos sobre pared para TODOS los
        corrimientos sale de una correlación cruzada por FFT entre la imagen
        de impactos y la máscara de paredes. Un mejor ajuste que apenas gana
        al de no mover nada (sala simétrica, pasillo largo) no cuenta: se
        devuelve corrimiento 0.
        """
        pts = self.points()
        if pts.shape[0] < AGREEMENT_MIN_HITS:
            return None
        res = self.resolution
        pad = int(math.ceil(max_shift / res))
        rows, cols = self.wall_weight.shape
        size = (rows + 2 * pad, cols + 2 * pad)
        target = np.zeros(size, dtype=np.float32)
        target[pad:pad + rows, pad:pad + cols] = self.wall_weight
        target_f = np.fft.rfft2(target)
        center = np.asarray(center_ne, dtype=float).reshape(2)
        n_steps = int(round(max_yaw / yaw_step)) if yaw_step > 0 else 0
        best = None
        score_zero = 0.0
        for k in range(-n_steps, n_steps + 1):
            yaw = k * yaw_step
            c, s = math.cos(yaw), math.sin(yaw)
            rel = pts - center
            moved = np.column_stack((c * rel[:, 0] - s * rel[:, 1],
                                     s * rel[:, 0] + c * rel[:, 1])) + center
            r, q = self._cells(moved)
            r, q = r + pad, q + pad
            ok = (r >= 0) & (r < size[0]) & (q >= 0) & (q < size[1])
            image = np.zeros(size, dtype=np.float32)
            np.add.at(image, (r[ok], q[ok]), 1.0)
            # corr[t] = Σ_x image[x] · target[x + t]  (circular; t en ±pad no da la vuelta)
            corr = np.fft.irfft2(np.conj(np.fft.rfft2(image)) * target_f, s=size)
            window = np.roll(corr, (pad, pad), axis=(0, 1))[:2 * pad + 1, :2 * pad + 1]
            idx = np.unravel_index(int(np.argmax(window)), window.shape)
            score = float(window[idx]) / pts.shape[0]
            if k == 0:
                score_zero = float(window[pad, pad]) / pts.shape[0]
            if best is None or score > best[0] + 1e-9 or (
                    abs(score - best[0]) <= 1e-9 and abs(yaw) < abs(best[3])):
                best = (score, (idx[0] - pad) * res, (idx[1] - pad) * res, yaw)
        score, dn, de, yaw = best
        if score < score_zero * OFFSET_MIN_GAIN + OFFSET_MIN_EXTRA:
            return OffsetEstimate(0.0, 0.0, 0.0, score_zero, score_zero)
        return OffsetEstimate(dn, de, yaw, score, score_zero)
