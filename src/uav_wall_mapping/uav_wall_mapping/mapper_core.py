#!/usr/bin/env python3
"""Núcleo del mapeo: nubes en el mundo -> grilla 2D, vóxeles 3D, sectores y paredes.

Python puro (sin rclpy). `mapper_node.py` es sólo el adaptador ROS: convierte
mensajes, llama a esto y publica. Las pruebas de lazo cerrado (`uav_sim`) usan
esta misma clase sin ROS.
"""

import math
import time
from dataclasses import dataclass, field

import numpy as np

from uav_wall_mapping.cloud import (_NEIGHBORS, _voxel_keys, isolated_mask, outside_box,
                                    voxel_downsample)
from uav_wall_mapping.geometry import body_to_world, yaw_from_quat
from uav_wall_mapping.occupancy import OccupancyGrid2D, VoxelMap3D, logit
from uav_wall_mapping.prior_map import (Anchor, PriorMapError, PriorReference, resample,
                                        seed_logodds)
from uav_wall_mapping.sectors import (INF, PX4_OBSTACLE_BINS, compute_sectors, free_ray_ends,
                                      merge_sectors)
from uav_wall_mapping.walls import WallExtractor, WallTracker, annotate_3d

# m sobre el despegue desde los que el dron se considera en vuelo: recién ahí
# el camino recorrido se da por conocido (en tierra todavía no "recorrió" nada).
AIRBORNE_HEIGHT = 0.5
# m extra (horizontales) que se guardan de cada fuente por encima de
# `sector_range`: los sectores se recalculan con la pose ACTUAL y el dron pudo
# moverse desde la captura.
SECTOR_STORE_EXTRA_RANGE = 2.0


def _finite(values, n):
    """True si `values` tiene al menos n componentes y las primeras n son finitas."""
    try:
        arr = np.asarray(values, dtype=float).reshape(-1)
    except (TypeError, ValueError):
        return False
    return arr.size >= n and bool(np.all(np.isfinite(arr[:n])))


# Grados de giro entre dos tramos largos para cortar una pared irregular en
# una esquina (walls.corner_pieces): rango válido de `walls.corner_angle_deg`.
CORNER_ANGLE_RANGE = (30.0, 120.0)


@dataclass
class MapperConfig:
    # --- grilla 2D ---
    resolution: float = 0.15          # m por celda
    initial_size: float = 40.0        # m (crece sola)
    max_size: float = 400.0           # m: tope de crecimiento (RAM de la Jetson)
    min_height: float = 0.3           # m sobre el despegue: lo de abajo es piso
    max_height: float = 8.0           # m sobre el despegue: tope absoluto de la grilla 2D
    floor_slope_deg: float = 2.0      # el piso de la grilla 2D sube d·tan(esto): tolera errores
    #                                   de actitud con retornos del piso lejanos (0 = plano)
    max_height_above_drone: float = 1.0  # m sobre el DRON: tope de la grilla 2D (techos,
    #                                   aleros, copas: el dron pasa por debajo). <= 0: sólo
    #                                   max_height. El mapa 3D guarda todo igual.
    no_hit_free_range: float = 6.0    # m que se dan por libres en sectores sin impacto (evidencia
    #                                   débil: ver `weak_protect_sec`). 15 m borraba el rastro de
    #                                   lo que se movió (QA 7b) pero dio 2 choques (1f, 5f)
    free_ray_bins: int = 360          # sectores del tallado de espacio libre: NO más finos
    #                                   que la resolución horizontal del sensor
    free_ray_neighbors: int = 3       # sectores vecinos que limitan el tallado de un sector vacío
    sensor_fov_deg: float = 360.0     # campo horizontal del sensor (87 para una RealSense)
    min_range: float = 0.5            # m: descarta impactos contra el propio dron
    # Caja del propio dron en el marco del cuerpo FRD [xmin, xmax, ymin, ymax,
    # zmin, zmax] (m): lo de adentro son hélices, patas, mástil... (z+ = abajo).
    # Medir el dron y sumar ~5 cm. None = sin filtro (sólo min_range).
    self_filter_box: tuple = (-0.5, 0.5, -0.5, 0.5, -0.35, 0.4)
    # Ruido suelto (polvo, lluvia, insectos): puntos con menos de N en su
    # vecindad de 3x3x3 vóxeles, hasta cierto alcance del sensor.
    outlier_voxel: float = 0.25
    outlier_min_points: int = 2       # 1 = sin filtro
    outlier_max_range: float = 8.0
    outlier_persist: float = 0.6      # s: un punto aislado que se repite en el mismo lugar
    #                                   (vecindad 3x3x3) en este tiempo es real: cable, poste
    max_range: float = 40.0           # m
    hit_logodds: float = 0.85
    miss_logodds: float = -0.4
    # --- mapa 3D ---
    voxel_resolution: float = 0.2
    voxel_min_height: float = 0.15    # m: no guardar el piso en la vista 3D
    voxel_min_hits: int = 2
    # --- sectores para la evasión ---
    sector_bins: int = 72
    # True si los sectores también van a PX4 (`ObstacleDistance`): su arreglo
    # `distances` es de 72 x 5° fijo, así que `sector_bins` tiene que ser 72.
    px4_obstacle_output: bool = False
    sector_range: float = 15.0
    sector_band_below: float = 0.7    # m por debajo del dron que cuentan como choque
    sector_band_above: float = 0.7
    sector_min_points: int = 2        # distancia del sector = la del k-ésimo punto (ruido suelto)
    sector_timeout: float = 0.4       # s desde la CAPTURA: una fuente más vieja no cuenta
    #                                   (PX4 Collision Prevention descarta a los 0.5 s)
    sector_store_margin: float = 0.5  # m extra de franja que se guarda por si el dron sube/baja
    min_cloud_points: int = 20        # una nube con menos puntos útiles es un sensor ciego:
    #                                   no talla libre "donde no chocó" ni cuenta como dato fresco
    # Aviso de cámara ciega por cruce con un telémetro: si un telémetro tuvo eco
    # dentro del alcance (`max_range`) hace menos de `blind_echo_age` s y la nube
    # de la cámara trae menos de `blind_min_points`, durante más de `blind_after`
    # s seguidos, la cámara está ciega (lente tapada, oscuridad, sala de paredes
    # lisas). SÓLO AVISA (`camera_blind`, log del nodo): tratarla como sensor
    # ciego le sacaba datos a la evasión y el dron pasaba a 0.49 m de una pared
    # lisa en vez de 1.05 m (QA 9h); el telémetro ya frena lo de adelante.
    # Sin eco, una nube vacía sigue siendo "mirando a un espacio abierto". 0 = no.
    blind_min_points: int = 0
    blind_echo_age: float = 0.5
    blind_after: float = 3.0
    sectors_from_map: bool = True     # sumar lo que ya está en el mapa (memoria)
    # --- olvido de lo efímero (obstáculos que se movieron) ---
    forget_after: float = 0.0         # s sin verse (ArduPilot OA_DB_EXPIRE = 10 s); 0 = nunca
    forget_max_hits: int = 10         # sólo celdas/vóxeles vistos en <= N nubes (~1 s a 10 Hz)
    forget_period: float = 1.0        # s entre pasadas
    forget_radius: float = 10.0       # m alrededor del dron (donde el sensor lo seguiría viendo)
    # --- paredes ---
    walls: dict = field(default_factory=dict)   # kwargs para WallExtractor
    trajectory_step: float = 0.3      # m entre puntos guardados de la trayectoria
    weak_protect_sec: float = 2.0     # s: un rayo sin eco no vacía celdas con impactos recientes
    pass_over_margin: float = 0.05    # m: un rayo que pasó más arriba que esto sobre lo visto en
    #                                   una celda no la vacía (objetos bajos; 0 = desactivado)
    traversed_radius: float = 0.8     # m alrededor del camino recorrido que se dan por
    #                                   conocidos si nadie los vio (0 = no)
    # --- mapa previo (prior_map.py) ---
    prior_occupied_logodds: float = 1.5   # pared del previo: ~8 barridas de rayos la vacían
    # Libre del previo: DÉBIL (~45 %), para que un objeto nuevo aparezca con
    # un impacto, como en un mapa vacío. Con -1.0 hacían falta 2 y una caja
    # de 1.2 m puesta cerca del despegue (el lidar la ve sólo al subir) quedaba
    # a 0.2 m del dron (caso 18). Para el A* y la validación de la ruta alcanza
    # con "conocido y no ocupado".
    prior_free_logodds: float = -0.2

    def problems(self):
        """Lista de errores de configuración (vacía = bien). `WallMapper` no
        arranca con errores: mejor caerse en tierra que mapear basura."""
        out = []

        def positive(*names):
            for name in names:
                v = getattr(self, name)
                if not (isinstance(v, (int, float)) and math.isfinite(v) and v > 0):
                    out.append(f'{name} = {v}: tiene que ser > 0')
        positive('resolution', 'initial_size', 'max_size', 'max_range', 'voxel_resolution',
                 'sector_range', 'sector_timeout', 'outlier_voxel', 'trajectory_step')
        if (int(self.blind_min_points) < 0 or not self.blind_echo_age > 0.0
                or not self.blind_after >= 0.0):
            out.append('blind_min_points y blind_after tienen que ser >= 0 y blind_echo_age > 0')
        if not 0.0 < self.sensor_fov_deg <= 360.0:
            out.append(f'sensor_fov_deg = {self.sensor_fov_deg}: entre 0 y 360')
        if not 0.0 <= self.min_range < self.max_range:
            out.append(f'min_range ({self.min_range}) tiene que ser >= 0 y < max_range '
                       f'({self.max_range})')
        if not self.min_height < self.max_height:
            out.append(f'min_height ({self.min_height}) >= max_height ({self.max_height})')
        if int(self.sector_bins) < 8 or int(self.free_ray_bins) < 8:
            out.append('sector_bins y free_ray_bins tienen que ser >= 8')
        if self.px4_obstacle_output and int(self.sector_bins) != PX4_OBSTACLE_BINS:
            out.append(f'sector_bins = {self.sector_bins}: con la salida a PX4 '
                       f'(ObstacleDistance) tiene que ser {PX4_OBSTACLE_BINS}')
        if self.sector_band_below < 0 or self.sector_band_above < 0:
            out.append('sector_band_below/above no pueden ser negativos')
        if not self.hit_logodds > 0 > self.miss_logodds:
            out.append('hit_logodds tiene que ser > 0 y miss_logodds < 0')
        if not (isinstance(self.pass_over_margin, (int, float))
                and math.isfinite(self.pass_over_margin) and self.pass_over_margin >= 0):
            out.append(f'pass_over_margin = {self.pass_over_margin}: tiene que ser >= 0')
        if not logit(0.65) < self.prior_occupied_logodds <= 3.5:
            out.append(f'prior_occupied_logodds = {self.prior_occupied_logodds}: entre '
                       f'{logit(0.65):.2f} (umbral de ocupado) y 3.5 (máximo de la grilla)')
        if not -2.0 <= self.prior_free_logodds < 0.0:
            out.append(f'prior_free_logodds = {self.prior_free_logodds}: entre -2.0 (mínimo de '
                       'la grilla) y 0 (sin evidencia)')
        if self.no_hit_free_range < 0 or self.traversed_radius < 0:
            out.append('no_hit_free_range y traversed_radius no pueden ser negativos')
        corner = (self.walls or {}).get('corner_angle_deg', CORNER_ANGLE_RANGE[0])
        if not (isinstance(corner, (int, float))
                and CORNER_ANGLE_RANGE[0] <= corner <= CORNER_ANGLE_RANGE[1]):
            out.append(f'walls.corner_angle_deg = {corner}: entre {CORNER_ANGLE_RANGE[0]:g} y '
                       f'{CORNER_ANGLE_RANGE[1]:g} (menos corta escombros, más no corta esquinas)')
        if self.self_filter_box is not None:
            b = tuple(self.self_filter_box)
            if len(b) != 6 or not (b[0] < b[1] and b[2] < b[3] and b[4] < b[5]):
                out.append(f'self_filter_box = {b}: [xmin, xmax, ymin, ymax, zmin, zmax] '
                           'con min < max')
        return out


@dataclass
class SectorInfo:
    """Lo que necesita la evasión, calculado contra la pose ACTUAL del dron."""
    ranges: np.ndarray        # mínimo entre las fuentes en vivo y la memoria del mapa
    live: np.ndarray          # sólo las fuentes en vivo (sin memoria)
    stamp: float              # instante de captura del dato en vivo más nuevo (-inf: ninguno)
    fresh: bool               # hay al menos una fuente en vivo dentro de `sector_timeout`
    seen_age: np.ndarray = None   # s entre la última vez que un sensor en vivo miró cada
    #                               sector y `stamp` (inf = nunca): un sector libre que nadie
    #                               mira (fuera del campo de una cámara) es DESCONOCIDO


class _FrozenVoxels:
    """Lo único que `save_map_bundle` le pide al mapa 3D, ya copiado."""

    def __init__(self, points):
        self._points = points

    def points(self, min_hits=2, with_views=False):
        return self._points


@dataclass
class MapState:
    """Copia del estado del mapa para procesarla FUERA del lock de mapper_node.

    Copiarla es barato (arreglos numpy); extraer paredes o escribir PNG/SVG/PLY
    puede tardar más de un segundo en la Jetson, y con el lock tomado los
    sectores de la evasión llegaban tarde (03_brechas.md, A5). Tiene la misma
    interfaz que `WallMapper` para `save_map_bundle`.
    """
    grid_snapshot: object
    cells: np.ndarray
    views: np.ndarray
    voxel_points: np.ndarray
    voxel_views: np.ndarray
    home_down: float
    trajectory: list
    clouds_integrated: int
    points_integrated: int
    cfg: object
    walls: list = field(default_factory=list)
    home_ne: tuple = None         # despegue (n, e): ancla del mapa al volver a cargarlo
    grid_top: np.ndarray = None   # altura de lo visto en cada celda (para el `_grid.npz`)

    def snapshot(self, stamp=0.0):
        return self.grid_snapshot

    @property
    def voxels(self):
        return _FrozenVoxels(self.voxel_points)


class WallMapper:

    def __init__(self, config=None):
        self.cfg = config or MapperConfig()
        c = self.cfg
        problems = c.problems()
        if problems:
            raise ValueError('configuración del mapper inválida: ' + '; '.join(problems))
        self.grid = OccupancyGrid2D(resolution=c.resolution, initial_size=c.initial_size,
                                    max_size=c.max_size, hit_logodds=c.hit_logodds,
                                    miss_logodds=c.miss_logodds,
                                    weak_protect_sec=c.weak_protect_sec,
                                    pass_over_margin=c.pass_over_margin)
        self.voxels = VoxelMap3D(resolution=c.voxel_resolution)
        wall_kwargs = dict(resolution=c.resolution)
        wall_kwargs.update(c.walls or {})
        self.extractor = WallExtractor(**wall_kwargs)
        self.tracker = WallTracker()
        self.home_down = None
        self.home_ne = None            # (n, e) del despegue: ancla del mapa guardado
        self._prior = None             # PriorMap cargado (None = sin mapa previo)
        self._prior_offset = (0.0, 0.0, 0.0)
        self._prior_ref = None         # PriorReference: None mientras no se ancló
        self._saved_homes = {}         # mapas guardados en esta sesión -> su despegue
        self._loaded_at = None         # (n, e) del dron al cargar el previo
        self.walls = []
        self.trajectory = []
        self.clouds_integrated = 0
        self.points_integrated = 0
        # nombre -> (stamp de captura, puntos NE en el mundo, alturas, min_points).
        # Se guardan los PUNTOS (en NED) y no las distancias relativas al dron:
        # así los sectores se recalculan con la pose actual en cada publicación
        # y no arrastran el corrimiento de una nube vieja.
        self._sources = {}
        # Última vez (stamp de captura) que un sensor en vivo tuvo cada sector
        # (rumbo NED) dentro de su campo horizontal.
        self._seen = np.full(self.cfg.sector_bins, -math.inf)
        self.starved_clouds = 0        # nubes (casi) vacías: sensor ciego
        self.last_echo_stamp = -math.inf   # último eco de un telémetro dentro del alcance
        self._blind_since = None           # desde cuándo la cámara contradice al telémetro
        self.camera_blind = False          # aviso: la cámara no ve lo que ve el telémetro
        self.blind_clouds = 0              # nubes con ese aviso (acumulado)
        self.self_hits = 0             # puntos dentro de la caja del dron (acumulado)
        self.forgotten = 0             # celdas olvidadas por efímeras (acumulado)
        self._last_forget = -math.inf
        self.outliers = 0              # puntos aislados descartados (acumulado)
        self.rejected_clouds = 0       # nubes con pose/stamp no finitos, descartadas enteras
        self._isolated_history = []    # [(stamp, claves de vóxel en el mundo)] de puntos aislados
        self.last_extract_sec = 0.0

    # ------------------------------------------------------------------
    def set_home(self, down):
        """Altura del piso en el despegue (coordenada D de NED). Todas las
        alturas (franja del mapa, alturas de paredes) se miden desde acá."""
        self.home_down = float(down)

    def reset(self):
        """Mapa vacío. También olvida el mapa previo y el ancla: un mapeo nuevo
        arranca de cero y su despegue es el próximo punto de la trayectoria."""
        self.home_ne = None
        self._prior = None
        self._prior_ref = None
        self._loaded_at = None
        self.grid.clear()
        self.voxels.clear()
        self.tracker.reset()
        self.walls = []
        self.trajectory = []
        self.clouds_integrated = 0
        self.points_integrated = 0
        self._sources.clear()
        self._last_forget = -math.inf
        self._seen[:] = -math.inf
        self.last_echo_stamp = -math.inf
        self._blind_since = None
        self.camera_blind = False

    def update_trajectory(self, position_ned):
        if not _finite(position_ned, 3):
            return
        if self.home_down is None:
            self.set_home(position_ned[2])
        p = (float(position_ned[0]), float(position_ned[1]), float(position_ned[2]))
        if self.home_ne is None:
            self.home_ne = (p[0], p[1])
            self.ensure_prior_anchored()
        if (not self.trajectory
                or math.dist(p, self.trajectory[-1]) >= self.cfg.trajectory_step):
            self.trajectory.append(p)
            if self.home_down - p[2] > AIRBORNE_HEIGHT:
                self.grid.mark_traversed(p[:2], self.cfg.traversed_radius)

    # ------------------------------------------------------------------
    def integrate_sensor(self, points_sensor, mount, position_ned, q, stamp, source='lidar',
                         min_points=None, min_cloud_points=None, downsample=0.0,
                         filter_outliers=True, fov_deg=None, no_hit_range=None):
        """Camino completo desde el marco del sensor: lo usan `mapper_node` y
        `closed_loop`, así los dos hacen exactamente lo mismo.

        1. ruido suelto (antes de submuestrear, que si no lo esconde),
        2. submuestreo por vóxel,
        3. al marco del cuerpo y caja del propio dron,
        4. al mundo con la pose de la captura.

        `position_ned` y `q` tienen que ser la pose del dron en `stamp` (el
        instante de captura), no la última recibida: ver `pose_buffer.py`.
        """
        c = self.cfg
        if not (_finite(position_ned, 3) and _finite(q, 4) and _finite([stamp], 1)
                and float(np.linalg.norm(np.asarray(q, dtype=float)[:4])) > 0.5):
            # Con una pose o un instante basura cada punto caería en cualquier
            # lado del mapa: mejor perder la nube.
            self.rejected_clouds += 1
            return 0
        pts = np.asarray(points_sensor, dtype=float).reshape(-1, 3)
        pts = pts[np.all(np.isfinite(pts), axis=1)]
        if filter_outliers and c.outlier_min_points > 1 and pts.shape[0]:
            noisy = isolated_mask(pts, voxel=c.outlier_voxel, min_points=c.outlier_min_points,
                                  max_range=c.outlier_max_range)
            if np.any(noisy):
                noisy[np.nonzero(noisy)[0][self._persistent(pts[noisy], mount, position_ned, q,
                                                            float(stamp))]] = False
            self.outliers += int(np.count_nonzero(noisy))
            pts = pts[~noisy]
        if downsample and downsample > 0.0:
            pts = voxel_downsample(pts, downsample)
        body = mount.to_body(pts)
        if c.self_filter_box is not None and body.shape[0]:
            keep = outside_box(body, c.self_filter_box)
            self.self_hits += int(np.count_nonzero(~keep))
            body = body[keep]
        world = body_to_world(body, position_ned, q)
        origin = mount.origin_world(position_ned, q)
        heading = yaw_from_quat(q) + mount.heading_offset()
        return self.integrate(world, origin, position_ned, stamp, source=source,
                              sensor_heading=heading, min_points=min_points,
                              min_cloud_points=min_cloud_points, fov_deg=fov_deg,
                              no_hit_range=no_hit_range)

    def _persistent(self, isolated_sensor, mount, position_ned, q, stamp):
        """Máscara de los puntos aislados que ya aparecieron aislados en el
        mismo lugar del mundo (vecindad 3x3x3 de vóxeles) en las nubes de los
        últimos `outlier_persist` s. El polvo y los insectos no se repiten en
        el mismo lugar; un cable o un poste fino, sí: con 16 anillos a 3.9° un
        cable de 3 cm da un punto suelto por nube (QA, caso 1d)."""
        c = self.cfg
        world = body_to_world(mount.to_body(isolated_sensor), position_ned, q)
        keys_idx = np.floor(world / c.outlier_voxel).astype(np.int64)
        self._isolated_history = [(t, k) for t, k in self._isolated_history
                                  if stamp - c.outlier_persist <= t < stamp]
        keep = np.zeros(len(world), dtype=bool)
        if self._isolated_history:
            past = np.unique(np.concatenate([k for _, k in self._isolated_history]))
            for offset in _NEIGHBORS:
                cand = _voxel_keys(keys_idx + offset)
                pos = np.minimum(np.searchsorted(past, cand), len(past) - 1)
                keep |= past[pos] == cand
        self._isolated_history.append((stamp, np.unique(_voxel_keys(keys_idx))))
        return keep

    def integrate(self, points_world, sensor_origin, drone_position, stamp,
                  source='lidar', sensor_heading=0.0, min_points=None, min_cloud_points=None,
                  fov_deg=None, no_hit_range=None):
        """Integra una nube ya transformada al mundo NED.

        `sensor_origin`: posición NED del sensor (para el tallado de espacio
        libre). `drone_position`: NED del centro del dron EN EL INSTANTE DE LA
        NUBE. `stamp`: instante de captura (no de llegada). `sensor_heading`:
        rumbo del eje del sensor, sólo importa si `sensor_fov_deg` < 360.
        `min_points`: puntos por sector para esta fuente (1 para un
        rangefinder, que da uno solo). `min_cloud_points`: con menos puntos
        útiles que esto la nube se trata como de un sensor ciego (tapado,
        saturado, cable suelto que sigue publicando nubes vacías): no se talla
        espacio libre donde "no chocó" y la fuente no se refresca, así la
        evasión se entera de que no tiene datos y frena (0 para un
        rangefinder, que sin eco no devuelve nada). `fov_deg`: campo horizontal
        de ESTE sensor (por defecto `sensor_fov_deg`): los sectores dentro de
        él quedan marcados como "vistos" en `stamp`. `no_hit_range`: m libres
        donde ESTE sensor no tuvo eco (por defecto `no_hit_free_range`; un
        telémetro frontal confirma espacio libre que una estéreo no puede).
        Devuelve cuántos puntos se usaron.
        """
        c = self.cfg
        if not (_finite(drone_position, 3) and _finite(sensor_origin, 3)
                and _finite([stamp], 1)):
            self.rejected_clouds += 1
            return 0
        if self.home_down is None:
            self.set_home(drone_position[2])
        pts = np.asarray(points_world, dtype=float).reshape(-1, 3)
        pts = pts[np.all(np.isfinite(pts), axis=1)]
        origin = np.asarray(sensor_origin, dtype=float).reshape(3)
        if pts.shape[0]:
            rng = np.linalg.norm(pts - origin, axis=1)
            pts = pts[(rng >= c.min_range) & (rng <= c.max_range)]
        heights = self.home_down - pts[:, 2]
        # Sólo para sensores de campo amplio: un lidar de 360° siempre ve algo
        # (el piso, una pared); una cámara mirando a un espacio abierto devuelve
        # una nube vacía y está sana (lo que no ve queda "no visto", ver seen_age).
        needed = self._min_useful_points(min_cloud_points)
        starved = pts.shape[0] < needed
        if min_cloud_points is None and c.sensor_fov_deg < 180.0:
            self.camera_blind = self._camera_blind(pts.shape[0], float(stamp))
            self.blind_clouds += int(self.camera_blind)
        if min_cloud_points == 0 and pts.shape[0]:
            # Un telémetro (min_cloud_points 0) con eco dentro del alcance.
            self.last_echo_stamp = max(self.last_echo_stamp, float(stamp))
        if starved:
            self.starved_clouds += 1

        # Franja de la grilla 2D: del piso (min_height) hasta un poco por arriba
        # del DRON en el instante de la nube. Lo que está más arriba (el techo
        # de una habitación, un alero) no es obstáculo para volar por debajo y
        # sin esto tapaba toda la grilla (03_brechas.md, C4). Va igual al mapa 3D.
        drone = np.asarray(drone_position, dtype=float).reshape(3)
        drone_h = self.home_down - drone[2]
        top = c.max_height
        if c.max_height_above_drone > 0.0:
            top = min(top, drone_h + c.max_height_above_drone)
        floor = c.min_height
        if c.floor_slope_deg > 0.0 and pts.shape[0]:
            # El piso "sube" con la distancia: un error de actitud de 1-2° (EKF,
            # pose interpolada, cabeceo) levanta un retorno del piso a 20 m
            # 0.3-0.7 m y lo convierte en pared. Cerca no cambia nada.
            horiz = np.hypot(pts[:, 0] - origin[0], pts[:, 1] - origin[1])
            floor = c.min_height + horiz * math.tan(math.radians(c.floor_slope_deg))
        in_band = (heights >= floor) & (heights <= top)
        hits_ne = pts[in_band, :2]
        hits_h = heights[in_band]
        fov = math.radians(c.sensor_fov_deg if fov_deg is None else float(fov_deg))
        no_hit = c.no_hit_free_range if no_hit_range is None else max(0.0, float(no_hit_range))
        ends = free_ray_ends(origin[:2], hits_ne, n_bins=c.free_ray_bins,
                             no_hit_range=0.0 if starved else no_hit,
                             fov_center=sensor_heading, fov=fov,
                             max_range=c.max_range, neighbor_bins=c.free_ray_neighbors,
                             split=True, hit_heights=hits_h)
        if self._prior_ref is not None:
            self._prior_ref.add(float(stamp), hits_ne, origin[:2])
        self.grid.update(origin[:2], hits_ne, ends[0], stamp=float(stamp), weak_ends_ne=ends[1],
                         hit_heights=hits_h, sensor_height=self.home_down - origin[2],
                         end_heights=ends[2])
        self.voxels.insert(pts[heights >= c.voxel_min_height], sensor_origin=origin,
                           stamp=float(stamp))
        if c.forget_after > 0.0 and float(stamp) - self._last_forget >= c.forget_period:
            self._last_forget = float(stamp)
            self.forgotten += self.grid.forget_transient(float(stamp), c.forget_after,
                                                         c.forget_max_hits, drone[:2],
                                                         c.forget_radius)
            self.voxels.forget_transient(float(stamp), c.forget_after, c.forget_max_hits,
                                         drone[:2], c.forget_radius)

        keep = ((heights >= max(c.min_height, drone_h - c.sector_band_below - c.sector_store_margin))
                & (heights <= drone_h + c.sector_band_above + c.sector_store_margin))
        rel = pts[:, :2] - drone[:2]
        keep &= np.hypot(rel[:, 0], rel[:, 1]) <= c.sector_range + SECTOR_STORE_EXTRA_RANGE
        if not starved:
            self._mark_seen(float(stamp), sensor_heading, fov)
        previous = self._sources.get(source)
        if not starved and (previous is None or float(stamp) >= previous[0]):
            self._sources[source] = (float(stamp), pts[keep, :2].copy(), heights[keep].copy(),
                                     int(min_points if min_points is not None
                                         else c.sector_min_points))
        self.clouds_integrated += 1
        self.points_integrated += int(pts.shape[0])
        return int(pts.shape[0])

    def _min_useful_points(self, min_cloud_points):
        """Con menos puntos que esto la nube es de un sensor ciego.

        - Explícito (`min_cloud_points`): un telémetro pasa 0 (sin eco no
          devuelve nada y eso no es estar ciego).
        - Campo >= 180° (lidar): siempre ve algo (piso, una pared).
        - Cámara: 0. Una nube vacía es "mirando a un espacio abierto"; la
          cámara ciega se avisa aparte, con el telémetro (`_camera_blind`).
        """
        c = self.cfg
        if min_cloud_points is not None:
            return int(min_cloud_points)
        return c.min_cloud_points if c.sensor_fov_deg >= 180.0 else 0

    def _camera_blind(self, n_points, stamp):
        """True si la cámara lleva más de `blind_after` s sin ver lo que el
        telémetro sí ve (revisión de casos de falla, 2). Sólo para avisar."""
        c = self.cfg
        # abs: el telémetro (100 Hz) suele ir por delante de la nube (latencia).
        echo_is_recent = abs(stamp - self.last_echo_stamp) <= c.blind_echo_age
        contradicts = c.blind_min_points > 0 and echo_is_recent and n_points < c.blind_min_points
        if not contradicts:
            self._blind_since = None
            return False
        if self._blind_since is None:
            self._blind_since = stamp
        return stamp - self._blind_since >= c.blind_after

    def _mark_seen(self, stamp, heading, fov):
        if fov >= 2.0 * math.pi - 1e-6:
            np.maximum(self._seen, stamp, out=self._seen)
            return
        n = self.cfg.sector_bins
        centers = np.arange(n) * (2.0 * math.pi / n)
        diff = np.abs(np.arctan2(np.sin(centers - heading), np.cos(centers - heading)))
        inside = diff <= fov / 2.0
        self._seen[inside] = np.maximum(self._seen[inside], stamp)

    def map_sectors(self, drone_position):
        """Sectores calculados con las celdas ocupadas del mapa cerca del dron.

        Le da memoria a la evasión: con una cámara de 87° de campo, una pared que
        quedó al costado sigue existiendo aunque el sensor ya no la vea.
        """
        c = self.cfg
        g = self.grid
        rows, cols = g.to_cells(np.array([[drone_position[0], drone_position[1]]]))
        span = int(math.ceil(c.sector_range / g.resolution))
        r0, r1 = max(0, rows[0] - span), min(g.shape[0], rows[0] + span + 1)
        c0, c1 = max(0, cols[0] - span), min(g.shape[1], cols[0] + span + 1)
        if r0 >= r1 or c0 >= c1:
            return np.full(c.sector_bins, INF)
        window = g.known[r0:r1, c0:c1] & (g.log_odds[r0:r1, c0:c1] >= g.occ_l)
        rr, cc = np.nonzero(window)
        if rr.size == 0:
            return np.full(c.sector_bins, INF)
        centers = g.cell_centers(rr + r0, cc + c0)
        ranges, _ = compute_sectors(centers - np.asarray(drone_position[:2], dtype=float),
                                    n_bins=c.sector_bins, max_range=c.sector_range)
        return ranges

    def live_sectors(self, now, drone_position):
        """`(ranges, stamp_más_nuevo)` de las fuentes en vivo, relativos a la
        posición actual del dron, con la franja de alturas actual."""
        c = self.cfg
        drone = np.asarray(drone_position, dtype=float).reshape(3)
        drone_h = (self.home_down if self.home_down is not None else drone[2]) - drone[2]
        lo = max(c.min_height, drone_h - c.sector_band_below)
        hi = drone_h + c.sector_band_above
        lists, newest = [], -math.inf
        for stamp, ne, heights, min_points in self._sources.values():
            if now - stamp > c.sector_timeout:
                continue
            band = (heights >= lo) & (heights <= hi)
            ranges, _ = compute_sectors(ne[band] - drone[:2], n_bins=c.sector_bins,
                                        max_range=c.sector_range, min_points=min_points)
            lists.append(ranges)
            newest = max(newest, stamp)
        merged = merge_sectors(lists)
        return (merged if merged is not None else np.full(c.sector_bins, INF)), newest

    def sector_info(self, now, drone_position):
        """Sectores para la evasión: en vivo y con la memoria del mapa.

        La memoria (celdas ocupadas de la grilla) sirve para no olvidar una
        pared que salió del campo de visión, pero NO tiene que disparar una
        huida de emergencia: un punto espurio queda en la grilla un par de
        nubes después de que el sensor deja de verlo. Por eso se publica
        también `live` (sólo fuentes en vivo) y la misión decide la emergencia
        con eso.
        """
        c = self.cfg
        if not _finite(drone_position, 3):
            # Sin pose no hay "alrededor del dron": no fresco (no se publica).
            empty = np.full(c.sector_bins, INF)
            return SectorInfo(ranges=empty, live=empty.copy(), stamp=-math.inf,
                              fresh=False, seen_age=np.full(c.sector_bins, INF))
        live, newest = self.live_sectors(now, drone_position)
        ranges = live
        if c.sectors_from_map:
            ranges = np.minimum(live, self.map_sectors(drone_position))
        if math.isfinite(newest):
            seen_age = np.where(np.isfinite(self._seen), np.maximum(newest - self._seen, 0.0), INF)
        else:
            seen_age = np.full(c.sector_bins, INF)
        return SectorInfo(ranges=ranges, live=live, stamp=newest,
                          fresh=math.isfinite(newest), seen_age=seen_age)

    def sectors(self, now, drone_position):
        """Sectores combinados (mínimo) de las fuentes frescas + el mapa."""
        return self.sector_info(now, drone_position).ranges

    def has_fresh_source(self, now):
        return any(now - stamp <= self.cfg.sector_timeout for stamp, *_ in self._sources.values())

    # ------------------------------------------------------------------
    def capture_state(self):
        """Copia rápida para procesar afuera del lock (ver `MapState`)."""
        voxels, voxel_views = self.voxels.points(self.cfg.voxel_min_hits, with_views=True)
        cells, views = self.grid.occupied_points(with_views=True)
        return MapState(grid_snapshot=self.grid.snapshot(), cells=cells, views=views,
                        voxel_points=voxels, voxel_views=voxel_views,
                        home_down=self.home_down or 0.0, trajectory=list(self.trajectory),
                        clouds_integrated=self.clouds_integrated,
                        points_integrated=self.points_integrated, cfg=self.cfg,
                        walls=list(self.walls), home_ne=self.home_ne,
                        grid_top=self.grid.top.copy())

    def extract_walls(self, state=None):
        """Paredes del mapa. Con `state` (de `capture_state()`) trabaja sobre la
        copia y no toca la grilla: se puede llamar sin el lock del nodo
        (pero no en paralelo consigo misma: el `WallTracker` es uno solo)."""
        t0 = time.monotonic()
        if state is None:
            state = self.capture_state()
        walls = self.extractor.extract(state.cells, state.views, state.voxel_points,
                                       state.voxel_views, home_down=state.home_down,
                                       min_height=self.cfg.min_height)
        annotate_3d(walls, state.voxel_points, home_down=state.home_down)
        self.walls = self.tracker.assign(walls)
        state.walls = self.walls
        self.last_extract_sec = time.monotonic() - t0
        return self.walls

    def snapshot(self, stamp=0.0):
        return self.grid.snapshot(stamp)

    # ------------------------------------------------------------------
    # Mapa previo (prior_map.py)
    # ------------------------------------------------------------------
    def load_prior(self, prior, position_ned=None, offset=(0.0, 0.0, 0.0)):
        """Carga un mapa guardado y lo ancla a donde está el dron AHORA.

        Hay que llamarlo con el dron en tierra sobre la marca de despegue del
        vuelo de mapeo (y mirando igual). `offset` = (n, e, rumbo en rad): el
        despegue de hoy está corrido eso respecto del de entonces. Borra el
        mapa en vivo (en tierra no hay casi nada) para no mezclar dos previos.
        Sin pose todavía, el ancla queda pendiente hasta la primera posición
        (`ensure_prior_anchored`). Devuelve un texto para el log; lanza
        PriorMapError si no corresponde.
        """
        here = None
        if position_ned is not None:
            self._check_on_ground(position_ned, 'cargar el mapa en tierra, sobre la marca de '
                                                'despegue del vuelo de mapeo')
            here = (float(position_ned[0]), float(position_ned[1]))
        if len(offset) != 3 or not all(math.isfinite(float(v)) for v in offset):
            raise PriorMapError(f'desplazamiento del ancla inválido: {offset}')
        same_session = here is not None and self._same_session(prior, offset)
        drone_here = here
        if same_session:
            here = tuple(self.home_ne)
        self.reset()
        self._loaded_at = drone_here
        self._prior = prior
        self._prior_offset = tuple(float(v) for v in offset)
        if here is not None:
            self.home_ne = here
            if same_session:
                # Recargarlo otra vez tiene que dar lo mismo.
                self._saved_homes[prior.name] = here
            return self._apply_prior() + (' (mismo despegue del mapeo)' if same_session else '')
        return f'mapa {prior.name} cargado: se ancla con la primera posición del dron'

    def remember_saved(self, name, home_ne):
        """Anota un mapa guardado por este nodo y el despegue con que se hizo."""
        if home_ne is not None:
            self._saved_homes[str(name)] = tuple(float(v) for v in home_ne)

    def _same_session(self, prior, offset):
        """True si el mapa lo guardó este nodo y el despegue no cambió desde entonces.

        Entonces el marco del EKF es el mismo y el mapa ya está donde va: se
        ancla en su despegue, no donde quedó el dron. Al volver del mapeo el
        dron aterriza a 0.3-0.6 m de la marca; anclar ahí corría todo el mapa
        eso y la ruta aterrizaba por "el mapa no coincide" (Gazebo, caso 18).
        """
        if self.home_ne is None or any(float(v) != 0.0 for v in offset):
            return False
        return self._saved_homes.get(prior.name) == tuple(self.home_ne)

    def unload_prior(self, position_ned=None):
        """Descarta el mapa previo (y el mapa en vivo). Sólo en tierra: en el
        aire dejaría a la evasión sin las paredes que todavía no volvió a ver."""
        if position_ned is not None:
            self._check_on_ground(position_ned, 'descargar el mapa con el dron en tierra')
        name = self._prior.name if self._prior is not None else None
        self.reset()
        return f'mapa {name} descargado' if name else 'no había mapa previo: mapa vacío'

    def _check_on_ground(self, position_ned, advice):
        """PriorMapError si la posición no sirve o el dron está volando."""
        if not _finite(position_ned, 3):
            raise PriorMapError('posición no válida: no se puede anclar el mapa')
        if (self.home_down is not None
                and self.home_down - float(position_ned[2]) > AIRBORNE_HEIGHT):
            raise PriorMapError(f'el dron está en el aire: {advice}')

    def _apply_prior(self):
        """Siembra la grilla con el previo, anclado en `home_ne`."""
        prior = self._prior
        dn, de, yaw = self._prior_offset
        anchor = Anchor(old_home=prior.home_ne, new_home=self.home_ne,
                        offset_n=dn, offset_e=de, yaw=yaw)
        moved = resample(prior, anchor, self.grid.resolution)
        logodds, known = seed_logodds(moved.values, self.cfg.prior_occupied_logodds,
                                      self.cfg.prior_free_logodds)
        views = None
        if prior.occupied_views is not None and len(prior.occupied_views):
            v = prior.occupied_views
            views = np.hstack((anchor.to_new(v[:, :2]), anchor.rotate(v[:, 2:4])))
        seeded = self.grid.seed(moved.origin_n, moved.origin_e, logodds, known,
                                top=moved.top, views=views)
        self._prior_ref = PriorReference(moved)
        return (f'mapa {prior.name} anclado en ({self.home_ne[0]:.1f}, {self.home_ne[1]:.1f}): '
                f'{seeded} celdas')

    def ensure_prior_anchored(self):
        """Ancla un previo pendiente en cuanto se conoce el despegue. Devuelve
        el texto para el log, o None si no había nada que hacer."""
        if self._prior is None or self._prior_ref is not None or self.home_ne is None:
            return None
        self._loaded_at = self.home_ne
        return self._apply_prior()

    def prior_status(self, with_offset=False):
        """Lo que la misión necesita saber del mapa previo (`PriorMapStatus`).

        `with_offset`: además busca cuánto está corrido el mapa respecto de lo
        que se ve (`PriorReference.estimate_offset`, unos ms en la Jetson: el
        nodo lo hace a 1 Hz, no en cada nube). NaN = no se sabe todavía.
        """
        anchored = self._prior_ref is not None
        agreement, hits = self._prior_ref.agreement() if anchored else (math.nan, 0)
        anchor = self.home_ne if anchored else (math.nan, math.nan)
        loaded_at = self._loaded_at if anchored and self._loaded_at else (math.nan, math.nan)
        offset_m = offset_yaw_deg = math.nan
        if with_offset and anchored:
            estimate = self._prior_ref.estimate_offset(self.home_ne)
            if estimate is not None:
                offset_m, offset_yaw_deg = estimate.distance, math.degrees(estimate.yaw)
        return {'name': self._prior.name if self._prior is not None else '',
                'loaded': anchored, 'agreement': float(agreement), 'hits': int(hits),
                'anchor_n': float(anchor[0]), 'anchor_e': float(anchor[1]),
                'loaded_n': float(loaded_at[0]), 'loaded_e': float(loaded_at[1]),
                'offset_m': float(offset_m), 'offset_yaw_deg': float(offset_yaw_deg)}

    def known_fraction(self, area):
        """Fracción conocida (libre u ocupada) de un rectángulo [n0, e0, n1, e1]."""
        g = self.grid
        n0, e0, n1, e1 = area
        r0, c0 = g.to_cells(np.array([[n0, e0]]))
        r1, c1 = g.to_cells(np.array([[n1, e1]]))
        r0, r1 = sorted((int(r0[0]), int(r1[0])))
        c0, c1 = sorted((int(c0[0]), int(c1[0])))
        total = max(1, (r1 - r0 + 1) * (c1 - c0 + 1))
        rs0, rs1 = max(0, r0), min(g.shape[0], r1 + 1)
        cs0, cs1 = max(0, c0), min(g.shape[1], c1 + 1)
        if rs0 >= rs1 or cs0 >= cs1:
            return 0.0
        return float(np.count_nonzero(g.known[rs0:rs1, cs0:cs1])) / total
