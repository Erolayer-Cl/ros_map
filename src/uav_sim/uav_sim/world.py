#!/usr/bin/env python3
"""Mundo simulado: ray casting del lidar, modelo del dron y chequeo de choques.

Python puro + numpy. No intenta ser un simulador físico: alcanza con que el
lidar vea la misma geometría que vería en Unreal y que el dron siga el setpoint
con velocidad y aceleración limitadas, para probar el mapeo y el esquive de
punta a punta en segundos.

El lidar devuelve los puntos **en el marco del sensor, ejes FLU**, igual que
`airsim_node` de Cosys-AirSim (que invierte y/z de su FRD interno). Así la
cadena de transformaciones del mapper se ejercita completa: si hubiera un
error de signo en `SensorMount`, el mapa saldría espejado y las pruebas lo
detectarían.
"""

import math
from dataclasses import dataclass

import numpy as np

INF = float('inf')


def quat_from_euler(roll, pitch, yaw):
    """[w, x, y, z], convención ZYX de PX4 (FRD -> NED)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def rot_from_quat(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


class DynamicBox:
    """Caja que aparece y/o se mueve por una poligonal `[[t, n, e], ...]`.

    `aparece`: `{t: s}` (desde el arranque de la simulación) o
    `{cuando_norte_mayor: m}` (cuando el dron pasa ese norte: un obstáculo
    "súbito" que aparece justo delante). Antes de aparecer no existe; después
    del último punto queda quieta ahí.
    """

    def __init__(self, spec):
        self.size = np.asarray(spec.get('tamano', [1.0, 1.0, 4.0]), dtype=float)
        self.base = float(spec.get('base', 0.0))
        self.path = np.asarray(spec['trayectoria'], dtype=float).reshape(-1, 3)
        self.appear = dict(spec.get('aparece', {'t': 0.0}))
        self.t0 = float(self.appear['t']) if 't' in self.appear else None

    def update_trigger(self, t, position):
        if self.t0 is None and position is not None and \
                position[0] > float(self.appear.get('cuando_norte_mayor', math.inf)):
            self.t0 = t

    def primitive(self, t):
        if self.t0 is None or t < self.t0:
            return None
        tr = t - self.t0
        p = self.path
        ne = p[-1, 1:]
        for i in range(len(p) - 1):
            if tr <= p[i + 1, 0]:
                a = (tr - p[i, 0]) / max(p[i + 1, 0] - p[i, 0], 1e-9)
                ne = p[i, 1:] + max(0.0, a) * (p[i + 1, 1:] - p[i, 1:])
                break
        center = np.array([ne[0], ne[1], -(self.base + self.size[2] / 2.0)])
        return center, np.eye(3), self.size / 2.0


def _raycast_boxes(o, d, boxes):
    """Distancia al primer impacto contra cajas orientadas (inf si no choca)."""
    best = np.full(d.shape[0], INF)
    with np.errstate(divide='ignore', invalid='ignore'):
        for center, rot, half in boxes:
            ol = rot.T @ (o - center)
            dl = d @ rot          # = (rot.T @ d.T).T
            inv = np.where(np.abs(dl) < 1e-12, 1e12, 1.0 / np.where(dl == 0, 1e-12, dl))
            t1 = (-half - ol) * inv
            t2 = (half - ol) * inv
            tmin = np.max(np.minimum(t1, t2), axis=1)
            tmax = np.min(np.maximum(t1, t2), axis=1)
            hit = (tmax >= np.maximum(tmin, 0.0)) & (tmax > 0)
            t = np.where(tmin > 0, tmin, 0.0)
            best = np.where(hit & (t < best), t, best)
    return best


class World:

    def __init__(self, scenario):
        self.scenario = scenario
        self.boxes = []
        for box in scenario.boxes:
            rot = box.rotation()
            self.boxes.append((box.center.astype(float), rot, box.size.astype(float) / 2.0))
        self._static_boxes = list(self.boxes)
        # Paredes/cajas lisas (`lisa: true`): una cámara estéreo no les saca
        # puntos (no hay textura que correlacionar); el lidar y un telémetro sí.
        self.smooth_boxes = [(b.center.astype(float), b.rotation(), b.size.astype(float) / 2.0)
                             for b in scenario.boxes if getattr(b, 'smooth', False)]
        sim = getattr(scenario, 'simulation', None) or {}
        self.dynamic = [DynamicBox(d) for d in sim.get('dinamicos', []) or []]
        self.cylinders = list(scenario.cylinders)
        self.ground = scenario.ground

    def set_time(self, t, drone_position=None):
        """Mueve los obstáculos dinámicos al instante t."""
        if not self.dynamic:
            return
        boxes = list(self._static_boxes)
        for d in self.dynamic:
            d.update_trigger(t, drone_position)
            prim = d.primitive(t)
            if prim is not None:
                boxes.append(prim)
        self.boxes = boxes

    def raycast(self, origin, directions, max_range):
        """Distancia al primer impacto de cada rayo (inf si no choca)."""
        o = np.asarray(origin, dtype=float).reshape(3)
        d = np.asarray(directions, dtype=float).reshape(-1, 3)
        best = _raycast_boxes(o, d, self.boxes)
        with np.errstate(divide='ignore', invalid='ignore'):
            for cyl in self.cylinders:
                ox, oy = o[0] - cyl.center_ne[0], o[1] - cyl.center_ne[1]
                a = d[:, 0] ** 2 + d[:, 1] ** 2
                b = 2.0 * (ox * d[:, 0] + oy * d[:, 1])
                c = ox * ox + oy * oy - cyl.radius ** 2
                disc = b * b - 4 * a * c
                ok = (disc >= 0) & (a > 1e-12)
                sq = np.sqrt(np.where(ok, disc, 0.0))
                t_near = (-b - sq) / np.where(a > 1e-12, 2 * a, 1.0)
                t_far = (-b + sq) / np.where(a > 1e-12, 2 * a, 1.0)
                t = np.where(t_near > 0, t_near, t_far)
                z = o[2] + t * d[:, 2]
                side = ok & (t > 0) & (z >= cyl.top_d) & (z <= cyl.bottom_d)
                best = np.where(side & (t < best), t, best)
                # Tapa superior (rayos desde arriba).
                tz = (cyl.top_d - o[2]) / np.where(np.abs(d[:, 2]) < 1e-12, 1e-12, d[:, 2])
                px = ox + tz * d[:, 0]
                py = oy + tz * d[:, 1]
                cap = (tz > 0) & (px * px + py * py <= cyl.radius ** 2)
                best = np.where(cap & (tz < best), tz, best)
            if self.ground:
                tg = (0.0 - o[2]) / np.where(d[:, 2] > 1e-12, d[:, 2], np.nan)
                ground = np.isfinite(tg) & (tg > 0)
                best = np.where(ground & (tg < best), tg, best)
        best[best > max_range] = INF
        return best

    def smooth_hits(self, origin, directions, distances):
        """Máscara de los rayos cuyo primer impacto (`distances`, de `raycast`)
        cae en una superficie lisa."""
        d = np.asarray(directions, dtype=float).reshape(-1, 3)
        dist = np.asarray(distances, dtype=float).reshape(-1)
        if not self.smooth_boxes or d.shape[0] == 0:
            return np.zeros(d.shape[0], dtype=bool)
        smooth = _raycast_boxes(np.asarray(origin, dtype=float).reshape(3), d, self.smooth_boxes)
        hit = np.isfinite(dist) & np.isfinite(smooth)
        hit[hit] = np.abs(smooth[hit] - dist[hit]) < 1e-6
        return hit

    def clearance(self, position):
        """Distancia del punto a la superficie sólida más cercana (piso aparte)."""
        p = np.asarray(position, dtype=float)
        best = INF
        for center, rot, half in self.boxes:
            local = rot.T @ (p - center)
            delta = np.maximum(np.abs(local) - half, 0.0)
            best = min(best, float(np.linalg.norm(delta)))
        for cyl in self.cylinders:
            radial = max(0.0, math.hypot(p[0] - cyl.center_ne[0], p[1] - cyl.center_ne[1]) - cyl.radius)
            vertical = max(0.0, cyl.top_d - p[2], p[2] - cyl.bottom_d)
            best = min(best, math.hypot(radial, vertical))
        return best


@dataclass
class LidarModel:
    """Lidar giratorio genérico. Por defecto imita un Livox Mid-360:
    360° horizontal, -7°..+52° vertical, montado arriba del dron."""

    channels: int = 16
    vertical_min_deg: float = -7.0
    vertical_max_deg: float = 52.0
    horizontal_samples: int = 360
    horizontal_fov_deg: float = 360.0
    max_range: float = 40.0
    mount_frd: tuple = (0.0, 0.0, -0.15)
    mount_rpy_deg: tuple = (0.0, 0.0, 0.0)    # como Roll/Pitch/Yaw en settings.json
    noise_std: float = 0.01
    cloud_latency: float = 0.0                # s entre la captura y la entrega de la nube
    smooth_dropout: float = 0.0               # fracción de puntos perdidos en superficies lisas
                                              # (estéreo pasiva ~0.97; lidar y cámara activa 0)

    def mount_rotation(self):
        roll, pitch, yaw = (math.radians(v) for v in self.mount_rpy_deg)
        return rot_from_quat(quat_from_euler(roll, pitch, yaw))

    def directions_frd(self):
        if self.channels == 1:
            elev = np.array([math.radians(self.vertical_max_deg)])
        else:
            elev = np.radians(np.linspace(self.vertical_min_deg, self.vertical_max_deg, self.channels))
        half = math.radians(self.horizontal_fov_deg) / 2.0
        if self.horizontal_fov_deg >= 359.9:
            azim = np.linspace(-math.pi, math.pi, self.horizontal_samples, endpoint=False)
        else:
            azim = np.linspace(-half, half, self.horizontal_samples)
        ev, az = np.meshgrid(elev, azim, indexing='ij')
        ev, az = ev.reshape(-1), az.reshape(-1)
        # FRD: x adelante, y derecha, z abajo. Elevación positiva = hacia arriba.
        return np.column_stack((np.cos(ev) * np.cos(az), np.cos(ev) * np.sin(az), -np.sin(ev)))

    def scan(self, world, position_ned, q, rng=None):
        """Devuelve los impactos en el marco del sensor, ejes FLU (como AirSim)."""
        dirs_sensor = self.directions_frd()
        rot = rot_from_quat(q)
        origin = np.asarray(position_ned, dtype=float) + rot @ np.asarray(self.mount_frd, dtype=float)
        dirs_world = dirs_sensor @ (rot @ self.mount_rotation()).T
        dist = world.raycast(origin, dirs_world, self.max_range)
        if self.smooth_dropout > 0.0 and hasattr(world, 'smooth_hits'):
            smooth = world.smooth_hits(origin, dirs_world, dist)
            if np.any(smooth):
                draw = (rng.random(dist.shape[0]) if rng is not None
                        else np.zeros(dist.shape[0]))
                dist = np.where(smooth & (draw < self.smooth_dropout), INF, dist)
        hit = np.isfinite(dist)
        d = dist[hit]
        if self.noise_std > 0 and rng is not None:
            d = d + rng.normal(0.0, self.noise_std, d.shape)
        pts_frd = dirs_sensor[hit] * d[:, None]
        return pts_frd * np.array([1.0, -1.0, -1.0])


@dataclass
class RangefinderModel:
    """Telémetro de un rayo (TF-Luna por defecto: 0.2-8 m, 2°, ±2 cm).

    `read()` devuelve la distancia como la publicaría el driver: inf sin eco,
    o la distancia medida.
    """

    name: str = 'tfluna'
    mount_frd: tuple = (0.15, 0.0, -0.02)
    bearing_deg: float = 0.0          # rumbo del haz respecto del frente del dron
    min_range: float = 0.2
    max_range: float = 8.0
    fov_deg: float = 2.0
    noise_std: float = 0.02
    no_hit_range: float = 6.0         # m que el mapper da por libres sin eco

    @classmethod
    def from_spec(cls, spec):
        """De un dict de escenario/QA (claves en español o como el dataclass)."""
        spec = dict(spec or {})
        alias = {'nombre': 'name', 'montaje': 'mount_frd', 'rumbo': 'bearing_deg',
                 'min': 'min_range', 'max': 'max_range', 'campo': 'fov_deg',
                 'ruido': 'noise_std', 'sin_eco_libre': 'no_hit_range'}
        kwargs = {alias.get(k, k): v for k, v in spec.items()}
        if 'mount_frd' in kwargs:
            kwargs['mount_frd'] = tuple(float(v) for v in kwargs['mount_frd'])
        return cls(**kwargs)

    def direction_frd(self):
        b = math.radians(self.bearing_deg)
        return np.array([math.cos(b), math.sin(b), 0.0])

    def read(self, world, position_ned, q, rng=None):
        rot = rot_from_quat(q)
        origin = np.asarray(position_ned, dtype=float) + rot @ np.asarray(self.mount_frd, dtype=float)
        dist = float(world.raycast(origin, (rot @ self.direction_frd()).reshape(1, 3),
                                   self.max_range)[0])
        if not math.isfinite(dist):
            return INF
        if self.noise_std > 0 and rng is not None:
            dist += float(rng.normal(0.0, self.noise_std))
        return dist


class SimVehicle:
    """Multirrotor de juguete: sigue posición + velocidad feedforward como el
    controlador de PX4, con límites de velocidad, aceleración y giro."""

    def __init__(self, position=(0.0, 0.0, 0.0), yaw=0.0, max_speed=4.0, max_accel=3.0,
                 kp=1.0, max_yaw_rate=1.2, land_speed=0.7, tilt_from_accel=False,
                 wind=None, gusts=0.0, gust_period=6.0):
        self.position = np.array(position, dtype=float)
        self.velocity = np.zeros(3)
        self.yaw = float(yaw)
        self.max_speed = max_speed
        self.max_accel = max_accel
        self.kp = kp
        self.max_yaw_rate = max_yaw_rate
        self.land_speed = land_speed
        self.armed = False
        self.offboard = False
        self.landing = False
        # Entorno real: el multirrotor acelera inclinándose (a = g·tan θ), así
        # que al acelerar o frenar los sensores fijos al cuerpo miran al piso o
        # al techo; y el viento empuja (deriva que el control no compensa).
        self.tilt_from_accel = bool(tilt_from_accel)
        self.accel = np.zeros(3)
        self.wind = np.zeros(2) if wind is None else np.asarray(wind, dtype=float).reshape(2)
        self.gusts = float(gusts)
        self.gust_period = float(gust_period)
        self.time = 0.0

    @property
    def q(self):
        if not self.tilt_from_accel:
            return quat_from_euler(0.0, 0.0, self.yaw)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        forward = self.accel[0] * cy + self.accel[1] * sy
        right = -self.accel[0] * sy + self.accel[1] * cy
        g = 9.81
        limit = math.radians(35.0)
        pitch = max(-limit, min(limit, -math.atan2(forward, g)))   # adelante = nariz abajo
        roll = max(-limit, min(limit, math.atan2(right, g)))
        return quat_from_euler(roll, pitch, self.yaw)

    def wind_at(self, t):
        if not np.any(self.wind) and self.gusts <= 0.0:
            return np.zeros(2)
        norm = float(np.linalg.norm(self.wind))
        direction = self.wind / norm if norm > 1e-9 else np.array([0.0, 1.0])
        gust = self.gusts * max(0.0, math.sin(2.0 * math.pi * t / max(self.gust_period, 0.1)))
        return self.wind + direction * gust

    def step(self, dt, setpoint=None, velocity_ff=None):
        if self.landing:
            self.velocity = np.array([0.0, 0.0, self.land_speed])
            self.position = self.position + self.velocity * dt
            if self.position[2] >= 0.0:
                self.position[2] = 0.0
                self.velocity[:] = 0.0
                self.armed = False
                self.landing = False
            return
        if not self.armed or setpoint is None:
            self.velocity[:] = 0.0
            return
        target = np.array(setpoint[:3], dtype=float)
        cmd = self.kp * (target - self.position)
        if velocity_ff is not None:
            cmd[:2] += np.asarray(velocity_ff, dtype=float)
        horiz = math.hypot(cmd[0], cmd[1])
        if horiz > self.max_speed:
            cmd[:2] *= self.max_speed / horiz
        cmd[2] = max(-2.0, min(2.0, cmd[2]))
        dv = cmd - self.velocity
        dv_norm = float(np.linalg.norm(dv))
        if dv_norm > self.max_accel * dt:
            dv *= self.max_accel * dt / dv_norm
        self.velocity = self.velocity + dv
        # La actitud sigue a la aceleración con la dinámica del lazo de actitud
        # (~0.2 s), no a saltos de un paso de integración al otro.
        alpha = min(1.0, dt / 0.2)
        self.accel = self.accel + (dv / max(dt, 1e-6) - self.accel) * alpha
        self.position = self.position + self.velocity * dt
        self.time += dt
        if -self.position[2] > 0.3:
            self.position[:2] = self.position[:2] + self.wind_at(self.time) * dt
        if self.position[2] > 0.0:          # no atravesar el piso
            self.position[2] = 0.0
            self.velocity[2] = min(self.velocity[2], 0.0)
        yaw_sp = setpoint[3]
        if yaw_sp is not None and math.isfinite(yaw_sp):
            delta = math.atan2(math.sin(yaw_sp - self.yaw), math.cos(yaw_sp - self.yaw))
            limit = self.max_yaw_rate * dt
            self.yaw += max(-limit, min(limit, delta))
            self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
