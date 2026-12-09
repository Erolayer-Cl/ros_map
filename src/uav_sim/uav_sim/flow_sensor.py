"""Sensor de flujo óptico emulado (como un ARK Flow / Holybro H-Flow). Python puro.

Calcula, a partir de la pose exacta del simulador y de la distancia al piso, lo
que mediría un sensor de flujo óptico mirando hacia abajo, en el formato de
`px4_msgs/SensorOpticalFlow`. Lo usa `flow_sensor_node` con el modelo
`x500_ideal` de Gazebo: el plugin de flujo óptico de PX4 necesita OpenCV y no
siempre compila.

Convención (la del EKF2 de PX4, ver optical_flow_fusion.cpp):
    flow_rate = -pixel_flow / dt        gyro_rate = -delta_angle / dt
    flow_rate - gyro_rate = (v_y, -v_x) · cos(inclinación) / altura
con v la velocidad del sensor en ejes del cuerpo (FRD) y `range` la distancia
al piso a lo largo del eje de la cámara (altura / cos(inclinación)). De ahí:
    pixel_flow = ∫ (ω_x - v_y / range,  ω_y + v_x / range) dt
con ω la velocidad angular del cuerpo (FRD). El giro no se manda
(`delta_angle_available = False`): PX4 integra su propio giróscopo, como con
un sensor que no trae IMU.

Lo que NO emula: piso sin textura o con poca luz (supone que siempre hay
textura; el sensor real ahí da calidad 0), reflejos ni desenfoque.
"""
import math
from dataclasses import dataclass

import numpy as np

# ENU (Gazebo) -> NED, y cuerpo FLU (Gazebo) -> FRD.
ENU_TO_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
FLU_TO_FRD = np.diag([1.0, -1.0, -1.0])


def quat_to_matrix(w, x, y, z):
    """Matriz de rotación (cuerpo -> mundo) de un cuaternión (w, x, y, z)."""
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if not n > 0.0:
        return None
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def enu_flu_to_ned_frd(position_enu, quat_wxyz):
    """(posición NED, rotación cuerpo FRD -> NED) desde la pose de Gazebo."""
    rot = quat_to_matrix(*quat_wxyz)
    if rot is None:
        return None, None
    p = ENU_TO_NED @ np.asarray(position_enu, dtype=float)
    return p, ENU_TO_NED @ rot @ FLU_TO_FRD


def rotation_vector(rot):
    """Vector de rotación (eje · ángulo) de una matriz de rotación."""
    cos_angle = max(-1.0, min(1.0, (np.trace(rot) - 1.0) / 2.0))
    angle = math.acos(cos_angle)
    axis = np.array([rot[2, 1] - rot[1, 2], rot[0, 2] - rot[2, 0], rot[1, 0] - rot[0, 1]])
    if angle < 1e-6:
        return axis / 2.0
    return axis * (angle / (2.0 * math.sin(angle)))


@dataclass
class FlowSample:
    timestamp_us: int
    integration_us: int
    pixel_flow: tuple          # rad integrados, (x, y) del cuerpo
    quality: int               # 0..255
    range_m: float             # distancia al piso usada (para diagnóstico)


class FlowEmulator:
    """Una muestra por par de poses consecutivas."""

    def __init__(self, noise_std=0.03, min_range=0.08, max_range=30.0,
                 max_flow_rate=7.4, max_dt=0.2, seed=0):
        self.noise_std = float(noise_std)          # rad/s
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self.max_flow_rate = float(max_flow_rate)  # rad/s (PAW3902 del ARK Flow)
        self.max_dt = float(max_dt)
        self._rng = np.random.default_rng(seed)
        self._last = None

    def reset(self):
        self._last = None

    def update(self, t, position_ned, rot_ned_frd, range_m):
        """Agrega una pose (t en s). Devuelve una `FlowSample` o None."""
        if rot_ned_frd is None or not np.all(np.isfinite(position_ned)):
            self._last = None
            return None
        last, self._last = self._last, (float(t), np.asarray(position_ned, dtype=float),
                                        np.asarray(rot_ned_frd, dtype=float))
        if last is None:
            return None
        t0, p0, r0 = last
        dt = float(t) - t0
        if not 0.0 < dt <= self.max_dt:
            return None
        v_frd = r0.T @ ((self._last[1] - p0) / dt)
        omega = rotation_vector(r0.T @ self._last[2]) / dt
        valid = (range_m is not None and math.isfinite(range_m)
                 and self.min_range <= range_m <= self.max_range)
        if valid:
            rate = np.array([omega[0] - v_frd[1] / range_m, omega[1] + v_frd[0] / range_m])
            rate += self._rng.normal(0.0, self.noise_std, 2)
            quality = 255 if float(np.max(np.abs(rate))) <= self.max_flow_rate else 0
        else:
            # Muy cerca del piso (apoyado) o sin piso a la vista: sin flujo útil.
            rate = omega[:2].copy()
            quality = 0
        flow = rate * dt
        return FlowSample(timestamp_us=int(round(float(t) * 1e6)),
                          integration_us=int(round(dt * 1e6)),
                          pixel_flow=(float(flow[0]), float(flow[1])), quality=int(quality),
                          range_m=float(range_m) if range_m is not None else float('nan'))


def ekf_compensated_flow(sample, omega_frd):
    """Lo que el EKF de PX4 compara con su predicción: flow_rate - gyro_rate
    (para las pruebas). `omega_frd`: velocidad angular real del cuerpo."""
    dt = sample.integration_us * 1e-6
    flow_rate = -np.asarray(sample.pixel_flow) / dt
    gyro_rate = -np.asarray(omega_frd)[:2]
    return flow_rate - gyro_rate


def ekf_predicted_flow(v_frd, range_m):
    """`Ekf::predictFlow` sin brazo de palanca: (v_y, -v_x) / range."""
    return np.array([v_frd[1], -v_frd[0]]) / range_m
