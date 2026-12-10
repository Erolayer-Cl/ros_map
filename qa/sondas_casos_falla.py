"""Sondas rápidas, sin ROS, de los casos de falla de docs/revision-casos-falla.md.

    PYTHONPATH=src/uav_wall_mapping:src/uav_mission python3 qa/sondas_casos_falla.py

Usa la configuración de mapper_imx219_stereo.yaml y los márgenes por defecto
de la misión. No es una prueba unitaria: imprime lo que pasa hoy en cada caso.
"""
import math
import numpy as np
from uav_wall_mapping.mapper_core import WallMapper, MapperConfig
from uav_wall_mapping.geometry import SensorMount, quat_from_yaw
from uav_wall_mapping.cloud import classify_range
from uav_mission.avoidance import VfhAvoider, AvoidConfig

STEREO = dict(resolution=0.1, sensor_fov_deg=73.0, no_hit_free_range=0.0, min_range=0.3,
              max_range=4.0, sector_range=4.0, sectors_from_map=True, sector_min_points=3,
              blind_min_points=30, max_height_above_drone=0.5)
TFLUNA = SensorMount((0.15, 0, 0), axes='frd')
POS = (0.0, 0.0, -1.5)          # 1.5 m sobre el despegue (home_down = 0)
Q = quat_from_yaw(0.0)
CAM = SensorMount((0.12, 0, 0), axes='frd')

def mapper():
    m = WallMapper(MapperConfig(**STEREO)); m.set_home(0.0); return m

def wall_points(x, y0=-1.5, y1=1.5, z0=-1.2, z1=0.8, step=0.05):
    """Pared plana delante (marco FRD del sensor): x adelante, z abajo."""
    ys, zs = np.meshgrid(np.arange(y0, y1, step), np.arange(z0, z1, step))
    return np.column_stack((np.full(ys.size, x), ys.ravel(), zs.ravel()))

av = VfhAvoider(AvoidConfig(robot_radius=0.45, safety_margin=0.35, stop_distance=1.3,
                            emergency_distance=0.7))
def vfh(m, t):
    info = m.sector_info(t, POS)
    seen = info.seen_age <= 1.0
    cmd = av.update(info.ranges, 0.0, 6.0, 0.0, speed=0.8, data_age=0.0, sensor_range=4.0,
                    live_ranges=info.live, seen=seen)
    av.reset()
    return info, cmd

print('== 1. Pared lisa: nube vacía de la estéreo ==')
m = mapper()
for k in range(5):
    m.integrate_sensor(np.zeros((0, 3)), CAM, POS, Q, 0.1 * k, source='stereo')
info, cmd = vfh(m, 0.4)
print(f'  frente: ranges={info.ranges[0]} visto={info.seen_age[0] <= 1.0} fresh={info.fresh}')
print(f'  VFH: dir={cmd.direction} desvia={cmd.deviated} bloq={cmd.blocked} '
      f'v_max={cmd.max_speed:.2f} m/s ahead={cmd.ahead:.2f} m  starved={m.starved_clouds}')

print('== 1c. Pared lisa a 1.0 m + TF-Luna con eco durante 4 s: cámara ciega ==')
m = mapper()
for k in range(40):
    t = 0.1 * k
    m.integrate_sensor(np.array([[0.85, 0.0, 0.0]]), TFLUNA, POS, Q, t, source='tfluna',
                       min_points=1, min_cloud_points=0, filter_outliers=False, fov_deg=2.0)
    m.integrate_sensor(np.zeros((0, 3)), CAM, POS, Q, t, source='stereo')
info, cmd = vfh(m, 3.9)
print(f'  frente: ranges={info.ranges[0]:.2f}  vistos ±20°: {int(np.sum(info.seen_age[[70, 71, 0, 1, 2]] <= 1.0))}/5 '
      f' aviso cámara ciega={m.camera_blind}  VFH: bloq={cmd.blocked} v_max={cmd.max_speed:.2f}')

print('== 1b. Misma pared a 1.0 m con textura (control) ==')
m = mapper()
for k in range(5):
    m.integrate_sensor(wall_points(0.88), CAM, POS, Q, 0.1 * k, source='stereo')
info, cmd = vfh(m, 0.4)
print(f'  frente: {info.ranges[0]:.2f} m  VFH: bloq={cmd.blocked} emerg={cmd.emergency} '
      f'v_max={cmd.max_speed:.2f} dir={cmd.direction}')

print('== 2. Pared muy cerca, con el campo real de la IMX219 (±36.5° H, ±25° V) ==')
def seen_wall(x):
    hy, hz = x * math.tan(math.radians(36.5)), x * math.tan(math.radians(25))
    ys, zs = np.meshgrid(np.linspace(-hy, hy, 60), np.linspace(-hz, hz, 40))
    return np.column_stack((np.full(ys.size, x), ys.ravel(), zs.ravel()))
for dc in (0.7, 0.6, 0.5, 0.45):
    m = mapper()
    m.integrate_sensor(seen_wall(dc - 0.12), CAM, POS, Q, 0.0, source='stereo')
    i = m.sector_info(0.0, POS)
    print(f'  pared a {dc:.2f} m del centro: live frente={i.live[0]:.2f} self_hits={m.self_hits}')
m = mapper(); t = 0.0
for dc in np.arange(2.0, 0.44, -0.05):
    m.integrate_sensor(seen_wall(dc - 0.12), CAM, (2.0 - dc, 0, -1.5), Q, t, source='stereo')
    t += 0.1
i = m.sector_info(t, (1.55, 0, -1.5))
cmd = av.update(i.ranges, 0.0, 5.0, 0.0, speed=0.8, sensor_range=4.0, live_ranges=i.live,
                seen=i.seen_age <= 1.0)
av.reset()
print(f'  acercándose hasta 0.45 m: live min={np.min(i.live)}  memoria min={np.min(i.ranges):.2f} '
      f'(sector {int(np.argmin(i.ranges))}; sector 0 = {i.ranges[0]})  VFH: bloq={cmd.blocked} '
      f'emerg={cmd.emergency} v_max={cmd.max_speed}')

print('== 3. Techo bajo: techo a 2.4 m, vuelo a 1.5 m ==')
for ceiling, alt in ((2.4, 1.5), (2.6, 1.5), (2.6, 1.7)):
    m = mapper(); pos = (0.0, 0.0, -alt)
    xs, ys = np.meshgrid(np.arange(1.0, 3.9, 0.05), np.arange(-1.0, 1.0, 0.05))
    # techo en FRD del sensor: z = -(ceiling - alt)
    pts = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, -(ceiling - alt))))
    for k in range(5):
        m.integrate_sensor(pts, CAM, pos, Q, 0.1 * k, source='stereo')
    cells, _ = m.grid.occupied_points(with_views=True)
    info = m.sector_info(0.4, pos)
    print(f'  techo {ceiling} m, vuelo {alt} m: celdas ocupadas={len(cells)}  '
          f'sector frente (mapa)={info.ranges[0]:.2f}')

print('== 4. Espejo: puntos "detrás" de una pared ya mapeada ==')
m = mapper()
for k in range(5):
    m.integrate_sensor(wall_points(2.0), CAM, POS, Q, 0.1 * k, source='stereo')
g = m.grid; r, c = g.to_cells(np.array([[2.12, 0.0]]))
before = g.log_odds[r[0], c[0]]
for k in range(5, 40):      # ahora la pared es un espejo: refleja una pared a 1.5 m detrás
    m.integrate_sensor(wall_points(3.6), CAM, POS, Q, 0.1 * k, source='stereo')
after = g.log_odds[r[0], c[0]]
info = m.sector_info(3.9, POS)
print(f'  log-odds celda de la pared: antes={before:.2f}  después de 3.5 s de reflejo={after:.2f} '
      f'(ocupada >= {g.occ_l:.2f})  live frente={info.live[0]:.2f}  ranges={info.ranges[0]:.2f}')

print('== 5. TF-Luna: lecturas raras ==')
for d, note in ((0.0, 'driver: amp baja -> 0'), (float("nan"), 'NaN'), (8.0, '= max_range'),
                (65.535, 'driver crudo 0xFFFF cm'), (-1.0, 'driver -1'), (0.15, 'bajo 0.2 m'),
                (float('inf'), 'inf')):
    print(f'  {note:24s} -> {classify_range(d, 0.2, 8.0)}')
