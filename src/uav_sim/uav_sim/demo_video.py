#!/usr/bin/env python3
"""Video del mapeo para mostrar el proyecto: la simulación offline grabada.

Corre `closed_loop.run` y, cada `--cada` segundos simulados, dibuja un cuadro:
a la izquierda el mapa que se va armando (grilla, paredes por tipo, la
geometría real tenue, trayectoria, dron con su campo de visión y el camino del
A*); a la derecha los números (estado, cobertura, paredes, despeje). Al final
sostiene un cuadro con el resumen. Sale un MP4 (y un GIF si se pide).

Es sólo para la PC (matplotlib + ffmpeg); la Jetson no lo usa. La simulación
es determinista: el mismo comando da siempre el mismo video.

    rmap demo 06_habitacion --gif
    python3 -m uav_sim.demo_video --escenario 17_sala_pared_lisa --sensor estereo
"""

import argparse
import math
import os
import shutil
import subprocess
import sys
import time

import numpy as np

from uav_sim.closed_loop import run, summarize
from uav_sim.scenario import list_scenarios, load_scenario
from uav_sim.world import LidarModel
from uav_wall_mapping.export import HOME_COLOR, TRAJECTORY_COLOR, WALL_COLORS
from uav_wall_mapping.walls import FLAT, IRREGULAR, OBSTACLE

# --- Video ---
FRAME_WIDTH, FRAME_HEIGHT = 1280, 720     # par y 16:9: lo pide H.264 y entra en cualquier diapositiva
DPI = 100
DEFAULT_FPS = 20
DEFAULT_FRAME_EVERY = 0.5                 # s simulados por cuadro: con 20 fps el video va a 10x
HOLD_SECONDS = 3.0                        # cuadro final con el resumen
GIF_FPS = 12
GIF_WIDTH = 800
VIEW_MARGIN = 1.0                         # m alrededor del escenario
SLAB_MAX_THICKNESS = 0.5                  # m: una caja así de baja y enorme es techo o piso
SLAB_MIN_AREA = 40.0                      # m²
DRONE_ARROW = 0.6                         # m

# --- Colores (los de export.py, para que el video y el PNG del mapa digan lo mismo) ---
UNKNOWN_RGB = (0.84, 0.86, 0.90)
GROUND_TRUTH_COLOR = (0.35, 0.35, 0.35)
SMOOTH_COLOR = '#e0407a'
PATH_COLOR = '#00a0c8'
FOV_COLOR = '#ffd23c'
DRONE_COLOR = '#d00000'
FOV_ALPHA_CAMERA = 0.3
FOV_ALPHA_LIDAR = 0.12                    # el disco de 360° taparía el mapa
MISSION_TITLES = {'mapeo': 'mapeo autónomo', 'waypoints': 'recorrido por waypoints',
                  'ruta': 'ruta sobre el mapa guardado'}
WALL_LABELS = {FLAT: 'pared plana', IRREGULAR: 'pared irregular', OBSTACLE: 'obstáculo'}

# --- Sensores (los mismos modelos que QA: qa/harness/cases.py) ---
# Estéreo pasiva Waveshare IMX219-83: 73°, 4 m, no ve paredes lisas.
STEREO_LIDAR = dict(channels=20, vertical_min_deg=-25.0, vertical_max_deg=25.0,
                    horizontal_samples=100, horizontal_fov_deg=73.0, max_range=4.0,
                    mount_frd=(0.12, 0.0, 0.0), noise_std=0.05, smooth_dropout=1.0)
STEREO_MAPPER = dict(resolution=0.1, sensor_fov_deg=73.0, no_hit_free_range=0.0, min_range=0.3,
                     max_range=4.0, sector_range=4.0, sectors_from_map=True,
                     blind_min_points=30, max_height_above_drone=0.5)
TFLUNA = [dict(name='tfluna', mount_frd=(0.15, 0.0, -0.02), max_range=8.0, min_range=0.2,
               fov_deg=2.0, noise_std=0.02, no_hit_range=6.0)]
SENSORS = {
    # nombre: (etiqueta del video, kwargs para closed_loop.run)
    'escenario': ('el del escenario', {}),
    'estereo': ('cámara estéreo IMX219 (73°, 4 m)',
                dict(lidar=STEREO_LIDAR, mapper_overrides=STEREO_MAPPER, rangefinders=[])),
    'estereo_tfluna': ('estéreo IMX219 + telémetro TF-Luna',
                       dict(lidar=STEREO_LIDAR, mapper_overrides=STEREO_MAPPER, rangefinders=TFLUNA)),
}


def _rgb(color):
    """Color de export.py (0-255) a matplotlib (0-1)."""
    return tuple(c / 255.0 for c in color)


def run_kwargs_for(sensor):
    """kwargs de `run()` para un sensor de SENSORS (crea el LidarModel)."""
    kwargs = dict(SENSORS[sensor][1])
    if 'lidar' in kwargs:
        kwargs['lidar'] = LidarModel(**kwargs['lidar'])
    return kwargs


def sensor_label(sensor, scenario):
    """Texto del sensor para el video; con el del escenario dice si es lidar o cámara."""
    if sensor != 'escenario':
        return SENSORS[sensor][0]
    lidar = (scenario.simulation or {}).get('lidar') or {}
    fov = float(lidar.get('horizontal_fov_deg', 360.0))
    return 'lidar 3D (360°)' if fov >= 180.0 else f'cámara de profundidad ({fov:.0f}°)'


# ----------------------------------------------------------------------
# Geometría real del escenario (lo que el dron debería encontrar)
# ----------------------------------------------------------------------
def box_footprint(box):
    """Planta de una caja (4 esquinas NE). Se ignora la inclinación: es sólo de referencia."""
    sx, sy = box.size[0] / 2.0, box.size[1] / 2.0
    local = np.array([[sx, sy], [sx, -sy], [-sx, -sy], [-sx, sy]])
    cy, sy_ = math.cos(box.yaw), math.sin(box.yaw)
    rot = np.array([[cy, -sy_], [sy_, cy]])
    return local @ rot.T + box.center[:2]


def _is_slab(box):
    """Techo o piso: si se dibujara taparía todo el mapa."""
    return box.size[2] <= SLAB_MAX_THICKNESS and box.size[0] * box.size[1] >= SLAB_MIN_AREA


def ground_truth(scenario):
    """(polígonos de cajas, círculos (n, e, r)) del escenario, sin techos ni pisos."""
    polygons = [box_footprint(b) for b in scenario.boxes if not _is_slab(b)]
    circles = [(c.center_ne[0], c.center_ne[1], c.radius) for c in scenario.cylinders]
    return polygons, circles


def smooth_polygons(scenario):
    """Planta de las paredes lisas (`lisa: true`): la estéreo no les saca puntos, y
    marcarlas en el video explica por qué el dron no las "ve"."""
    return [box_footprint(b) for b in scenario.boxes if b.smooth and not _is_slab(b)]


def view_bounds(scenario):
    """(n0, e0, n1, e1) fijo para todo el video: el área de la misión y todo lo que hay."""
    polygons, circles = ground_truth(scenario)
    points = [p for poly in polygons for p in poly]
    points += [(n + s * r, e + s * r) for n, e, r in circles for s in (-1, 1)]
    area = scenario.mission.get('area')
    if area:
        points += [(area[0], area[1]), (area[2], area[3])]
    points.append((0.0, 0.0))                              # el despegue
    pts = np.asarray(points, dtype=float)
    n0, e0 = pts.min(axis=0) - VIEW_MARGIN
    n1, e1 = pts.max(axis=0) + VIEW_MARGIN
    return float(n0), float(e0), float(n1), float(e1)


def grid_to_rgb(values):
    """Grilla int8 (-1 desconocido, 0..100) a RGB: desconocido celeste grisáceo, libre blanco."""
    values = np.asarray(values)
    gray = 1.0 - np.clip(values, 0, 100) / 100.0 * 0.9
    rgb = np.repeat(gray[..., None], 3, axis=-1)
    rgb[values < 0] = UNKNOWN_RGB
    return rgb


# ----------------------------------------------------------------------
# Cuadros
# ----------------------------------------------------------------------
class FrameRenderer:
    """Arma la figura una vez y en cada cuadro sólo cambia los datos (dibujar
    todo de nuevo es lo que hace lento a matplotlib)."""

    def __init__(self, scenario, sensor_text, mission='mapeo'):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.lines import Line2D
        from matplotlib.patches import Circle, Patch, Polygon, Wedge

        self._Polygon = Polygon
        self.scenario = scenario
        self.sensor_text = sensor_text
        self.fig = plt.figure(figsize=(FRAME_WIDTH / DPI, FRAME_HEIGHT / DPI), dpi=DPI)
        self.ax = self.fig.add_axes([0.03, 0.08, 0.60, 0.80])
        self.side = self.fig.add_axes([0.66, 0.08, 0.32, 0.80])
        self.side.axis('off')
        self._setup_map_axes(plt)
        self._draw_ground_truth(Polygon, Circle)
        self.grid_img = self.ax.imshow(np.zeros((1, 1, 3)), origin='lower', zorder=1,
                                       interpolation='nearest')
        self.traj_line, = self.ax.plot([], [], color=_rgb(TRAJECTORY_COLOR), lw=1.5, zorder=4)
        self.path_line, = self.ax.plot([], [], color=PATH_COLOR, lw=1.5, ls='--', zorder=5)
        self.goal_marker, = self.ax.plot([], [], marker='*', ms=14, color=PATH_COLOR, ls='', zorder=6)
        self.fov = Wedge((0, 0), 1.0, 0, 1, color=FOV_COLOR, alpha=FOV_ALPHA_CAMERA, zorder=3)
        self.ax.add_patch(self.fov)
        self.drone_dot, = self.ax.plot([], [], marker='o', ms=8, color=DRONE_COLOR, ls='', zorder=8)
        self.drone_head, = self.ax.plot([], [], color=DRONE_COLOR, lw=2.5, zorder=8)
        self.ax.plot([0], [0], marker='+', ms=14, mew=2.5, color=_rgb(HOME_COLOR), zorder=7)
        self.wall_artists = []
        title = MISSION_TITLES.get(mission, mission)
        self.fig.text(0.02, 0.95, f'{scenario.name}: {title} (simulación)', fontsize=15, weight='bold')
        self.fig.text(0.02, 0.93, _wrap(scenario.description, 180), fontsize=10.5, color='0.3', va='top')
        self.info = self.side.text(0.0, 1.0, '', va='top', family='monospace', fontsize=12.5)
        legend = [Line2D([], [], color=_rgb(WALL_COLORS[k]), lw=3, label=WALL_LABELS[k])
                  for k in (FLAT, IRREGULAR, OBSTACLE)]
        if smooth_polygons(scenario):
            legend.append(Patch(facecolor=SMOOTH_COLOR, alpha=0.5, label='pared lisa real (sin textura)'))
        legend += [Patch(facecolor='none', edgecolor=GROUND_TRUTH_COLOR, ls=':', label='geometría real'),
                   Line2D([], [], color=_rgb(TRAJECTORY_COLOR), lw=1.5, label='recorrido'),
                   Line2D([], [], color=PATH_COLOR, lw=1.5, ls='--', label='camino planeado (A*)'),
                   Patch(facecolor=FOV_COLOR, alpha=0.4, label='campo del sensor'),
                   Patch(facecolor=UNKNOWN_RGB, label='sin explorar')]
        self.side.legend(handles=legend, loc='lower left', fontsize=10.5, frameon=False)

    def _setup_map_axes(self, plt):
        """Ejes en metros con el este a la derecha y el norte arriba (como un plano)."""
        n0, e0, n1, e1 = view_bounds(self.scenario)
        self.ax.set_xlim(e0, e1)
        self.ax.set_ylim(n0, n1)
        self.ax.set_aspect('equal')
        self.ax.set_xlabel('este [m]')
        self.ax.set_ylabel('norte [m]')
        self.ax.tick_params(labelsize=9)
        self.ax.set_facecolor(UNKNOWN_RGB)

    def _draw_ground_truth(self, Polygon, Circle):
        polygons, circles = ground_truth(self.scenario)
        style = dict(fill=False, edgecolor=GROUND_TRUTH_COLOR, lw=0.8, ls=':', zorder=2)
        for poly in polygons:
            self.ax.add_patch(Polygon(poly[:, ::-1], closed=True, **style))   # NE -> (x=e, y=n)
        for n, e, r in circles:
            self.ax.add_patch(Circle((e, n), r, **style))
        for poly in smooth_polygons(self.scenario):
            self.ax.add_patch(Polygon(poly[:, ::-1], closed=True, facecolor=SMOOTH_COLOR, alpha=0.35,
                                      edgecolor=SMOOTH_COLOR, lw=1.2, zorder=2))

    def render(self, frame, summary=None):
        """Un cuadro como arreglo RGB (alto, ancho, 3). `summary`: texto del cuadro final."""
        self._update_grid(frame.mapper, frame.t)
        self._update_walls(frame.mapper.walls)
        self._update_drone(frame)
        self._update_path(frame.core)
        self.info.set_text(summary if summary is not None else self._info_text(frame))
        self.fig.canvas.draw()
        rgba = np.asarray(self.fig.canvas.buffer_rgba())
        return np.ascontiguousarray(rgba[..., :3])

    def _update_grid(self, mapper, t):
        snap = mapper.snapshot(t)
        rows, cols = snap.values.shape
        self.grid_img.set_data(grid_to_rgb(snap.values))
        self.grid_img.set_extent((snap.origin_e, snap.origin_e + cols * snap.resolution,
                                  snap.origin_n, snap.origin_n + rows * snap.resolution))

    def _update_walls(self, walls):
        for artist in self.wall_artists:
            artist.remove()
        self.wall_artists = []
        for wall in walls or []:
            verts = np.asarray(wall.vertices)[:, ::-1]
            color = _rgb(WALL_COLORS[wall.kind])
            if wall.kind == OBSTACLE and len(verts) >= 3:
                artist = self._Polygon(verts, closed=True, facecolor=color, alpha=0.6,
                                       edgecolor=color, lw=2, zorder=6)
                self.ax.add_patch(artist)
            else:
                artist, = self.ax.plot(verts[:, 0], verts[:, 1], color=color, lw=3.5,
                                       solid_capstyle='round', zorder=6)
            self.wall_artists.append(artist)

    def _update_drone(self, frame):
        n, e = frame.vehicle.position[0], frame.vehicle.position[1]
        yaw = frame.vehicle.yaw                       # NED: 0 = norte, + hacia el este
        traj = np.asarray(frame.mapper.trajectory or [(n, e, 0.0)])
        self.traj_line.set_data(traj[:, 1], traj[:, 0])
        self.drone_dot.set_data([e], [n])
        self.drone_head.set_data([e, e + DRONE_ARROW * math.sin(yaw)],
                                 [n, n + DRONE_ARROW * math.cos(yaw)])
        cfg = frame.mapper.cfg
        heading = 90.0 - math.degrees(yaw)            # matplotlib: grados desde +x, antihorario
        half = min(cfg.sensor_fov_deg, 360.0) / 2.0
        self.fov.set_center((e, n))
        self.fov.set_radius(min(cfg.max_range, cfg.sector_range))
        self.fov.set_theta1(heading - half)
        self.fov.set_theta2(heading + half)
        self.fov.set_alpha(FOV_ALPHA_LIDAR if half >= 180.0 else FOV_ALPHA_CAMERA)

    def _update_path(self, core):
        points = [(p[0], p[1]) for p in (core._path or [])]       # (n, e[, d])
        self.path_line.set_data([p[1] for p in points], [p[0] for p in points])
        goal = core._goal
        self.goal_marker.set_data(([goal[1]], [goal[0]]) if goal else ([], []))

    def _info_text(self, frame):
        core, mapper = frame.core, frame.mapper
        area = core._map_area
        coverage = mapper.known_fraction(area) if area else float('nan')
        walls = mapper.walls or []
        clear = frame.min_clearance
        lines = [
            f'tiempo     {frame.t:6.1f} s',
            f'estado     {core.state.name}',
            '',
            _wrap(core.message, 34),
            '',
            f'cobertura  {_pct(coverage)}',
            f'paredes    {sum(w.kind == FLAT for w in walls)} planas',
            f'           {sum(w.kind == IRREGULAR for w in walls)} irregulares',
            f'obstáculos {sum(w.kind == OBSTACLE for w in walls)}',
            f'recorrido  {core._distance_traveled:5.1f} m',
            f'despeje    {clear:4.2f} m (mín.)' if math.isfinite(clear) else 'despeje    -',
            '',
            f'sensor: {self.sensor_text}',
        ]
        return '\n'.join(lines)

    def close(self):
        import matplotlib.pyplot as plt
        plt.close(self.fig)


def _pct(value):
    return f'{100 * value:5.0f} %' if math.isfinite(value) else '    -'


def _wrap(text, width):
    """Corta el mensaje de la misión en renglones (sin textwrap: respeta palabras igual)."""
    words, lines, line = (text or '').split(), [], ''
    for word in words:
        if line and len(line) + 1 + len(word) > width:
            lines.append(line)
            line = word
        else:
            line = f'{line} {word}'.strip()
    lines.append(line)
    return '\n'.join(lines[:3])


def summary_text(result, sensor_text):
    """Texto del cuadro final: lo que importa para juzgar la corrida."""
    lines = [
        'RESULTADO',
        '',
        f'estado     {result.final_state}',
        f'tiempo     {result.sim_time:6.1f} s simulados',
        f'cobertura  {_pct(result.coverage)}',
        f'paredes    {result.walls_flat} planas',
        f'           {result.walls_irregular} irregulares',
        f'obstáculos {result.obstacles}',
        f'recorrido  {result.distance_traveled:5.1f} m',
        f'despeje    {result.min_clearance:4.2f} m (mín.)',
        f'choque     {"SÍ" if result.collided else "no"}',
        '',
        f'sensor: {sensor_text}',
    ]
    return '\n'.join(lines)


class Recorder:
    """Observador para `run(on_frame=...)`: dibuja un cuadro cada `every` s simulados."""

    def __init__(self, renderer, sink, every=DEFAULT_FRAME_EVERY):
        self.renderer = renderer
        self.sink = sink
        self.every = float(every)
        self.next_t = 0.0
        self.frames = 0
        self.last = None

    def __call__(self, frame):
        self.last = frame
        if frame.t + 1e-9 < self.next_t:
            return
        self.next_t += self.every
        self.sink.write(self.renderer.render(frame))
        self.frames += 1

    def finish(self, result, sensor_text, hold_frames):
        """Cuadro final sostenido, con las paredes ya extraídas al terminar."""
        if self.last is None:
            return
        image = self.renderer.render(self.last, summary=summary_text(result, sensor_text))
        for _ in range(hold_frames):
            self.sink.write(image)


# ----------------------------------------------------------------------
# Salida
# ----------------------------------------------------------------------
class FfmpegSink:
    """Cuadros RGB por un pipe a ffmpeg -> MP4 H.264 (lo abre cualquier reproductor)."""

    def __init__(self, path, fps, width=FRAME_WIDTH, height=FRAME_HEIGHT):
        self.path = path
        self.proc = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
             '-s', f'{width}x{height}', '-r', str(fps), '-i', '-',
             '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', '-movflags', '+faststart', path],
            stdin=subprocess.PIPE)

    def write(self, rgb):
        self.proc.stdin.write(rgb.tobytes())

    def close(self):
        self.proc.stdin.close()
        if self.proc.wait() != 0:
            raise RuntimeError(f'ffmpeg terminó con error ({self.proc.returncode}) escribiendo {self.path}')


def make_gif(mp4_path, gif_path):
    """GIF chico con paleta propia (sin paleta los grises del mapa salen con bandas)."""
    filters = (f'fps={GIF_FPS},scale={GIF_WIDTH}:-1:flags=lanczos,'
               'split[a][b];[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=bayer')
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', mp4_path, '-vf', filters, gif_path],
                   check=True)
    return gif_path


def missing_tools():
    """Qué falta para grabar, con el comando para instalarlo."""
    problems = []
    if shutil.which('ffmpeg') is None:
        problems.append('falta ffmpeg: sudo apt install ffmpeg')
    try:
        import matplotlib  # noqa: F401
    except ImportError:
        problems.append('falta matplotlib: sudo apt install python3-matplotlib')
    return problems


def default_output(scenario_name, sensor):
    folder = os.path.join(os.environ.get('MAPAS_DIR') or os.path.expanduser('~/ros_map_mapas'), 'demos')
    suffix = '' if sensor == 'escenario' else f'_{sensor}'
    return os.path.join(folder, f'{scenario_name}{suffix}_{time.strftime("%Y%m%d_%H%M%S")}.mp4')


def record(scenario_name, sensor='escenario', mission=None, out_path=None, fps=DEFAULT_FPS,
           every=DEFAULT_FRAME_EVERY, max_time=600.0, gif=False):
    """Corre la simulación grabándola. Devuelve (SimResult, [archivos])."""
    scenario = load_scenario(scenario_name)
    mission = mission or scenario.mission.get('tipo', 'mapeo')
    out_path = out_path or default_output(scenario.name, sensor)
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    text = sensor_label(sensor, scenario)
    renderer = FrameRenderer(scenario, text, mission)
    sink = FfmpegSink(out_path, fps)
    recorder = Recorder(renderer, sink, every)
    try:
        result = run(scenario, mission, max_time=max_time, on_frame=recorder, **run_kwargs_for(sensor))
        recorder.finish(result, text, int(round(HOLD_SECONDS * fps)))
    finally:
        sink.close()
        renderer.close()
    files = [out_path]
    if gif:
        files.append(make_gif(out_path, os.path.splitext(out_path)[0] + '.gif'))
    return result, files


def main(argv=None):
    parser = argparse.ArgumentParser(description='Graba en video la simulación offline de un mapeo.')
    parser.add_argument('escenario_pos', nargs='?', default=None, metavar='ESCENARIO')
    parser.add_argument('--escenario', default='06_habitacion',
                        help=f'nombre o ruta .yaml. Disponibles: {", ".join(list_scenarios())}')
    parser.add_argument('--sensor', choices=sorted(SENSORS), default='escenario',
                        help='escenario (su lidar), estereo o estereo_tfluna')
    parser.add_argument('--mision', choices=('mapeo', 'waypoints'), default=None)
    parser.add_argument('--fps', type=int, default=DEFAULT_FPS)
    parser.add_argument('--cada', type=float, default=DEFAULT_FRAME_EVERY,
                        help='segundos simulados entre cuadros (0.5 con 20 fps = 10x)')
    parser.add_argument('--tiempo', type=float, default=600.0, help='tiempo simulado máximo (s)')
    parser.add_argument('--gif', action='store_true', help='además, un GIF chico')
    parser.add_argument('--salida', default=None, help='archivo .mp4 (por defecto ~/ros_map_mapas/demos/)')
    args = parser.parse_args(argv)
    problems = missing_tools()
    if problems:
        print('❌ No se puede grabar:\n  ' + '\n  '.join(problems))
        return 2
    if args.cada <= 0 or args.fps <= 0:
        print('❌ --cada y --fps tienen que ser > 0')
        return 2
    name = args.escenario_pos or args.escenario
    print(f'🎬 Grabando {name} (sensor: {args.sensor}); tarda más o menos lo que la simulación...')
    started = time.monotonic()
    result, files = record(name, args.sensor, args.mision, args.salida, args.fps, args.cada,
                           args.tiempo, args.gif)
    print(summarize(result))
    print(f'\n✅ Video listo en {time.monotonic() - started:.0f} s:')
    for path in files:
        print(f'   {path}')
    if result.collided or result.final_state != 'DONE':
        print('⚠️  La misión no terminó bien: el video lo muestra tal cual.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
