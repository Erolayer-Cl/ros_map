#!/usr/bin/env python3
"""Simulación offline de lazo cerrado: misión + mapper + dron + lidar, sin ROS.

Corre exactamente las mismas clases que los nodos (`MissionCore`, `WallMapper`,
`SensorMount`, `GridPlanner`) contra un escenario YAML. Sirve para:

- probar un escenario en segundos en cualquier PC (ni ROS ni Unreal),
- las pruebas automáticas (`test/test_closed_loop.py`),
- generar el mapa esperado de cada caso de prueba y compararlo con el de Unreal.

    python3 -m uav_sim.closed_loop --escenario 06_habitacion --mision mapeo --salida /tmp/mapas
    python3 -m uav_sim.closed_loop --escenario 16_casa_obstaculos --mision ruta --ruta "3,2;6,-3"
    ros2 run uav_sim sim_offline --escenario 02_pared_irregular --mision waypoints
"""

import argparse
import math
import os
import sys
import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from uav_mission.mission_core import DEFAULTS, MissionCore, State, check_route
from uav_sim.scenario import list_scenarios, load_scenario, mission_overrides
from uav_sim.world import LidarModel, RangefinderModel, SimVehicle, World
from uav_wall_mapping.cloud import classify_range
from uav_wall_mapping.export import save_map_bundle
from uav_wall_mapping.geometry import SensorMount
from uav_wall_mapping.mapper_core import MapperConfig, WallMapper
from uav_wall_mapping.pose_buffer import PoseBuffer
from uav_wall_mapping.prior_map import PriorMapError, list_maps, load_prior
from uav_wall_mapping.walls import FLAT, IRREGULAR, OBSTACLE

END_STATES = {State.DONE, State.FAILED, State.PREEMPTED, State.ABORTED}


@dataclass
class SimResult:
    scenario: str
    mission: str
    final_state: str
    sim_time: float
    wall_time: float
    min_clearance: float
    collided: bool
    distance_traveled: float
    walls_flat: int
    walls_irregular: int
    obstacles: int
    coverage: float
    states: list = field(default_factory=list)
    files: list = field(default_factory=list)
    mapper: object = None
    core: object = None
    trajectory: list = field(default_factory=list)
    log: list = field(default_factory=list)


@dataclass
class SimFrame:
    """Lo que ve un observador externo en un paso (para `on_frame` de `run`)."""

    t: float
    core: object
    mapper: object
    vehicle: object
    world: object
    min_clearance: float


def _call_frame_hook(hook, frame, log):
    """Llama al observador; si falla, lo apaga (devuelve None) en vez de cortar la corrida."""
    try:
        hook(frame)
        return hook
    except Exception as exc:  # noqa: BLE001 - el observador es código ajeno a la simulación
        log('warn', f'on_frame falló y se apaga: {exc!r}')
        return None


def mission_params(scenario, mission, overrides=None):
    """Parámetros de la misión: defaults + lo que diga el escenario + overrides."""
    params = dict(DEFAULTS)
    params.update(mission_overrides(scenario, mission))
    params.update(overrides or {})
    return params


def _self_hits_sensor(lidar, points_frd):
    """Puntos del propio dron (cuerpo FRD) expresados como los devolvería el
    lidar (marco del sensor, ejes FLU)."""
    body = np.asarray(points_frd, dtype=float).reshape(-1, 3) - np.asarray(lidar.mount_frd)
    sensor_frd = body @ lidar.mount_rotation()          # = R_montaje^T · p
    return sensor_frd * np.array([1.0, -1.0, -1.0])


def run(scenario, mission='mapeo', max_time=400.0, dt=0.05, lidar=None, overrides=None,
        out_dir=None, collision_radius=None, seed=0, verbose=False, panel=None, realtime=0.0,
        auto_start=True, rangefinders=None, prior=None, prior_offset=(0.0, 0.0, 0.0),
        route=None, maps_dir=None, mapper_overrides=None, on_frame=None):
    """Simula la misión. `collision_radius`: distancia (centro del dron a la
    superficie) que cuenta como choque; por defecto `avoid.robot_radius`.

    El bloque `simulacion:` del escenario agrega condiciones de entorno real
    (latencia, cabeceo, ruido, polvo, auto-impactos, viento, obstáculos
    dinámicos; ver scenario.py).

    `panel`: un `uav_dashboard.dashboard_core.DashboardState` que se va
    llenando (mapa, paredes, estado, pose, camino) y cuyas órdenes
    (`panel.pending_commands`, una cola) se ejecutan acá como lo haría
    mission_node. `realtime` > 0 duerme para ir a esa velocidad (1 = tiempo
    real), para mirar el vuelo en el panel. `auto_start=False` espera la orden
    del panel en vez de arrancar la misión sola.

    `rangefinders`: telémetros de un rayo (`RangefinderModel` o dicts, p. ej.
    un TF-Luna al frente); por defecto `simulacion.telemetros` del escenario.
    Entran al mapper como en mapper_node (`range.topics`).

    Misión `ruta`: `prior` es el mapa guardado (`prior_map.PriorMap`) que se
    carga con el dron en tierra, `prior_offset` (n, e, rumbo en rad) simula
    haber despegado corrido de la marca, y `route` son los puntos [(n, e)] en
    el marco del mapa. `maps_dir`: carpeta de mapas para "Cargar mapa" del panel.

    `on_frame`: función que recibe un `SimFrame` en cada paso (la usa
    `demo_video` para grabar el mapeo; ella decide cada cuánto dibujar). Si
    falla, se avisa en el log y se deja de llamar: un video roto no puede
    cambiar el resultado de la simulación."""
    if isinstance(scenario, str):
        scenario = load_scenario(scenario)
    params = mission_params(scenario, mission, overrides)
    if collision_radius is None:
        collision_radius = float(params['avoid.robot_radius'])
    sim = dict(getattr(scenario, 'simulation', None) or {})
    world = World(scenario)
    if lidar is None:
        kwargs = dict(sim.get('lidar', {}) or {})
        if 'ruido' in sim:
            kwargs['noise_std'] = float(sim['ruido'])
        if 'latencia_nube' in sim:
            kwargs['cloud_latency'] = float(sim['latencia_nube'])
        for key in ('mount_frd', 'mount_rpy_deg'):
            if key in kwargs:
                kwargs[key] = tuple(float(v) for v in kwargs[key])
        lidar = LidarModel(**kwargs)
    rng = np.random.default_rng(seed)
    mount = SensorMount(position_frd=lidar.mount_frd, rpy_deg=lidar.mount_rpy_deg, axes='flu')
    mapper_kwargs = dict(sensor_fov_deg=float(lidar.horizontal_fov_deg))
    mapper_kwargs.update(sim.get('mapper', {}) or {})
    mapper_kwargs.update(mapper_overrides or {})
    mapper = WallMapper(MapperConfig(**mapper_kwargs))
    if rangefinders is None:
        rangefinders = sim.get('telemetros') or []
    rangefinders = [r if isinstance(r, RangefinderModel) else RangefinderModel.from_spec(r)
                    for r in rangefinders]
    range_mounts = [SensorMount(position_frd=r.mount_frd, rpy_deg=(0.0, 0.0, r.bearing_deg),
                                axes='frd') for r in rangefinders]
    dust = sim.get('polvo') or None
    self_hits = (_self_hits_sensor(lidar, sim['auto_impactos'])
                 if sim.get('auto_impactos') else None)
    # Como mapper_node: historial de poses y cada nube transformada con la pose
    # de su captura. `cloud_latency` demora la entrega de la nube; un modelo de
    # lidar que ya devuelve la nube demorada desde `scan()` declara ese retardo
    # en el atributo `latency` (así lo hace el arnés de QA).
    poses = PoseBuffer(horizon=3.0)
    in_flight = deque()
    logs = []

    def log(level, msg):
        logs.append((level, msg))
        if verbose:
            print(f'[{level}] {msg}')

    core = MissionCore(param=lambda name: params[name], log=log)
    planner = core.make_planner()
    wind = sim.get('viento') or {}
    vehicle = SimVehicle(position=(0.0, 0.0, 0.0), yaw=float(scenario.mission.get('yaw_inicial', 0.0)),
                         tilt_from_accel=bool(sim.get('cabeceo', False)),
                         wind=wind.get('velocidad'), gusts=float(wind.get('rafagas', 0.0)),
                         gust_period=float(wind.get('periodo', 6.0)))

    if prior is not None:
        log('info', mapper.load_prior(prior, vehicle.position, prior_offset))
    t = 0.0
    next_scan = next_map = next_walls = next_prior = 0.0
    started = False
    min_clear = math.inf
    collided = False
    states = []
    files = []
    wall_start = time.monotonic()
    commands = getattr(panel, 'pending_commands', None)
    if panel is not None:
        panel.set_info(source='simulación offline', scenario=scenario.name, sensor='lidar simulado',
                       area=list(scenario.mission.get('area', [])) or None)

    while t < max_time:
        # --- "PX4" ---
        setpoint = core.setpoint if core.stream_offboard else None
        vehicle.step(dt, setpoint, core.velocity_setpoint)
        core.update_vehicle(vehicle.position, vehicle.velocity, vehicle.yaw, stamp=t)
        core.update_status(vehicle.armed, vehicle.offboard)
        mapper.update_trajectory(vehicle.position)
        poses.add_position(t, vehicle.position)
        poses.add_attitude(t, vehicle.q)

        # --- sensores + mapper ---
        if hasattr(world, 'set_time'):
            world.set_time(t, vehicle.position if vehicle.armed else None)
        if t >= next_scan:
            next_scan += 0.1
            pts_sensor = lidar.scan(world, vehicle.position, vehicle.q, rng)
            extra = []
            if dust:
                n = int(dust.get('puntos', 3))
                lo, hi = dust.get('distancia', [0.6, 5.0])
                v = rng.normal(size=(n, 3))
                v /= np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-9)
                extra.append(v * rng.uniform(lo, hi, size=(n, 1)))
            if self_hits is not None and vehicle.armed:
                extra.append(self_hits + rng.normal(0.0, 0.01, self_hits.shape))
            if extra:
                pts_sensor = np.vstack([pts_sensor] + extra)
            captured = t - float(getattr(lidar, 'latency', 0.0) or 0.0)
            in_flight.append((captured + float(getattr(lidar, 'cloud_latency', 0.0)),
                              captured, pts_sensor))
        delivered = False
        for finder, finder_mount in zip(rangefinders, range_mounts):
            # Cada paso (20 Hz): mientras gira, el haz barre el contorno.
            distance = finder.read(world, vehicle.position, vehicle.q, rng)
            reading = classify_range(distance, finder.min_range, finder.max_range)
            if reading == 'unknown':
                continue
            pts = np.array([[distance, 0.0, 0.0]]) if reading == 'hit' else np.zeros((0, 3))
            mapper.integrate_sensor(pts, finder_mount, vehicle.position, vehicle.q, t,
                                    source=finder.name, min_points=1, min_cloud_points=0,
                                    filter_outliers=False, fov_deg=finder.fov_deg,
                                    no_hit_range=finder.no_hit_range)
            delivered = True
        while in_flight and in_flight[0][0] <= t + 1e-9:
            _, stamp, pts_sensor = in_flight.popleft()
            pose = poses.lookup(stamp)
            if pose is None:
                pose, stamp = (vehicle.position, vehicle.q), t
            mapper.integrate_sensor(pts_sensor, mount, pose[0], pose[1], stamp)
            delivered = True
        if delivered:
            # Como mapper_node: sectores contra la pose ACTUAL, con el stamp de
            # la captura, y sólo si hay una fuente en vivo fresca.
            info = mapper.sector_info(t, vehicle.position)
            if info.fresh:
                core.update_sectors(info.ranges, info.stamp, range_max=mapper.cfg.sector_range,
                                    live=info.live, seen_age=info.seen_age)
        if t >= next_map:
            next_map += 0.5
            core.update_map(mapper.snapshot(t))
        if t >= next_prior:
            # Como mapper_node: /map/prior a 1 Hz, con el corrimiento estimado.
            next_prior += 1.0
            core.update_prior(mapper.prior_status(with_offset=True))
        if t >= next_walls:
            next_walls += 2.0
            walls = mapper.extract_walls()
            core.update_walls_summary(sum(w.kind == FLAT for w in walls),
                                      sum(w.kind == IRREGULAR for w in walls),
                                      sum(w.kind == OBSTACLE for w in walls))

        # --- misión ---
        while commands is not None and not commands.empty():
            name, args, reply = commands.get_nowait()
            reply(*_panel_command(core, mapper, name, args, t, out_dir, scenario, mission,
                                  planner, vehicle, maps_dir or out_dir))
            started = started or core.state not in END_STATES | {State.IDLE}
        if not started and auto_start and t >= 0.5:
            core.update_prior(mapper.prior_status())
            starters = {'mapeo': lambda: core.start_mapping(t),
                        'waypoints': lambda: core.start_waypoints(t),
                        'ruta': lambda: core.request_route(route, t, planner)}
            ok, msg = starters[mission]()
            log('info', f'inicio: {msg}')
            if not ok:
                break
            started = True
        request = core.planning_request(t)
        if request is not None:
            result = planner.plan(request['snapshot'], request['start'], request['goal'])
            core.planning_result(request['id'], result, t)
        core.step(t)
        for command in core.pop_commands():
            if command == 'mode_offboard':
                vehicle.offboard = True
            elif command == 'arm':
                vehicle.armed = True
            elif command == 'land':
                vehicle.landing = True
                vehicle.offboard = False
            elif command == 'map_reset':
                mapper.reset()
            elif command == 'map_save' and out_dir:
                mapper.extract_walls()
                files = save_map_bundle(out_dir, f'{scenario.name}_{mission}', mapper,
                                        {'escenario': scenario.name, 'mision': mission})

        if not states or states[-1][1] != core.state.name:
            states.append((round(t, 2), core.state.name, core.message))
        if vehicle.armed and -vehicle.position[2] > 0.3:
            clear = world.clearance(vehicle.position)
            min_clear = min(min_clear, clear)
            if clear < collision_radius:
                collided = True
        if panel is not None:
            _feed_panel(panel, core, mapper, vehicle, t, dt)
        if on_frame is not None:
            on_frame = _call_frame_hook(on_frame, SimFrame(t, core, mapper, vehicle, world, min_clear), log)
        if started and core.state in END_STATES and (panel is None or auto_start):
            break
        if realtime > 0:
            ahead = t / realtime - (time.monotonic() - wall_start)
            if ahead > 0:
                time.sleep(ahead)
        t += dt

    walls = mapper.extract_walls()
    if panel is not None:
        panel.update_status(core.status())
        _feed_panel(panel, core, mapper, vehicle, t, dt)
    if out_dir and not files:
        files = save_map_bundle(out_dir, f'{scenario.name}_{mission}', mapper,
                                {'escenario': scenario.name, 'mision': mission})
    area = core._map_area
    return SimResult(
        scenario=scenario.name, mission=mission, final_state=core.state.name,
        sim_time=round(t, 2), wall_time=round(time.monotonic() - wall_start, 2),
        min_clearance=min_clear, collided=collided,
        distance_traveled=core._distance_traveled,
        walls_flat=sum(w.kind == FLAT for w in walls),
        walls_irregular=sum(w.kind == IRREGULAR for w in walls),
        obstacles=sum(w.kind == OBSTACLE for w in walls),
        coverage=mapper.known_fraction(area) if area else float('nan'),
        states=states, files=files, mapper=mapper, core=core,
        trajectory=list(mapper.trajectory), log=logs)


def map_then_route(map_scenario, route, fly_scenario=None, out_dir=None, prior_offset=(0.0, 0.0, 0.0),
                   map_time=600.0, route_time=400.0, verbose=False, overrides=None,
                   flight_kwargs=None):
    """Mapea `map_scenario`, guarda el mapa, lo vuelve a cargar y vuela `route`
    en `fly_scenario` (por defecto el mismo; otro = la sala cambió: un mueble
    movido). `flight_kwargs` va a `run()` del vuelo (p. ej. otro sensor:
    `lidar`, `mapper_overrides`, `rangefinders`). Devuelve (resultado del
    mapeo, resultado de la ruta)."""
    import tempfile
    tmp = None
    if out_dir is None:
        tmp = tempfile.TemporaryDirectory()
        out_dir = tmp.name
    try:
        mapping = run(map_scenario, 'mapeo', max_time=map_time, out_dir=out_dir, verbose=verbose)
        name = f'{mapping.scenario}_mapeo'
        prior = load_prior(out_dir, name)
        flight = run(fly_scenario or map_scenario, 'ruta', max_time=route_time, prior=prior,
                     prior_offset=prior_offset, route=route, verbose=verbose,
                     overrides=overrides, **(flight_kwargs or {}))
        return mapping, flight
    finally:
        if tmp is not None:
            tmp.cleanup()


def parse_route(text):
    """'n,e;n,e,alt' -> [(n, e), (n, e, alt)] (para la línea de comandos)."""
    out = []
    for chunk in (text or '').split(';'):
        if chunk.strip():
            out.append(tuple(float(v) for v in chunk.split(',')))
    return out


def _panel_command(core, mapper, name, args, t, out_dir, scenario, mission, planner,
                   vehicle, maps_dir):
    """Una orden del panel, como la ejecutarían mission_node / mapper_node."""
    actions = {'map': core.start_mapping, 'start': core.start_waypoints, 'pause': core.pause,
               'resume': core.resume, 'cancel': core.cancel, 'abort': core.abort}
    if name in actions:
        return actions[name](t)
    if name in ('route', 'route_check'):
        core.update_prior(mapper.prior_status())
        points = (args or {}).get('points')
        if name == 'route':
            return core.request_route(points, t, planner)
        ok, why, job = core.prepare_route(points, t)
        if not ok:
            return False, why
        core.route_check = check_route(planner, job)
        return core.route_check.ok, core.route_check.message
    if name == 'map_load':
        try:
            prior = load_prior(maps_dir, (args or {}).get('name'))
            return True, mapper.load_prior(prior, vehicle.position)
        except PriorMapError as exc:
            return False, str(exc)
    if name == 'map_reset':
        mapper.reset()
        return True, 'mapa borrado'
    if name == 'map_save':
        if not out_dir:
            return False, 'sin carpeta de salida (--salida)'
        mapper.extract_walls()
        files = save_map_bundle(out_dir, f'{scenario.name}_{mission}', mapper,
                                {'escenario': scenario.name, 'mision': mission})
        return True, f'{len(files)} archivos en {out_dir}'
    return False, f'orden desconocida {name!r}'


def _feed_panel(panel, core, mapper, vehicle, t, dt):
    """Lo que en ROS llega por tópicos: pose cada paso, el resto más espaciado."""
    from uav_dashboard.dashboard_core import walls_from_mapper
    n, e, d = vehicle.position
    panel.update_pose(n, e, d, vehicle.yaw, armed=vehicle.armed)
    step = int(round(t / dt))
    if step % 4 == 0:                       # 5 Hz, como /mission/status
        panel.update_status(core.status())
        panel.update_path([(p[0], p[1]) for p in (core._path or [])])
        panel.update_prior(mapper.prior_status())
        if core.route_check is not None:
            panel.update_route_plan(core.route_check.path())
        info = mapper.sector_info(t, vehicle.position)
        bins = len(info.ranges)
        if bins:
            panel.update_sectors(info.ranges, 0.0, 2.0 * math.pi / bins, mapper.cfg.sector_range)
    if step % 10 == 0:                      # 2 Hz, como /map
        snap = mapper.snapshot(t)
        panel.update_map(snap.values, snap.resolution, snap.origin_n, snap.origin_e)
    if getattr(panel, '_walls_source', None) is not mapper.walls:   # se re-extrajeron
        panel._walls_source = mapper.walls
        panel.update_walls(walls_from_mapper(mapper.walls))


def summarize(result):
    lines = [
        f'Escenario: {result.scenario}  misión: {result.mission}',
        f'  estado final: {result.final_state} a los {result.sim_time:.1f} s simulados '
        f'({result.wall_time:.1f} s reales)',
        f'  recorrido: {result.distance_traveled:.1f} m, distancia mínima a obstáculos: '
        f'{result.min_clearance:.2f} m{"  ¡CHOQUE!" if result.collided else ""}',
        f'  paredes: {result.walls_flat} planas, {result.walls_irregular} irregulares, '
        f'{result.obstacles} obstáculos aislados',
    ]
    if math.isfinite(result.coverage):
        lines.append(f'  cobertura del área: {100 * result.coverage:.0f}%')
    lines.append('  estados:')
    for t, name, msg in result.states:
        lines.append(f'    {t:7.1f} s  {name:10s} {msg}')
    for wall in result.mapper.walls:
        extra = ''
        if math.isfinite(wall.height_max):
            extra += f' alto {wall.height_min:.1f}-{wall.height_max:.1f} m'
        if math.isfinite(wall.tilt_deg):
            extra += f' incl {wall.tilt_deg:.0f}°'
        a, b = wall.vertices[0], wall.vertices[-1]
        lines.append(f'  P{wall.id:<3d} {wall.kind_name:10s} {wall.length:5.1f} m  '
                     f'({a[0]:.1f},{a[1]:.1f})->({b[0]:.1f},{b[1]:.1f}) rms {wall.rms:.2f}{extra}')
    if result.files:
        lines.append('  archivos:')
        lines.extend(f'    {f}' for f in result.files)
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Simulación offline (sin ROS ni Unreal) de un escenario.')
    parser.add_argument('--escenario', default='01_pared_plana',
                        help=f'nombre o ruta .yaml. Disponibles: {", ".join(list_scenarios())}')
    parser.add_argument('--mision', choices=('mapeo', 'waypoints', 'ruta'), default=None,
                        help='por defecto, la que indique el escenario')
    parser.add_argument('--ruta', default='',
                        help='con --mision ruta: puntos "n,e;n,e;..." en el marco del mapa')
    parser.add_argument('--mapa-previo', default='', metavar='CARPETA/NOMBRE',
                        help='con --mision ruta: mapa guardado a cargar (sin esto se mapea antes)')
    parser.add_argument('--despegue-corrido', default='0,0,0', metavar='N,E,GRADOS',
                        help='con --mision ruta: simula despegar corrido de la marca')
    parser.add_argument('--salida', default=None,
                        help='carpeta donde guardar el mapa (sin esto no se guarda nada)')
    parser.add_argument('--tiempo', type=float, default=600.0, help='tiempo simulado máximo (s)')
    parser.add_argument('--todos', action='store_true', help='correr todos los escenarios')
    parser.add_argument('-v', '--verbose', action='store_true')
    parser.add_argument('--panel', type=int, default=None, metavar='PUERTO',
                        help='servir el panel de control HTTP (p. ej. 8080) y volar en tiempo real')
    parser.add_argument('--velocidad', type=float, default=1.0,
                        help='con --panel: veces el tiempo real (2 = el doble de rápido)')
    parser.add_argument('--esperar-orden', action='store_true',
                        help='con --panel: no arrancar la misión hasta que se pida desde el panel')
    args = parser.parse_args(argv)
    if args.panel is not None:
        return _main_panel(args)

    if args.mision == 'ruta':
        return _main_route(args)
    names = list_scenarios() if args.todos else [args.escenario]
    failed = False
    for name in names:
        scenario = load_scenario(name)
        mission = args.mision or scenario.mission.get('tipo', 'mapeo')
        result = run(scenario, mission, max_time=args.tiempo, out_dir=args.salida,
                     verbose=args.verbose)
        print(summarize(result))
        print()
        failed |= result.collided or result.final_state != 'DONE'
    return 1 if failed else 0


def _main_route(args):
    """Vuela una ruta sobre un mapa guardado (o mapea primero el escenario)."""
    route = parse_route(args.ruta)
    dn, de, yaw_deg = (float(v) for v in args.despegue_corrido.split(','))
    offset = (dn, de, math.radians(yaw_deg))
    if args.mapa_previo:
        directory, name = os.path.split(args.mapa_previo)
        result = run(args.escenario, 'ruta', max_time=args.tiempo, verbose=args.verbose,
                     prior=load_prior(directory or '.', name), prior_offset=offset, route=route)
    else:
        mapping, result = map_then_route(args.escenario, route, out_dir=args.salida,
                                         prior_offset=offset, verbose=args.verbose)
        print(summarize(mapping))
        print()
    print(summarize(result))
    return 1 if result.collided or result.final_state != 'DONE' else 0


def _main_panel(args):
    """Simulación offline + panel HTTP: para ver el panel sin ROS ni Gazebo."""
    import queue
    import threading

    from uav_dashboard.dashboard_core import DashboardServer, DashboardState

    scenario = load_scenario(args.escenario)
    mission = args.mision or scenario.mission.get('tipo', 'mapeo')
    state = DashboardState()
    state.pending_commands = queue.Queue()

    def handler(name, args=None):
        done = threading.Event()
        box = {}

        def reply(ok, message):
            box['r'] = (ok, message)
            done.set()
        state.pending_commands.put((name, args, reply))
        if not done.wait(5.0):
            return False, 'la simulación no respondió'
        return box['r']

    # Simulación en la PC: sólo localhost, HTTP y sin token (nada que proteger).
    maps_dir = args.salida or os.path.expanduser('~/ros_map_mapas')
    server = DashboardServer(state, handler, host='127.0.0.1', port=args.panel,
                             maps_lister=lambda: list_maps(maps_dir)).start()
    print(f'Panel en {server.url}  (Ctrl-C para salir)')
    try:
        while True:
            max_time = 1e9 if args.esperar_orden else args.tiempo
            result = run(scenario, mission, max_time=max_time, out_dir=args.salida,
                         verbose=args.verbose, panel=state, realtime=max(args.velocidad, 0.01),
                         auto_start=not args.esperar_orden and mission != 'ruta',
                         maps_dir=maps_dir)
            print(summarize(result))
            if not args.esperar_orden:
                print('Misión terminada; el panel sigue abierto (Ctrl-C para salir).')
                while True:
                    time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
