#!/usr/bin/env python3
"""Máquina de estados de la misión, sin ROS.

`mission_node.py` es un adaptador fino: le pasa a esta clase la posición de
PX4, los sectores de obstáculos y el mapa, llama a `step()` a 20 Hz y publica
lo que sale (setpoint, comandos, estado). Separarlo así permite correr la
misión entera en un intérprete pelado contra un mundo simulado
(`uav_sim/closed_loop.py`) y probar el esquive y el mapeo sin Unreal ni ROS.

Tres misiones:

- **Waypoints** (`/mission/start`): vuela la lista `waypoints` esquivando.
- **Mapeo** (`/mission/map`): explora el área `map_mission.area` (fronteras o
  barrido), dibuja las paredes en el mapa, guarda los archivos y vuelve.
- **Ruta** (`/mission/route`): sobre un mapa ya escaneado y cargado
  (`/map/load`), vuela los puntos marcados en el panel. La ruta se valida
  entera antes de despegar (`planner.validate_route`) y, tras el giro de 360°,
  se comprueba que lo que se ve coincide con el mapa (`_route_anchor_problem`).

Coordenadas: NED de PX4. `waypoints` y `map_mission.area` son **relativos al
punto de despegue** (norte, este) y las alturas son positivas hacia arriba. Los
puntos de una ruta están en el marco del mapa (el de `/map`), como se marcan
en el panel.
"""

import math
from enum import IntEnum

import numpy as np

from uav_mission.avoidance import AvoidConfig, VfhAvoider, angle_diff, wrap_pi
from uav_mission.exploration import (coverage, find_frontiers, lawnmower_waypoints,
                                     select_frontier)
from uav_mission.planner import (GridPlanner, path_lookahead, path_remaining_length,
                                 validate_route)


# Banderas de `estimator_status_flags` de PX4 que dicen de dónde saca la
# posición el EKF. Adentro sirven las locales (visión externa, flujo óptico).
LOCAL_POSITION_FLAGS = ('cs_ev_pos', 'cs_ev_vel', 'cs_opt_flow')
GPS_FLAGS = ('cs_gnss_pos', 'cs_gnss_vel', 'cs_gps')
POSITION_FLAGS = LOCAL_POSITION_FLAGS + GPS_FLAGS + ('cs_inertial_dead_reckoning',)


class State(IntEnum):
    # Los valores coinciden con las constantes STATE_* de uav_map_msgs/MissionStatus.
    IDLE = 0
    ARMING = 1
    TAKEOFF = 2
    NAVIGATE = 3
    AVOID = 4
    HOLD = 5
    RETURN = 6
    LAND = 7
    DONE = 8
    ABORTED = 9
    PREEMPTED = 10
    FAILED = 11
    SCAN = 12


class MissionType(IntEnum):
    NONE = 0
    WAYPOINTS = 1
    MAPPING = 2
    ROUTE = 3


# Nombre de cada misión en `allowed_missions`.
MISSION_NAMES = {MissionType.WAYPOINTS: 'waypoints', MissionType.MAPPING: 'mapeo',
                 MissionType.ROUTE: 'ruta'}


# Estados en los que este nodo maneja el dron y tiene que sostener el flujo de
# setpoints: si se corta, PX4 sale de OFFBOARD por failsafe (COM_OF_LOSS_T).
FLYING_STATES = {State.ARMING, State.TAKEOFF, State.NAVIGATE, State.AVOID,
                 State.HOLD, State.RETURN, State.SCAN}
MOVING_STATES = {State.NAVIGATE, State.AVOID, State.RETURN}

DEFAULTS = {
    # --- misión de waypoints ---
    'waypoints': [15.0, 0.0, 3.0],      # norte, este, altura (relativos al despegue)
    'takeoff_altitude': 3.0,
    'land_at_end': True,
    'waypoint_hold': 0.0,               # s quieto en cada waypoint (etapa `hover` de las pruebas)
    # Qué misiones se pueden empezar: todas | ninguna | una lista separada por
    # comas de waypoints, mapeo, ruta. Lo fija cada etapa de `rmap hitl`
    # (p. ej. en `hover` no se puede mapear).
    'allowed_missions': 'todas',
    # --- vuelo ---
    'cruise_speed': 1.5,                # m/s
    'climb_speed': 1.0,
    'acceptance_radius': 0.8,
    'max_lead': 1.5,                    # m que la zanahoria puede adelantarse al dron
    'nav.lead_time': 1.0,               # s: además, la zanahoria no se adelanta más que v·esto
    'arm_timeout': 15.0,
    'control_rate': 20.0,
    'nav.accel_ramp_sec': 1.5,
    'nav.yaw_mode': 'travel',           # travel | goal | fixed
    'nav.max_yaw_rate': 0.8,            # rad/s
    'nav.use_planner': True,
    'nav.replan_period': 1.0,
    'nav.path_lookahead': 2.5,
    'nav.stuck_timeout': 25.0,          # s sin acercarse al objetivo = inalcanzable
    'nav.stuck_progress': 1.0,          # m que hay que ganar en ese tiempo
    'nav.velocity_feedforward': True,
    # --- planificador ---
    'plan.resolution': 0.3,
    'plan.inflation_radius': 0.65,      # radio del dron + 0.2 m (duro); el resto es costo suave
    'plan.cost_radius': 2.0,
    'plan.unknown_penalty': 0.5,
    'plan.max_expansions': 60000,
    'plan.window_margin': 12.0,
    'plan.max_failures': 3,
    # --- evasión ---
    'avoid.enabled': True,
    'avoid.robot_radius': 0.45,
    'avoid.safety_margin': 0.35,
    'avoid.lookahead': 4.0,             # m mínimos; crece con la distancia de frenado
    'avoid.stop_distance': 1.3,         # m desde el centro: frenado del todo
    'plan.narrow_inflation_radius': 0.55,   # m: 2º intento del A* (0 = no); radio + 10 cm
    'plan.narrow_speed': 0.5,               # m/s máximos por un paso angosto
    'plan.narrow_hold': 4.0,                # s que se mantiene el modo angosto tras el último aviso
    'avoid.narrow_safety_margin': 0.1,      # m de margen del VFH en un paso angosto
    'avoid.narrow_emergency_distance': 0.5, # m de huida en un paso angosto (> radio)
    'avoid.emergency_distance': 0.7,    # < radio + margen: si no, bordear dispara la huida
    'avoid.escape_speed': 0.75,         # m/s al alejarse (ArduPilot AVOID_BACKUP_SPD)
    'avoid.creep_min_travel': 0.4,      # m: con todo tapado, avanzar despacio si entra (0 = no)
    'avoid.creep_speed': 0.4,           # m/s en ese modo
    'avoid.seen_timeout': 1.0,          # s: un sector no mirado en este tiempo es desconocido
    'avoid.fov_check_deg': 20.0,        # ± grados alrededor del avance que tienen que estar vistos
    'avoid.max_decel': 1.0,             # m/s² supuestos para frenar (ArduPilot: ≤ 1)
    'avoid.latency': 0.4,               # s sensor→frenado, sin la edad del dato (PX4 CP_DELAY)
    'avoid.trigger_hold': 0.2,          # s que el desvío tiene que persistir
    'avoid.emergency_hold': 0.15,
    'avoid.blocked_timeout': 10.0,      # s rodeado antes de dar el objetivo por perdido
    'avoid.sensor_timeout': 0.5,        # s de edad (desde la captura) para usar los sectores
    'avoid.hold_on_sensor_loss': True,
    'avoid.require_sensors': True,      # no despegar sin datos de obstáculos
    'avoid.on_failure': 'return',       # return | hold | skip
    # --- misión de mapeo ---
    'map_mission.area': [-5.0, -15.0, 25.0, 15.0],   # n0, e0, n1, e1 relativos al despegue
    'map_mission.altitude': 2.5,
    'map_mission.strategy': 'frontier',              # frontier | lawnmower
    'map_mission.lane_spacing': 6.0,
    'map_mission.max_duration': 600.0,
    'map_mission.min_frontier_length': 0.9,          # m
    'map_mission.coverage_goal': 0.98,
    'map_mission.spin_at_start': True,
    'map_mission.spin_at_goals': False,
    'map_mission.reset_map': True,
    'map_mission.save_on_finish': True,
    'map_mission.return_home': True,
    'map_mission.goal_timeout': 60.0,
    'map_mission.max_goal_failures': 12,
    'map_mission.max_frontier_repeats': 3,
    'scan.yaw_rate': 0.6,
    # --- misión de ruta sobre un mapa guardado (docs/mapa-y-ruta.md) ---
    'route.altitude': 2.5,              # m sobre el despegue (la del mapeo: misma franja)
    'route.max_points': 20,
    'route.max_unknown_fraction': 0.25, # del camino de cada tramo que puede ir por zona sin mapear
    'route.max_anchor_distance': 0.5,   # m que el dron se puede haber movido desde que se cargó el mapa
    # Chequeo del ancla tras el giro de 360° (prior_map.py): con menos
    # concordancia o más corrimiento, el dron aterriza en el despegue.
    'route.min_agreement': 0.6,
    'route.max_offset': 0.5,            # m
    'route.max_offset_yaw_deg': 5.0,
    'route.check_timeout': 15.0,        # s más de giro esperando datos para el chequeo
    # --- failsafes (docs/evasion-entornos-reales.md) ---
    'nav.pose_timeout': 0.5,            # s sin posición válida de PX4: frenar (hold)
    'nav.pose_loss_land_after': 2.0,    # s sin posición: aterrizar en el lugar (0 = nunca)
    # Posición imprecisa = perdida: si PX4 dice que su error horizontal (eph)
    # pasa de esto, frena y (tras pose_loss_land_after) aterriza. Detecta la
    # deriva lenta con xy_valid en true (flujo óptico sobre piso liso). 0 = no.
    'nav.max_position_error': 1.0,      # m
    # Sitio cerrado (sala, casa, galpón): el GPS no sirve adentro (rebota en
    # paredes y techo, salta metros y tuerce el plano). Con esto el mapeo y la
    # ruta no despegan si el EKF de PX4 lo está usando, y en vuelo sin visión
    # ni flujo óptico se frena y aterriza. Lo fija `sala.cerrado` de
    # sala.yaml (false = al aire libre); Gazebo con `posicion: gps` lo apaga.
    'nav.indoor': True,
    'avoid.sensor_loss_land_after': 10.0,  # s sin datos de obstáculos en vuelo: aterrizar (0 = nunca)
    'avoid.on_return_failure': 'land',  # land | hold: si no se puede volver al despegue
    'nav.max_tracking_error': 0.75,     # m (KR usa 0.75): más lejos de la referencia = frenar (0 = off)
    'nav.tracking_brake_sec': 1.0,      # s que se frena al dispararse
    'safety.geofence': [],              # [n0, e0, n1, e1] relativos al despegue; [] = automática
    'safety.geofence_margin': 3.0,      # m alrededor de map_mission.area (geocerca automática)
    'safety.min_altitude': 0.5,         # m sobre el despegue: la referencia nunca baja de esto
    'safety.max_altitude': 20.0,        # m sobre el despegue: ni sube de esto
}


ENUM_PARAMS = {
    'nav.yaw_mode': ('travel', 'goal', 'fixed'),
    'map_mission.strategy': ('frontier', 'lawnmower'),
    'avoid.on_failure': ('return', 'hold', 'skip'),
    'avoid.on_return_failure': ('land', 'hold'),
}
ALLOWED_MISSION_WORDS = ('todas', 'ninguna') + tuple(MISSION_NAMES.values())

# Sin mapa previo (o mientras no llega `/map/prior`). NaN = "no sé".
NO_PRIOR = {'name': '', 'loaded': False, 'agreement': math.nan, 'hits': 0,
            'anchor_n': math.nan, 'anchor_e': math.nan, 'loaded_n': math.nan,
            'loaded_e': math.nan, 'offset_m': math.nan,
            'offset_yaw_deg': math.nan}
WAIT_FOR_DATA = 'esperando datos'   # resultado del chequeo del ancla: todavía no se sabe


def allowed_mission_names(value):
    """'mapeo, ruta' -> {'mapeo', 'ruta'} (palabras sueltas, sin espacios)."""
    return {word.strip() for word in str(value or '').split(',') if word.strip()}


def validate_params(p):
    """Revisa la configuración ANTES de volar. Devuelve `(errores, avisos)`:
    con errores la misión no despega (mejor enterarse en tierra que en el
    aire). Las reglas son las invariantes de CLAUDE.md, "Trampas conocidas"."""
    errors, warnings = [], []

    def num(name):
        try:
            v = float(p(name))
        except (TypeError, ValueError, KeyError):
            errors.append(f'{name}: falta o no es un número')
            return math.nan
        if not math.isfinite(v):
            errors.append(f'{name} = {v}: tiene que ser finito')
        return v

    for name in ('control_rate', 'cruise_speed', 'climb_speed', 'acceptance_radius',
                 'takeoff_altitude', 'plan.resolution', 'avoid.robot_radius',
                 'avoid.max_decel', 'avoid.sensor_timeout', 'avoid.escape_speed',
                 'map_mission.altitude', 'scan.yaw_rate', 'nav.max_yaw_rate',
                 'nav.pose_timeout', 'plan.narrow_speed', 'avoid.creep_speed'):
        if not num(name) > 0.0:
            errors.append(f'{name} = {p(name)}: tiene que ser > 0')
    for name in ('avoid.safety_margin', 'avoid.latency', 'avoid.trigger_hold',
                 'avoid.emergency_hold', 'nav.pose_loss_land_after', 'nav.max_position_error',
                 'avoid.sensor_loss_land_after', 'nav.max_tracking_error',
                 'avoid.creep_min_travel'):
        if not num(name) >= 0.0:
            errors.append(f'{name} = {p(name)}: no puede ser negativo')

    if not isinstance(p('nav.indoor'), bool):
        errors.append(f"nav.indoor = {p('nav.indoor')!r}: tiene que ser true o false")

    rate = num('control_rate')
    if 0.0 < rate < 10.0:
        errors.append(f'control_rate = {rate} Hz: PX4 pide el flujo de OFFBOARD a > 2 Hz y '
                      'la evasión necesita >= 10 Hz')
    radius, margin = num('avoid.robot_radius'), num('avoid.safety_margin')
    emergency = num('avoid.emergency_distance')
    if not emergency < radius + margin:
        errors.append(f'avoid.emergency_distance = {emergency} >= robot_radius + safety_margin '
                      f'= {radius + margin}: bordear una pared dispararía la huida')
    if not emergency > radius:
        warnings.append(f'avoid.emergency_distance = {emergency} <= robot_radius = {radius}: la '
                        'huida empezaría ya tocando')
    if not num('avoid.stop_distance') > emergency:
        errors.append('avoid.stop_distance tiene que ser mayor que avoid.emergency_distance')
    n_margin, n_emerg = num('avoid.narrow_safety_margin'), num('avoid.narrow_emergency_distance')
    if not (n_margin >= 0.0 and 0.0 < n_emerg < radius + n_margin):
        warnings.append('avoid.narrow_*: la emergencia en paso angosto debería quedar entre 0 y '
                        'robot_radius + narrow_safety_margin')
    if num('plan.inflation_radius') < radius:
        warnings.append(f'plan.inflation_radius < avoid.robot_radius ({radius}): el A* traza '
                        'caminos por donde el dron no entra')

    lo, hi = num('safety.min_altitude'), num('safety.max_altitude')
    if not lo < hi:
        errors.append(f'safety.min_altitude ({lo}) tiene que ser menor que max_altitude ({hi})')
    for name in ('takeoff_altitude', 'map_mission.altitude', 'route.altitude'):
        v = num(name)
        if math.isfinite(v) and not lo <= v <= hi:
            warnings.append(f'{name} = {v} m queda fuera de [{lo}, {hi}]: se recorta '
                            '(safety.*_altitude)')
    try:
        flat = [float(v) for v in (p('waypoints') or [])]
    except (TypeError, ValueError):
        flat = None
        errors.append('waypoints: tienen que ser números')
    if flat is not None:
        if len(flat) % 3:
            errors.append(f'waypoints tiene {len(flat)} valores: múltiplo de 3 (n, e, altura)')
        elif not all(math.isfinite(v) for v in flat):
            errors.append('waypoints con valores no finitos')
        else:
            for i in range(0, len(flat), 3):
                if not lo <= flat[i + 2] <= hi:
                    warnings.append(f'waypoint {i // 3}: altura {flat[i + 2]} m fuera de '
                                    f'[{lo}, {hi}]: se recorta')
    try:
        area = [float(v) for v in p('map_mission.area')]
        if len(area) != 4 or not all(math.isfinite(v) for v in area):
            errors.append('map_mission.area: [n0, e0, n1, e1] finitos')
        elif not (area[0] < area[2] and area[1] < area[3]):
            errors.append(f'map_mission.area = {area}: hace falta n0 < n1 y e0 < e1')
    except (TypeError, ValueError):
        errors.append('map_mission.area: [n0, e0, n1, e1] numéricos')
    fence = list(p('safety.geofence') or [])
    if fence and (len(fence) != 4 or not (float(fence[0]) < float(fence[2])
                                          and float(fence[1]) < float(fence[3]))):
        errors.append(f'safety.geofence = {fence}: [] o [n0, e0, n1, e1] con n0 < n1, e0 < e1')
    for name, allowed in ENUM_PARAMS.items():
        if p(name) not in allowed:
            errors.append(f'{name} = {p(name)!r}: tiene que ser uno de {list(allowed)}')
    words = allowed_mission_names(p('allowed_missions'))
    if not words or not words <= set(ALLOWED_MISSION_WORDS):
        errors.append(f'allowed_missions = {p("allowed_missions")!r}: palabras de '
                      f'{list(ALLOWED_MISSION_WORDS)} separadas por comas')
    errors.extend(_route_param_errors(num))
    if not p('avoid.enabled'):
        warnings.append('avoid.enabled = false: el dron vuela SIN evasión')
    elif not p('avoid.require_sensors'):
        warnings.append('avoid.require_sensors = false: puede despegar sin datos de obstáculos')
    return errors, warnings


def check_route(planner, job):
    """Segundo paso de `/mission/route`: valida la ruta de `prepare_route`.
    Sin estado ni lock: el nodo lo corre fuera del lazo de control."""
    return validate_route(planner, job['snapshot'], job['start'],
                          [p[:2] for p in job['points']], fence=job['fence'],
                          max_unknown_fraction=job['max_unknown_fraction'])


def _route_param_errors(num):
    """Reglas de `route.*`. Un chequeo del ancla apagado (concordancia 0,
    corrimiento enorme) es un error: es lo único que frena una ruta volada
    sobre un mapa corrido (otra marca de despegue, otro rumbo)."""
    out = []
    if not num('route.altitude') > 0.0:
        out.append('route.altitude: tiene que ser > 0')
    if not 1 <= num('route.max_points') <= 100:
        out.append('route.max_points: entre 1 y 100')
    if not 0.0 <= num('route.max_unknown_fraction') <= 1.0:
        out.append('route.max_unknown_fraction: entre 0 y 1')
    if not 0.0 < num('route.max_anchor_distance') <= 2.0:
        out.append('route.max_anchor_distance: entre 0 y 2 m')
    if not 0.3 <= num('route.min_agreement') <= 1.0:
        out.append('route.min_agreement: entre 0.3 y 1 (más bajo no detecta un mapa corrido)')
    if not 0.0 < num('route.max_offset') <= 1.0:
        out.append('route.max_offset: entre 0 y 1 m')
    if not 0.0 < num('route.max_offset_yaw_deg') <= 10.0:
        out.append('route.max_offset_yaw_deg: entre 0 y 10°')
    if not num('route.check_timeout') > 0.0:
        out.append('route.check_timeout: tiene que ser > 0')
    return out


def distance_2d(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def bearing_between(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


class MissionCore:

    def __init__(self, param=None, log=None):
        self.param = param or (lambda name: DEFAULTS[name])
        self.log = log or (lambda level, msg: None)

        self.state = State.IDLE
        self.mission = MissionType.NONE
        self.message = 'esperando /mission/start o /mission/map'

        # --- entradas ---
        self.position = None
        self.velocity = (0.0, 0.0, 0.0)
        self.heading = 0.0
        self.position_valid = False
        self.position_error = math.nan   # eph de PX4 (m); NaN = no se sabe
        # Banderas del EKF de PX4 (estimator_status_flags). None = nunca
        # llegaron (simulación sin PX4): no se juzga la fuente.
        self.position_flags = None
        self.armed = False
        self.offboard = False
        self._sectors = None
        self._sectors_stamp = -math.inf
        self._sectors_ever = False
        self._sectors_range = math.inf
        self._sectors_live = None
        self._sectors_seen_age = None
        self._fov_scale = 1.0
        self.snapshot = None
        self.prior = dict(NO_PRIOR)   # estado del mapa previo (mapper_core.prior_status)
        self._confirmed_prior = None  # (nombre, ancla) del mapa ya confirmado en vuelo
        self._route_checked = False
        self._route_check_since = None
        self.route_check = None       # último RouteCheck (el camino se dibuja en el panel)
        self.walls_summary = (0, 0, 0)
        self._input_rejects = {}      # entradas descartadas por inválidas, por tipo

        # --- salidas ---
        self.setpoint = None          # (n, e, d, yaw)
        self.velocity_setpoint = None  # (vn, ve) feedforward o None
        self.stream_offboard = False
        self._commands = []

        # --- estado interno ---
        self.home = None
        self._carrot = None
        self._yaw_sp = 0.0
        self._now = 0.0
        self._last_step = None
        self._dt = 0.05
        self._arm_ticks = 0
        self._arm_attempts = 0
        self._last_arm_request = -math.inf
        self._land_requested = False
        self._takeoff_xy = None
        self._hold_anchor = None
        self._paused_from = None
        self._ramp_start = None
        self._scan_swept = 0.0
        self._scan_return = None
        self._distance_traveled = 0.0
        self._last_position = None

        self._waypoints = []
        self._wp_index = 0
        self._wp_hold_until = None
        self._goal = None
        self._goal_kind = ''
        self._goal_id = 0
        self._goal_started = 0.0
        self._progress_best = math.inf
        self._progress_best_path = math.inf
        self._progress_time = 0.0
        self._path = None
        self._path_goal_id = -1
        self._plan_pending = False
        self._last_plan_time = -math.inf
        self._plan_failures = 0
        self._plan_reason = ''
        self._goal_reachable = None
        self._narrow = False
        self._narrow_until = -math.inf

        self._avoid_dir_prev = None
        self._deviate_since = None
        self._freeze_anchor = None     # dónde se empezó a frenar (se sostiene ahí)
        self._emergency_since = None
        self._blocked_since = None
        self._avoid_active = False
        self._avoid_reason = ''
        self._sensor_loss_warned = False
        self._nearest = math.inf
        self._nearest_bearing = 0.0
        self._speed_cap = math.inf
        self._ahead = math.inf

        # --- failsafes ---
        self._pose_time = None          # instante de la última posición válida (None = "ahora")
        self._pose_lost_since = None
        self._sensor_lost_since = None
        self._tracking_brake_until = -math.inf
        self._fence = None              # (n0, e0, n1, e1) absolutos, o None
        self._fence_warned = False

        self._map_area = None
        self._map_start = 0.0
        self._lanes = []
        self._blacklist = []
        self._chosen_frontiers = []
        self._goal_failures = 0
        self._blacklist_retried = False
        self.unreached = 0              # zonas sin mapear que no se pudieron alcanzar
        self.mapping_result = ''        # '' | 'completo' | 'incompleto (...)'
        self.goals_reached = 0
        self.coverage = 0.0
        self.frontiers_open = 0
        self._last_frontier_check = -math.inf

        self.config_errors, warnings = validate_params(self.p)
        for message in self.config_errors:
            self.log('error', f'configuración inválida: {message}')
        for message in warnings:
            self.log('warn', f'configuración: {message}')
        self.avoider = VfhAvoider(self._avoid_config())

    # ------------------------------------------------------------------
    # Parámetros
    # ------------------------------------------------------------------
    def p(self, name):
        return self.param(name)

    def _avoid_config(self):
        return AvoidConfig(
            robot_radius=self.p('avoid.robot_radius'),
            safety_margin=self.p('avoid.safety_margin'),
            lookahead=self.p('avoid.lookahead'),
            stop_distance=self.p('avoid.stop_distance'),
            emergency_distance=self.p('avoid.emergency_distance'),
            escape_speed=self.p('avoid.escape_speed'),
            creep_min_travel=self.p('avoid.creep_min_travel'),
            creep_speed=self.p('avoid.creep_speed'),
            max_decel=self.p('avoid.max_decel'),
            latency=self.p('avoid.latency'))

    def make_planner(self):
        """El nodo y el simulador construyen el planificador con esto, para que
        corra fuera del lazo de control (es lo único lento)."""
        return GridPlanner(resolution=self.p('plan.resolution'),
                           inflation_radius=self.p('plan.inflation_radius'),
                           cost_radius=self.p('plan.cost_radius'),
                           unknown_penalty=self.p('plan.unknown_penalty'),
                           max_expansions=int(self.p('plan.max_expansions')),
                           window_margin=self.p('plan.window_margin'),
                           narrow_inflation_radius=self.p('plan.narrow_inflation_radius'),
                           narrow_clearance=(self.p('avoid.robot_radius')
                                             + self.p('avoid.safety_margin')))

    def _load_waypoints(self):
        flat = [float(v) for v in (self.p('waypoints') or [])]
        if len(flat) % 3 != 0 or not flat:
            self.log('error', f'waypoints tiene {len(flat)} valores: tiene que ser múltiplo '
                              'de 3 (norte, este, altura)')
            return []
        wps = []
        for i in range(0, len(flat), 3):
            if flat[i + 2] <= 0.0:
                self.log('warn', f'waypoint {i // 3} con altura {flat[i + 2]} m: se espera '
                                 'altura positiva sobre el despegue')
            wps.append((flat[i], flat[i + 1], flat[i + 2]))
        return wps

    # ------------------------------------------------------------------
    # Entradas
    # ------------------------------------------------------------------
    def update_vehicle(self, position, velocity, heading, valid=True, stamp=None,
                       position_error=None):
        """Posición de PX4. `stamp`: cuándo llegó (para el timeout de pose); sin
        stamp se la toma como recién llegada. `position_error`: el `eph` de PX4
        (m, error horizontal estimado); None o NaN = no se sabe."""
        try:
            self.position_error = float(position_error)
        except (TypeError, ValueError):
            self.position_error = math.nan
        position = tuple(float(v) for v in position[:3])
        # PX4 manda NaN en x/y/z cuando el estimador no tiene esa componente
        # (aunque a veces con xy_valid todavía en true un ciclo): es pérdida de
        # posición, no una posición.
        if not all(math.isfinite(v) for v in position):
            valid = False
        self.position_valid = bool(valid)
        if not valid:
            return
        self._pose_time = None if stamp is None else float(stamp)
        if self.armed and self._last_position is not None:
            self._distance_traveled += math.dist(position, self._last_position)
        self._last_position = position
        self.position = position
        # Velocidad o rumbo no finitos: 0 (no hay feedforward) / el último bueno.
        self.velocity = tuple(float(v) if math.isfinite(float(v)) else 0.0
                              for v in tuple(velocity)[:3])
        if math.isfinite(float(heading)):
            self.heading = float(heading)

    def update_position_source(self, flags):
        """Qué usa el EKF de PX4 para la posición (`estimator_status_flags`
        como dict de bools). Lo juzgan `_indoor_start_problem` (antes de
        despegar) y `_indoor_position_lost` (en vuelo)."""
        self.position_flags = {name: bool(flags.get(name)) for name in POSITION_FLAGS}

    def update_status(self, armed, offboard):
        was_offboard = self.offboard
        self.armed = bool(armed)
        self.offboard = bool(offboard)
        # Si perdemos OFFBOARD sin pedirlo, el piloto tomó el control desde QGC
        # o la radio. Pelear mandando setpoints sería lo peor: nos apartamos.
        if (was_offboard and not self.offboard and self.state in FLYING_STATES
                and self.state != State.ARMING and not self._land_requested):
            self._enter(State.PREEMPTED, 'el dron salió de OFFBOARD desde afuera: control cedido')

    def update_sectors(self, ranges, stamp, range_max=math.inf, live=None, seen_age=None):
        """Sectores de obstáculos. `stamp`: instante de CAPTURA del dato más
        nuevo que los formó (no el de llegada): con eso se sabe su edad.
        `live`: los mismos sectores sólo con sensores en vivo (sin la memoria
        del mapa); la emergencia se decide con ellos. `seen_age`: por sector,
        s entre la última vez que un sensor lo miró y `stamp` (inf = nunca)."""
        ranges = np.asarray(ranges, dtype=float).reshape(-1)
        if ranges.size < 8 or not math.isfinite(float(stamp)):
            # Mensaje inservible (sin sectores, o sin instante de captura): se
            # ignora y el dato anterior envejece solo hasta el failsafe.
            self._warn_input('sectores', f'sectores ignorados ({ranges.size} sectores, '
                                         f'stamp {stamp})')
            return
        # NaN = "no sé": se trata como sector no visto (no como libre, que es
        # lo que haría un NaN en cualquier comparación).
        bad = np.isnan(ranges)
        ranges = np.where(bad, math.inf, ranges)
        self._sectors = ranges
        self._sectors_live = None
        if live is not None and len(live) == len(ranges):
            live = np.asarray(live, dtype=float)
            self._sectors_live = np.where(np.isnan(live), math.inf, live)
        self._sectors_seen_age = None
        if seen_age is not None and len(seen_age) == len(ranges):
            age = np.asarray(seen_age, dtype=float)
            self._sectors_seen_age = np.where(np.isnan(age), math.inf, age)
        if np.any(bad):
            if self._sectors_seen_age is None:
                self._sectors_seen_age = np.zeros(len(ranges))
            self._sectors_seen_age[bad] = math.inf
        self._sectors_stamp = float(stamp)
        self._sectors_ever = True
        self._sectors_range = float(range_max) if range_max and range_max > 0 else math.inf
        if len(self._sectors) != self.avoider.n_bins:
            self.avoider = VfhAvoider(self._avoid_config(), n_bins=len(self._sectors))
            self._narrow = False

    def update_map(self, snapshot):
        res = getattr(snapshot, 'resolution', None)
        values = getattr(snapshot, 'values', None)
        if (snapshot is None or values is None or getattr(values, 'ndim', 0) != 2
                or not res or not math.isfinite(float(res)) or float(res) <= 0.0):
            self._warn_input('mapa', 'mapa ignorado: sin valores 2D o resolución inválida')
            return
        self.snapshot = snapshot

    def update_prior(self, status):
        """Estado del mapa previo que publica el mapper (`PriorMapStatus`).

        Lo que no es un número finito queda en NaN ("no sé"): el chequeo del
        ancla espera en vez de aprobar con basura.
        """
        clean = dict(NO_PRIOR)
        try:
            clean['name'] = str(status.get('name', ''))[:120]
            clean['loaded'] = bool(status.get('loaded', False))
            clean['hits'] = int(status.get('hits', 0) or 0)
            for key in ('agreement', 'anchor_n', 'anchor_e', 'loaded_n', 'loaded_e',
                        'offset_m', 'offset_yaw_deg'):
                value = float(status.get(key, math.nan))
                clean[key] = value if math.isfinite(value) else math.nan
        except (AttributeError, TypeError, ValueError):
            self._warn_input('prior', 'estado del mapa previo ignorado: no es un dict válido')
            return
        self.prior = clean

    def update_walls_summary(self, flat, irregular, obstacles):
        self.walls_summary = (int(flat), int(irregular), int(obstacles))

    def _warn_input(self, key, message):
        """Avisa de una entrada descartada la 1.ª vez y después cada 100, para
        no llenar el log a la frecuencia del tópico."""
        n = self._input_rejects.get(key, 0) + 1
        self._input_rejects[key] = n
        if n == 1 or n % 100 == 0:
            self.log('warn', f'{message} [{n} en total]')

    def pop_commands(self):
        out, self._commands = self._commands, []
        return out

    def _sectors_fresh(self, now):
        return self._sectors is not None and now - self._sectors_stamp <= self.p('avoid.sensor_timeout')

    def _sectors_age(self, now):
        return max(0.0, now - self._sectors_stamp) if self._sectors is not None else math.inf

    def _seen_mask(self, now):
        """Sectores que un sensor miró hace menos de `avoid.seen_timeout` s
        (None = no se sabe: se asumen todos vistos, como antes)."""
        if self._sectors_seen_age is None:
            return None
        age = self._sectors_seen_age + self._sectors_age(now)
        return age <= float(self.p('avoid.seen_timeout'))

    def _fov_factor(self, seen, direction):
        """Como `scaleToFOV` de PX4-Avoidance: la fracción de los sectores
        alrededor del avance que se están viendo. 0 = avanzar a ciegas: no se
        avanza, se gira hasta tenerlo en el campo del sensor."""
        if seen is None:
            return 1.0
        n = len(seen)
        centers = np.arange(n) * (2.0 * math.pi / n)
        diff = np.abs(np.arctan2(np.sin(centers - direction), np.cos(centers - direction)))
        window = diff <= math.radians(float(self.p('avoid.fov_check_deg')))
        if not np.any(window):
            return 1.0
        return float(np.count_nonzero(seen[window])) / float(np.count_nonzero(window))

    # ------------------------------------------------------------------
    # Servicios
    # ------------------------------------------------------------------
    def _can_start(self, now):
        if self.config_errors:
            return False, ('configuración inválida, no se despega: '
                           + '; '.join(self.config_errors[:3])
                           + (f' (+{len(self.config_errors) - 3} más)'
                              if len(self.config_errors) > 3 else ''))
        if self.state in FLYING_STATES and self.state != State.HOLD:
            return False, f'la misión ya está corriendo ({self.state.name})'
        if not self.position_valid or self.position is None:
            return False, 'todavía no hay posición local válida de PX4'
        problem = self._indoor_start_problem()
        if problem:
            return False, problem
        if (self.p('avoid.enabled') and self.p('avoid.require_sensors')
                and not self._sectors_fresh(now)):
            return False, ('no llegan datos de obstáculos (/obstacles/sectors): ¿está '
                           'corriendo mapper_node y publicando el sensor?')
        return True, ''

    def _allowed(self, kind):
        allowed = self.p('allowed_missions')
        words = allowed_mission_names(allowed)
        if 'todas' in words or kind in words:
            return True, ''
        return False, (f'en esta etapa no se permite la misión de {kind} '
                       f'(allowed_missions = {allowed})')

    def prepare_route(self, points, now):
        """Primer paso de `/mission/route`, con el lock del nodo: chequeos
        baratos y los datos para validar la ruta AFUERA del lock (el A* de
        varios tramos puede tardar más que un ciclo de control).

        `points`: [(n, e) o (n, e, altura)] en el marco del mapa; altura <= 0
        o ausente = `route.altitude`. Devuelve `(ok, motivo, trabajo)`.
        """
        ok, why = self._allowed('ruta')
        if not ok:
            return False, why, None
        ok, why = self._can_start(now)
        if not ok:
            return False, why, None
        ok, why = self._prior_ready()
        if not ok:
            return False, why, None
        route, why = self._clean_route(points)
        if route is None:
            return False, why, None
        job = {'snapshot': self.snapshot, 'start': (self.position[0], self.position[1]),
               'points': route, 'fence': self._route_fence(route, self.position),
               'max_unknown_fraction': float(self.p('route.max_unknown_fraction'))}
        return True, '', job

    def start_route(self, job, check, now):
        """Último paso de `/mission/route`, de nuevo con el lock: arranca si la
        validación (`planner.validate_route`) aprobó y nada cambió mientras."""
        self.route_check = check
        if not check.ok:
            return False, f'ruta rechazada: {check.message}'
        ok, why = self._can_start(now)
        if not ok:
            return False, why
        if distance_2d(self.position, job['start']) > float(self.p('route.max_anchor_distance')):
            return False, 'el dron se movió mientras se validaba la ruta: volver a pedirla'
        self._waypoints = list(job['points'])
        self._begin(MissionType.ROUTE, now)
        return True, f'misión de ruta iniciada: {check.message}'

    def request_route(self, points, now, planner=None):
        """Los tres pasos de una vez (simulación offline y pruebas, sin lock)."""
        ok, why, job = self.prepare_route(points, now)
        if not ok:
            return False, why
        check = check_route(planner or self.make_planner(), job)
        return self.start_route(job, check, now)

    def _prior_ready(self):
        """¿Hay un mapa previo anclado donde está el dron ahora?"""
        prior = self.prior
        if not prior['loaded']:
            return False, 'no hay un mapa cargado: elegir uno en "Cargar mapa" (con el dron en tierra)'
        if self._confirmed_prior == self._prior_key():
            # Ya voló con este mapa y coincidió: el marco del EKF es el mismo y
            # aterrizar a 0.5 m de la marca no lo corre. Igual se vuelve a
            # comprobar en el giro de cada vuelo.
            return True, ''
        # Se mide desde donde estaba el dron al cargarlo: con un mapa de esta
        # misma sesión el ancla es el despegue del mapeo, no ese punto.
        # (Un mapper viejo no manda loaded_*: entonces vale el ancla.)
        ref_n, ref_e = prior['loaded_n'], prior['loaded_e']
        if not (math.isfinite(ref_n) and math.isfinite(ref_e)):
            ref_n, ref_e = prior['anchor_n'], prior['anchor_e']
        moved = math.hypot(self.position[0] - ref_n, self.position[1] - ref_e)
        if not moved <= float(self.p('route.max_anchor_distance')):
            return False, (f'el dron está a {moved:.1f} m de donde se cargó el mapa: ponerlo en la '
                           'marca de despegue y volver a cargarlo')
        return True, ''

    def _prior_key(self):
        """Identifica UNA carga del mapa: otra carga cambia el ancla o el nombre."""
        prior = self.prior
        if not prior['loaded']:
            return None
        return (prior['name'], round(prior['anchor_n'], 3), round(prior['anchor_e'], 3))

    def _clean_route(self, points):
        """Lista de (n, e, altura) válida, o (None, motivo)."""
        default_alt = float(self.p('route.altitude'))
        try:
            raw = [tuple(float(v) for v in p) for p in (points or [])]
        except (TypeError, ValueError):
            return None, 'puntos de la ruta: tienen que ser números'
        if not raw:
            return None, 'la ruta no tiene puntos'
        if len(raw) > int(self.p('route.max_points')):
            return None, f'demasiados puntos ({len(raw)}; máximo {int(self.p("route.max_points"))})'
        route = []
        for i, p in enumerate(raw):
            if len(p) not in (2, 3) or not all(math.isfinite(v) for v in p):
                return None, f'punto {i}: hacen falta norte, este (y altura) finitos'
            altitude = p[2] if len(p) == 3 and p[2] > 0.0 else default_alt
            route.append((p[0], p[1], altitude))
        return route, ''

    def _route_fence(self, route, start):
        """Geocerca de la ruta (absoluta): la explícita, o la caja que encierra
        el despegue y los puntos más `safety.geofence_margin`."""
        fence = [float(v) for v in (self.p('safety.geofence') or [])]
        if len(fence) == 4:
            return (start[0] + min(fence[0], fence[2]), start[1] + min(fence[1], fence[3]),
                    start[0] + max(fence[0], fence[2]), start[1] + max(fence[1], fence[3]))
        margin = float(self.p('safety.geofence_margin'))
        ns = [p[0] for p in route] + [start[0]]
        es = [p[1] for p in route] + [start[1]]
        return (min(ns) - margin, min(es) - margin, max(ns) + margin, max(es) + margin)

    def start_waypoints(self, now):
        ok, why = self._allowed('waypoints')
        if not ok:
            return False, why
        ok, why = self._can_start(now)
        if not ok:
            return False, why
        self._waypoints = self._load_waypoints()
        if not self._waypoints:
            return False, 'no hay waypoints cargados'
        self._begin(MissionType.WAYPOINTS, now)
        return True, f'misión de waypoints iniciada ({len(self._waypoints)} puntos)'

    def start_mapping(self, now):
        ok, why = self._allowed('mapeo')
        if not ok:
            return False, why
        ok, why = self._can_start(now)
        if not ok:
            return False, why
        area = [float(v) for v in (self.p('map_mission.area') or [])]
        if len(area) != 4 or area[0] == area[2] or area[1] == area[3]:
            return False, 'map_mission.area tiene que ser [norte_min, este_min, norte_max, este_max]'
        if self.p('map_mission.reset_map'):
            self._commands.append('map_reset')
        self._begin(MissionType.MAPPING, now)
        n0, e0, n1, e1 = area
        return True, (f'misión de mapeo iniciada: área de {abs(n1 - n0):.0f} x {abs(e1 - e0):.0f} m '
                      f'a {self.p("map_mission.altitude"):.1f} m, estrategia '
                      f'{self.p("map_mission.strategy")}')

    def pause(self, now):
        if self.state not in (State.NAVIGATE, State.AVOID, State.TAKEOFF, State.RETURN, State.SCAN):
            return False, f'no se puede pausar en {self.state.name}'
        self._paused_from = self.state
        self._enter(State.HOLD, 'pausada: manteniendo posición')
        return True, 'misión pausada'

    def resume(self, now):
        if self.state != State.HOLD or self._paused_from is None:
            return False, f'no está pausada (estado {self.state.name})'
        target = self._paused_from
        self._paused_from = None
        self._ramp_start = now
        self._path = None
        self._reset_progress(now)
        self._enter(target, 'misión reanudada')
        return True, 'misión reanudada'

    def cancel(self, now):
        if self.state not in FLYING_STATES or self.state == State.ARMING:
            return False, f'nada que cancelar (estado {self.state.name})'
        self._go_home(now, 'misión cancelada: volviendo al despegue')
        return True, 'cancelada, volviendo al punto de despegue'

    def abort(self, now):
        if not self.armed:
            return False, 'el dron no está armado'
        self._request_land('misión abortada: aterrizaje inmediato', State.ABORTED)
        return True, 'abortada, aterrizando en el lugar'

    # ------------------------------------------------------------------
    # Transiciones
    # ------------------------------------------------------------------
    def _enter(self, state, message):
        if state != self.state:
            self.log('info', f'{self.state.name} -> {state.name}: {message}')
            if state == State.HOLD and self.position is not None:
                self._hold_anchor = (self.position[0], self.position[1])
        self.state = state
        self.message = message

    def _begin(self, mission, now):
        self.mission = mission
        self._wp_index = 0
        self._wp_hold_until = None
        self._goal = None
        self._path = None
        self._blacklist = []
        self._chosen_frontiers = []
        self._goal_failures = 0
        self._blacklist_retried = False
        self.unreached = 0              # zonas sin mapear que no se pudieron alcanzar
        self.mapping_result = ''        # '' | 'completo' | 'incompleto (...)'
        self.goals_reached = 0
        self._land_requested = False
        self._paused_from = None
        self._route_checked = False
        self._route_check_since = None
        self.avoider.reset()
        airborne = self.armed and self.offboard and self.state == State.HOLD
        if not airborne:
            self.home = self.position
            self._distance_traveled = 0.0
        self._map_start = now
        if mission == MissionType.MAPPING:
            n0, e0, n1, e1 = [float(v) for v in self.p('map_mission.area')]
            hn, he = self.home[0], self.home[1]
            self._map_area = (hn + n0, he + e0, hn + n1, he + e1)
            self._lanes = lawnmower_waypoints(self._map_area, self.p('map_mission.lane_spacing'),
                                              start_ne=self.position[:2])
        self._carrot = list(self.position)
        self._yaw_sp = self.heading
        self._takeoff_xy = (self.position[0], self.position[1])
        if airborne:
            self._compute_fence()
            self._enter(State.TAKEOFF, f'ya en el aire: ajustando altura a {self._mission_altitude():.1f} m')
        else:
            self._arm_ticks = 0
            self._arm_attempts = 0
            self._last_arm_request = -math.inf
            self._enter(State.ARMING, 'armando y entrando en OFFBOARD')

    def _mission_altitude(self):
        if self.mission == MissionType.MAPPING:
            return float(self.p('map_mission.altitude'))
        if self.mission == MissionType.ROUTE:
            return float(self.p('route.altitude'))
        return float(self.p('takeoff_altitude'))

    def _altitude_down(self, altitude):
        return self.home[2] - altitude

    def _set_goal(self, north, east, altitude, kind, now):
        low, high = float(self.p('safety.min_altitude')), float(self.p('safety.max_altitude'))
        if not low <= altitude <= high:
            self.log('warn', f'{kind}: altura {altitude:.1f} m fuera de [{low:.1f}, {high:.1f}] m '
                             '(safety.min_altitude / max_altitude): se recorta')
            altitude = min(max(altitude, low), high)
        self._goal = (float(north), float(east), self._altitude_down(altitude))
        self._goal_kind = kind
        self._goal_id += 1
        self._goal_started = now
        self._path = None
        self._goal_reachable = None
        self._narrow_until = -math.inf
        self._set_narrow(False)
        self._plan_failures = 0
        self._blocked_since = None
        self._reset_progress(now)
        self._ramp_start = now
        state = State.RETURN if kind == 'home' else State.NAVIGATE
        self._enter(state, f'rumbo a {kind} ({north:.1f}, {east:.1f})')

    def _reset_progress(self, now):
        self._progress_best = math.inf
        self._progress_best_path = math.inf
        self._progress_time = now

    def _go_home(self, now, message):
        self.log('info', message)
        altitude = self.home[2] - self._carrot[2] if self._carrot else self._mission_altitude()
        self._set_goal(self.home[0], self.home[1], max(altitude, 1.0), 'home', now)
        self.message = message

    def _request_land(self, message, land_state=State.LAND):
        self._land_requested = True
        self._enter(land_state, message)
        self._commands.append('land')

    # ------------------------------------------------------------------
    # Lazo principal
    # ------------------------------------------------------------------
    def step(self, now):
        if self._last_step is None:
            self._dt = 1.0 / float(self.p('control_rate'))
        else:
            self._dt = min(max(now - self._last_step, 0.0), 0.25)
        self._last_step = now
        self._now = now
        self.velocity_setpoint = None

        if self.state in FLYING_STATES:
            if self.position is None:
                self.stream_offboard = False
                return
            self.stream_offboard = True
            self._step_flight(now)
            self._publishable_setpoint()
        elif self.state in (State.LAND, State.ABORTED):
            self._step_landing()
        else:
            self.stream_offboard = False

    def _publishable_setpoint(self):
        """Última barrera antes de PX4: un setpoint con NaN/inf no sale nunca.
        Si la cuenta dio algo no finito (bug o entrada que se coló), se
        sostiene el último setpoint bueno y se pasa a HOLD."""
        sp = (self._carrot[0], self._carrot[1], self._carrot[2], wrap_pi(self._yaw_sp))
        if all(math.isfinite(float(v)) for v in sp):
            self.setpoint = sp
            if self.velocity_setpoint is not None and not all(
                    math.isfinite(float(v)) for v in self.velocity_setpoint):
                self.velocity_setpoint = None
            return
        self.velocity_setpoint = None
        good = self.setpoint if self.setpoint is not None and all(
            math.isfinite(float(v)) for v in self.setpoint) else None
        if good is None and self.position is not None:
            good = (self.position[0], self.position[1], self.position[2],
                    wrap_pi(self.heading))
        self.setpoint = good
        if good is not None:
            self._carrot = list(good[:3])
            self._yaw_sp = good[3]
        else:
            self.stream_offboard = False
        if self.state != State.HOLD:
            self.log('error', f'setpoint no finito {sp}: se sostiene el último bueno (HOLD)')
            self._enter(State.HOLD, 'error interno: setpoint no finito')

    def _step_landing(self):
        # PX4 puede tardar unos ciclos en aceptar AUTO_LAND; mientras siga en
        # OFFBOARD se insiste. Una vez fuera, dejar de publicar setpoints.
        if self.offboard:
            self.stream_offboard = True
            if self._carrot is not None:
                self.setpoint = (self._carrot[0], self._carrot[1], self._carrot[2], wrap_pi(self._yaw_sp))
            self._commands.append('land')
            return
        self.stream_offboard = False
        if not self.armed and self.state == State.LAND:
            self._enter(State.DONE, 'misión completada, dron desarmado' + (
                f' — mapeo {self.mapping_result}' if self.mapping_result else ''))

    def _step_flight(self, now):
        if self.state == State.ARMING:
            self._step_arming(now)
            return
        if self._pose_failsafe(now) or self._sensor_failsafe(now):
            return
        if self.state == State.HOLD:
            self._hold()
            return
        if self.state == State.TAKEOFF:
            self._step_takeoff(now)
            return
        if self.state == State.SCAN:
            self._step_scan(now)
            return
        self._step_navigation(now)

    # ------------------------------------------------------------------
    # Failsafes
    # ------------------------------------------------------------------
    def _pose_failsafe(self, now):
        """Sin posición válida de PX4 (tópico cortado o xy_valid = False en
        vuelo): no se puede navegar ni esquivar con una pose congelada. Se deja
        fija la referencia (PX4 frena) y, si dura, se aterriza en el lugar.
        Devuelve True si tomó el control de este ciclo."""
        age = 0.0 if self._pose_time is None else now - self._pose_time
        imprecise = self._position_imprecise()
        no_indoor = self._indoor_position_lost()
        lost = ((not self.position_valid) or age > float(self.p('nav.pose_timeout'))
                or imprecise or no_indoor)
        if not lost:
            if self._pose_lost_since is not None:
                self.log('info', f'posición de PX4 recuperada tras {now - self._pose_lost_since:.1f} s')
                self._pose_lost_since = None
                self._ramp_start = now
            return False
        if self._pose_lost_since is None:
            self._pose_lost_since = now
            if imprecise:
                self.log('warn', f'posición imprecisa: PX4 estima {self.position_error:.1f} m de '
                                 'error (eph). ¿Deriva del flujo óptico? Frenando')
            elif no_indoor:
                self.log('warn', 'sitio cerrado: el EKF de PX4 se quedó sin visión ni flujo '
                                 'óptico (sólo GPS o a ciegas): frenando')
            else:
                self.log('warn', 'sin posición válida de PX4 (vehicle_local_position cortada o '
                                 'xy_valid = false): frenando con la referencia fija')
        self.velocity_setpoint = None
        land_after = float(self.p('nav.pose_loss_land_after'))
        why = (f'posición imprecisa (eph {self.position_error:.1f} m)' if imprecise
               else 'sin posición de interiores (visión o flujo)' if no_indoor
               else 'sin posición válida')
        if land_after > 0.0 and now - self._pose_lost_since > land_after:
            self._request_land(f'{why} hace {now - self._pose_lost_since:.1f} s: '
                               'aterrizando en el lugar')
            return True
        self.message = f'{why} hace {now - self._pose_lost_since:.1f} s: frenando'
        return True

    def _position_imprecise(self):
        """PX4 dice que su posición tiene más error que `nav.max_position_error`.

        No cuenta durante el despegue: con flujo óptico PX4 recién fusiona en el
        aire y en tierra el error estimado es grande (sería imposible despegar).
        """
        limit = float(self.p('nav.max_position_error') or 0.0)
        error = self.position_error
        return (limit > 0.0 and math.isfinite(error) and error > limit
                and self.state != State.TAKEOFF)

    def _indoor_start_problem(self):
        """Por qué no se despega en un sitio cerrado con la fuente de posición
        de hoy ('' = se puede). En tierra puede no haber fuente todavía: el
        flujo óptico recién se fusiona al despegar, y eso no se rechaza."""
        if not self.p('nav.indoor') or self.position_flags is None:
            return ''
        if any(self.position_flags[name] for name in GPS_FLAGS):
            return ('sitio cerrado (nav.indoor): el EKF de PX4 está usando GPS, que adentro '
                    'salta y tuerce el plano. Apagarlo (EKF2_GPS_CTRL = 0) y volar con flujo '
                    'óptico o visión (docs/sensores.md §4)')
        return ''

    def _indoor_position_lost(self):
        """En vuelo en un sitio cerrado, el EKF ya no tiene visión ni flujo
        óptico (le queda sólo GPS o va a ciegas por inercia): es posición perdida.
        No cuenta en el despegue, cuando el flujo óptico recién entra."""
        if (not self.p('nav.indoor') or self.position_flags is None
                or self.state == State.TAKEOFF):
            return False
        flags = self.position_flags
        local = any(flags[name] for name in LOCAL_POSITION_FLAGS)
        return not local or flags['cs_inertial_dead_reckoning']

    def _sensor_failsafe(self, now):
        """Sin datos de obstáculos en vuelo por mucho tiempo: aterrizar en el
        lugar (como PX4-Avoidance, que tras perder la nube pasa a hover y
        después a terminación; la Collision Prevention de PX4 pasa a Hold a los
        5 s). El freno inmediato lo hace la navegación (hold_on_sensor_loss)."""
        if (not self.p('avoid.enabled') or not self._sectors_ever
                or self._sectors_fresh(now)):
            self._sensor_lost_since = None
            return False
        if self._sensor_lost_since is None:
            self._sensor_lost_since = now
        land_after = float(self.p('avoid.sensor_loss_land_after'))
        if land_after > 0.0 and now - self._sensor_lost_since > land_after:
            self._request_land(f'sin datos de obstáculos hace {now - self._sensor_lost_since:.0f} s: '
                               'aterrizando en el lugar')
            return True
        return False

    def _compute_fence(self):
        """Geocerca blanda (en este nodo; la de PX4 es aparte, GF_*): la
        referencia nunca sale de ella. Explícita en `safety.geofence` (relativa
        al despegue) o, en el mapeo, el área + `safety.geofence_margin`."""
        fence = [float(v) for v in (self.p('safety.geofence') or [])]
        margin = float(self.p('safety.geofence_margin'))
        if len(fence) == 4:
            n0, e0, n1, e1 = fence
            hn, he = self.home[0], self.home[1]
            self._fence = (hn + min(n0, n1), he + min(e0, e1), hn + max(n0, n1), he + max(e0, e1))
        elif self.mission == MissionType.MAPPING and self._map_area is not None:
            n0, e0, n1, e1 = self._map_area
            self._fence = (min(n0, n1) - margin, min(e0, e1) - margin,
                           max(n0, n1) + margin, max(e0, e1) + margin)
        elif self.mission == MissionType.ROUTE:
            self._fence = self._route_fence(self._waypoints, self.home)
        else:
            self._fence = None
        self._fence_warned = False

    def _apply_fence(self):
        if self._fence is None:
            return
        n0, e0, n1, e1 = self._fence
        n = min(max(self._carrot[0], n0), n1)
        e = min(max(self._carrot[1], e0), e1)
        if (n, e) != (self._carrot[0], self._carrot[1]):
            if not self._fence_warned:
                self._fence_warned = True
                self.log('warn', f'geocerca: la referencia ({self._carrot[0]:.1f}, '
                                 f'{self._carrot[1]:.1f}) salía del área permitida; se recorta')
            self._carrot[0], self._carrot[1] = n, e
        elif self._fence_warned and n0 + 0.5 < n < n1 - 0.5 and e0 + 0.5 < e < e1 - 0.5:
            self._fence_warned = False

    def _clamp_altitude_down(self, target_d):
        """Altura (D de NED) dentro de [min_altitude, max_altitude] sobre el despegue."""
        if self.home is None:
            return target_d
        low = self.home[2] - float(self.p('safety.min_altitude'))
        high = self.home[2] - float(self.p('safety.max_altitude'))
        return min(max(target_d, high), low)

    def _tracking_error(self):
        """Cuánto se pasó el dron por DELANTE de la referencia (en la dirección
        de avance: viene más rápido de lo pedido, p. ej. al frenar o con viento
        de cola) y la diferencia de altura. El desvío lateral no cuenta: frenar
        no lo corrige (lo corrige el control de posición) y con viento
        constante frenar cada tanto lo dejaba derivar contra la pared (con
        0.3 m + climb_speed de tolerancia: subiendo, PX4 va ~1 s atrás)."""
        pos, carrot = self.position, self._carrot
        dn, de = pos[0] - carrot[0], pos[1] - carrot[1]
        if self._avoid_dir_prev is None:
            horizontal = 0.0
        else:
            un, ue = math.cos(self._avoid_dir_prev), math.sin(self._avoid_dir_prev)
            horizontal = max(0.0, dn * un + de * ue)
        vertical = max(0.0, abs(pos[2] - carrot[2]) - 0.3 - float(self.p('climb_speed')))
        return math.hypot(horizontal, vertical)

    def _tracking_failsafe(self, now):
        """Error de seguimiento excesivo (ráfaga, controlador saturado): frenar
        un rato en vez de seguir arrastrando la referencia (KR aborta con
        0.75 m). Devuelve True mientras hay que frenar; la navegación igual
        corre la evasión antes, para que una huida de emergencia pueda actuar."""
        limit = float(self.p('nav.max_tracking_error'))
        if now < self._tracking_brake_until:
            return True
        if limit <= 0.0:
            return False
        error = self._tracking_error()
        if error > limit:
            self.log('warn', f'error de seguimiento {error:.2f} m > {limit:.2f} m: frenando '
                             f'{self.p("nav.tracking_brake_sec"):.1f} s')
            self._tracking_brake_until = now + float(self.p('nav.tracking_brake_sec'))
            self._ramp_start = self._tracking_brake_until
            return True
        return False

    def _step_arming(self, now):
        # PX4 rechaza OFFBOARD si no viene recibiendo setpoints: primero se
        # manda el flujo un segundo y recién ahí se pide el modo y el armado.
        self._carrot = list(self.position)
        self._arm_ticks += 1
        if self._arm_ticks * self._dt < 1.0:
            return
        if self.offboard and self.armed:
            self.home = self.position
            self._carrot = list(self.position)
            self._takeoff_xy = (self.position[0], self.position[1])
            if self.mission == MissionType.MAPPING:
                n0, e0, n1, e1 = [float(v) for v in self.p('map_mission.area')]
                self._map_area = (self.home[0] + n0, self.home[1] + e0,
                                  self.home[0] + n1, self.home[1] + e1)
                self._map_start = now
            self._compute_fence()
            self._enter(State.TAKEOFF, f'despegando a {self._mission_altitude():.1f} m')
            return
        if now - self._last_arm_request >= 1.0:
            self._last_arm_request = now
            self._arm_attempts += 1
            if not self.offboard:
                self._commands.append('mode_offboard')
            if not self.armed:
                self._commands.append('arm')
        if self._arm_attempts > self.p('arm_timeout'):
            self._enter(State.FAILED, 'no se pudo armar ni entrar en OFFBOARD: revisar los '
                                      'preflight checks en QGroundControl')

    def _step_takeoff(self, now):
        target_d = self._altitude_down(self._mission_altitude())
        self._move_vertical(target_d)
        self._carrot[0], self._carrot[1] = self._takeoff_xy
        self._clamp_lead()
        if abs(self.position[2] - target_d) <= 0.3:
            self._ramp_start = now
            self._mission_flow_start(now)

    def _mission_flow_start(self, now):
        # La ruta gira: es lo que le da al chequeo del ancla una vista de toda
        # la sala para comparar con el mapa. Salvo que esta misma carga del
        # mapa ya se haya confirmado en un vuelo anterior: el marco del EKF es
        # el mismo y el giro sólo demoraba (el usuario lo veía "re-escanear").
        if self.mission == MissionType.ROUTE and self._confirmed_prior == self._prior_key():
            self._route_checked = True
            self.log('info', 'mapa ya confirmado en un vuelo anterior: sin giro de 360°')
            self._next_goal(now)
            return
        if self.mission == MissionType.ROUTE or (
                self.mission == MissionType.MAPPING and self.p('map_mission.spin_at_start')):
            self._start_scan(now)
            return
        self._next_goal(now)

    def _start_scan(self, now):
        self._scan_swept = 0.0
        self._hold_anchor = (self.position[0], self.position[1])
        self._enter(State.SCAN, 'girando 360° para ver todo alrededor')

    def _step_scan(self, now):
        self._hold()
        self._move_vertical(self._altitude_down(self._mission_altitude()))
        step = float(self.p('scan.yaw_rate')) * self._dt
        self._yaw_sp = wrap_pi(self._yaw_sp + step)
        self._scan_swept += step
        if self._scan_swept < 2.0 * math.pi:
            self.message = f'barriendo {math.degrees(self._scan_swept):.0f}° de 360°'
            return
        if self.mission == MissionType.ROUTE and not self._route_checked:
            self._check_route_anchor(now)
            return
        self._next_goal(now)

    def _check_route_anchor(self, now):
        """Tras el giro: ¿lo que se ve coincide con el mapa cargado? Si no,
        aterriza en el despegue (el dron está encima). Sin datos todavía,
        sigue girando hasta `route.check_timeout`."""
        if self._route_check_since is None:
            self._route_check_since = now
        problem = self._route_anchor_problem()
        if problem is None:
            self._route_checked = True
            self._confirmed_prior = self._prior_key()
            self.log('info', f'mapa confirmado: concordancia {self.prior["agreement"]:.0%}, '
                             f'corrimiento {self.prior["offset_m"]:.2f} m / '
                             f'{self.prior["offset_yaw_deg"]:.1f}°')
            self._next_goal(now)
        elif problem == WAIT_FOR_DATA:
            if now - self._route_check_since > float(self.p('route.check_timeout')):
                self._request_land('no se pudo comparar lo que se ve con el mapa (sin datos '
                                   'del sensor): aterrizando en el despegue')
            else:
                self.message = 'comparando lo que se ve con el mapa cargado...'
        else:
            self.log('warn', f'el mapa no coincide: {problem}')
            self._request_land(f'el mapa no coincide con la sala ({problem}): ¿se despegó en '
                               'la misma marca y mirando igual? Aterrizando en el despegue')

    def _route_anchor_problem(self):
        """None = el mapa coincide; WAIT_FOR_DATA = no se sabe todavía; si no,
        el motivo. Mira el corrimiento estimado además de la concordancia: en
        una sala rectangular 1.5 m corrido todavía coincide 69 %."""
        prior = self.prior
        if not prior['loaded']:
            return 'se perdió el mapa cargado'
        agreement, offset, yaw = prior['agreement'], prior['offset_m'], prior['offset_yaw_deg']
        if not (math.isfinite(agreement) and math.isfinite(offset) and math.isfinite(yaw)):
            return WAIT_FOR_DATA
        if agreement < float(self.p('route.min_agreement')):
            return f'sólo {agreement:.0%} de lo visto cae sobre una pared del mapa'
        if offset > float(self.p('route.max_offset')):
            return f'el mapa está corrido {offset:.1f} m'
        if abs(yaw) > float(self.p('route.max_offset_yaw_deg')):
            return f'el mapa está girado {abs(yaw):.0f}°'
        return None

    def _hold(self):
        if self._hold_anchor is None:
            self._hold_anchor = (self.position[0], self.position[1])
        self._carrot[0], self._carrot[1] = self._hold_anchor
        self._clamp_lead()

    # ------------------------------------------------------------------
    # Elección del próximo objetivo
    # ------------------------------------------------------------------
    def _next_goal(self, now):
        if self.mission in (MissionType.WAYPOINTS, MissionType.ROUTE):
            what = 'waypoints' if self.mission == MissionType.WAYPOINTS else 'ruta'
            if self._wp_index >= len(self._waypoints):
                if self.p('land_at_end'):
                    self._go_home(now, f'{what} completada: volviendo')
                else:
                    self._paused_from = None
                    self._enter(State.HOLD, f'{what} completada: manteniendo posición')
                return
            n, e, alt = self._waypoints[self._wp_index]
            # Los waypoints son relativos al despegue; los puntos de una ruta
            # ya están en el marco del mapa.
            base = self.home if self.mission == MissionType.WAYPOINTS else (0.0, 0.0)
            label = 'waypoint' if self.mission == MissionType.WAYPOINTS else 'punto'
            self._set_goal(base[0] + n, base[1] + e, alt, f'{label} {self._wp_index}', now)
            return

        if self.mission == MissionType.MAPPING:
            if now - self._map_start > self.p('map_mission.max_duration'):
                self._finish_mapping(now, 'tiempo máximo de mapeo alcanzado')
                return
            if self._goal_failures >= self.p('map_mission.max_goal_failures'):
                self._finish_mapping(now, 'demasiados objetivos inalcanzables')
                return
            if self.p('map_mission.strategy') == 'lawnmower':
                if not self._lanes:
                    self._finish_mapping(now, 'barrido completo')
                    return
                n, e = self._lanes.pop(0)
                self._set_goal(n, e, self._mission_altitude(), 'carril de barrido', now)
                return
            frontier = self._pick_frontier()
            if frontier is None:
                if self.snapshot is None:
                    why = 'no llega el mapa (/map): ¿está corriendo mapper_node?'
                elif self.unreached:
                    why = (f'INCOMPLETO: {self.unreached} zona(s) sin mapear a las que no se '
                           f'pudo llegar ({self.coverage:.0%} del área)')
                else:
                    why = f'completo: no quedan zonas sin mapear ({self.coverage:.0%} del área)'
                self._finish_mapping(now, why)
                return
            self._set_goal(frontier.target[0], frontier.target[1], self._mission_altitude(),
                           'frontera', now)
            return

        self._enter(State.HOLD, 'sin misión: manteniendo posición')

    def _pick_frontier(self):
        if self.snapshot is None:
            return None
        min_cells = max(2, int(self.p('map_mission.min_frontier_length') / self.snapshot.resolution))
        # Libre = cualquier celda conocida que tienda a libre (< 50 %): con una
        # cámara, el borde de lo visto se observa una sola vez y queda en ~40 %;
        # con el umbral de 35 % esos bordes no contaban como frontera y el mapeo
        # terminaba con la habitación a medio ver (QA 9c). Las celdas del camino
        # recorrido quedan en 50 % justamente para no generar fronteras.
        frontiers = find_frontiers(self.snapshot, self._map_area, min_size=min_cells,
                                   clearance=float(self.p('plan.inflation_radius')),
                                   free_threshold=49)
        self.frontiers_open = len(frontiers)
        self.coverage = coverage(self.snapshot, self._map_area)
        choice = select_frontier(frontiers, self.position[:2], self.heading, self._blacklist)
        # Las que quedan pero ya fallaron (lista negra): "no hay a dónde ir" no
        # es lo mismo que "está todo mapeado" (antes terminaba diciendo
        # "el área quedó mapeada" con 65 % en el caso 16).
        self.unreached = sum(
            1 for f in frontiers
            if any(math.hypot(f.target[0] - b[0], f.target[1] - b[1]) < 1.5
                   for b in self._blacklist))
        if choice is None and self.unreached and not self._blacklist_retried:
            # Una segunda oportunidad: desde donde está ahora el dron y con el
            # mapa más completo, un objetivo que falló antes puede ser alcanzable.
            self._blacklist_retried = True
            self.log('info', f'reintentando {self.unreached} zona(s) que no se pudieron alcanzar')
            self._blacklist = []
            self._chosen_frontiers = []
            choice = select_frontier(frontiers, self.position[:2], self.heading, self._blacklist)
        if choice is not None:
            # Defensa contra ciclos: una frontera elegida una y otra vez en el
            # mismo lugar (porque se "cierra" y se "reabre" con cada pasada) se
            # da por inalcanzable a la tercera.
            near = [g for g in self._chosen_frontiers
                    if math.hypot(g[0] - choice.target[0], g[1] - choice.target[1]) < 1.0]
            self._chosen_frontiers.append(choice.target)
            if len(near) >= int(self.p('map_mission.max_frontier_repeats')):
                self.log('warn', f'frontera ({choice.target[0]:.1f}, {choice.target[1]:.1f}) '
                                 'elegida demasiadas veces: se descarta')
                self._blacklist.append(choice.target)
                return select_frontier(frontiers, self.position[:2], self.heading, self._blacklist)
        return choice

    def _frontier_still_open(self):
        """¿Queda algo desconocido cerca del objetivo? Con un lidar de 40 m la
        frontera muchas veces se "descubre" de lejos y no hace falta llegar."""
        snap = self.snapshot
        if snap is None or self._goal is None:
            return True
        radius = 1.0
        r0, c0 = snap.world_to_cell(self._goal[0] - radius, self._goal[1] - radius)
        r1, c1 = snap.world_to_cell(self._goal[0] + radius, self._goal[1] + radius)
        rows, cols = snap.values.shape
        if r1 < 0 or c1 < 0 or r0 >= rows or c0 >= cols:
            return True
        r0, c0 = max(0, r0), max(0, c0)
        r1, c1 = min(rows - 1, r1), min(cols - 1, c1)
        window = snap.values[r0:r1 + 1, c0:c1 + 1]
        expected = (2 * int(radius / snap.resolution) + 1) ** 2
        if window.size < expected * 0.8:
            return True   # el objetivo está en el borde de la grilla: sigue abierto
        return bool(np.any(window < 0))

    def _finish_mapping(self, now, reason):
        self.mapping_result = reason if reason.startswith(('completo', 'INCOMPLETO')) \
            else f'INCOMPLETO: {reason}'
        self.log('info', f'mapeo terminado: {reason}')
        if self.p('map_mission.save_on_finish'):
            self._commands.append('map_save')
        if self.p('map_mission.return_home'):
            self._go_home(now, f'mapeo terminado ({reason}): volviendo')
        else:
            self._paused_from = None
            self._enter(State.HOLD, f'mapeo terminado ({reason}): manteniendo posición')

    def _on_goal_reached(self, now):
        self.goals_reached += 1
        if self.state == State.RETURN:
            self._request_land('sobre el punto de despegue: aterrizando')
            return
        if self.mission in (MissionType.WAYPOINTS, MissionType.ROUTE):
            hold = float(self.p('waypoint_hold') or 0.0)
            if hold > 0.0 and self._wp_hold_until is None:
                # Quieto sobre el waypoint; _step_navigation vuelve acá al vencer.
                self._wp_hold_until = now + hold
                self._hold_anchor = None
                self.log('info', f'waypoint {self._wp_index}: quieto {hold:.0f} s')
            if self._wp_hold_until is not None and now < self._wp_hold_until:
                self._hold()
                return
            self._wp_hold_until = None
            self._hold_anchor = None
            self._wp_index += 1
            self._next_goal(now)
            return
        if self.p('map_mission.spin_at_goals'):
            self._start_scan(now)
        else:
            self._next_goal(now)

    def _on_goal_failed(self, now, reason):
        self.log('warn', f'objetivo {self._goal_kind} abandonado: {reason}')
        if self.state == State.RETURN:
            if self.p('avoid.on_return_failure') == 'land':
                # Antes quedaba en HOLD hasta que PX4 cortara por batería.
                self._request_land(f'no se pudo volver al despegue ({reason}): aterrizando '
                                   'en el lugar')
                return
            self._paused_from = None
            self._enter(State.HOLD, f'no se pudo volver al despegue ({reason}): en espera')
            return
        if self.mission == MissionType.MAPPING:
            self._goal_failures += 1
            self._blacklist.append((self._goal[0], self._goal[1]))
            self._next_goal(now)
            return
        policy = self.p('avoid.on_failure')
        if policy == 'skip':
            self._wp_index += 1
            self._next_goal(now)
        elif policy == 'return':
            self._go_home(now, f'waypoint inalcanzable ({reason}): volviendo')
        else:
            self._paused_from = None
            self._enter(State.HOLD, f'waypoint inalcanzable ({reason}): en espera')

    # ------------------------------------------------------------------
    # Navegación
    # ------------------------------------------------------------------
    def planning_request(self, now):
        """Datos para que el planificador corra afuera (otro hilo / el simulador)."""
        if (not self.p('nav.use_planner') or self.state not in MOVING_STATES
                or self._goal is None or self.snapshot is None or self.position is None
                or self._plan_pending):
            return None
        if self._path is not None and self._path_goal_id == self._goal_id and \
                now - self._last_plan_time < self.p('nav.replan_period'):
            return None
        # Tras un fallo también se espera replan_period: antes se reintentaba en
        # cada ciclo y plan.max_failures se agotaba en 0.15 s, con un mapa que
        # todavía no había cambiado (QA, puertas).
        if self._path is None and self._plan_failures > 0 and \
                now - self._last_plan_time < self.p('nav.replan_period'):
            return None
        self._plan_pending = True
        return {'id': self._goal_id, 'snapshot': self.snapshot,
                'start': (self.position[0], self.position[1]),
                'goal': (self._goal[0], self._goal[1])}

    def planning_result(self, request_id, result, now):
        self._plan_pending = False
        self._last_plan_time = now
        if request_id != self._goal_id:
            return
        if result.ok:
            # Histéresis: el despeje medido en cada replanificación varía unos
            # centímetros y el modo se prendía y apagaba frente a la puerta.
            if getattr(result, 'narrow', False):
                self._narrow_until = now + float(self.p('plan.narrow_hold'))
            self._set_narrow(now < self._narrow_until)
            self._path = result.path
            self._path_goal_id = request_id
            self._plan_failures = 0
            self._plan_reason = result.reason
            # El objetivo caía dentro de la zona inflada de un obstáculo: A* lo
            # corrió a la celda libre más cercana. Llegar ahí cuenta como llegar.
            self._goal_reachable = (tuple(result.path[-1]) if result.goal_adjusted else None)
        else:
            self._plan_failures += 1
            self._plan_reason = result.reason
            self._path = None
            self.log('warn', f'A* sin camino a {self._goal_kind}: {result.reason} '
                             f'({self._plan_failures}/{self.p("plan.max_failures")})')
            if self._plan_failures >= self.p('plan.max_failures') and self.state in MOVING_STATES:
                self._on_goal_failed(now, f'planificador: {result.reason}')

    def _set_narrow(self, narrow):
        """Entra o sale del modo de paso angosto: el A* sólo encontró camino con
        el margen mínimo (una puerta de 1.5 m para un dron de 0.9 m). En ese
        tramo la evasión usa el margen y la distancia de huida angostos, y la
        velocidad se limita a `plan.narrow_speed`. Sin esto el VFH ve la puerta
        tapada (radio + margen normal = 0.8 m por lado) y el dron no cruza."""
        if narrow == self._narrow:
            return
        self._narrow = narrow
        cfg = self.avoider.cfg
        if narrow:
            cfg.safety_margin = float(self.p('avoid.narrow_safety_margin'))
            cfg.emergency_distance = float(self.p('avoid.narrow_emergency_distance'))
            cfg.corridor_mode = True
            self.log('info', 'paso angosto: márgenes mínimos y velocidad reducida')
        else:
            cfg.safety_margin = float(self.p('avoid.safety_margin'))
            cfg.emergency_distance = float(self.p('avoid.emergency_distance'))
            cfg.corridor_mode = False
            self.log('info', 'fin del paso angosto: márgenes normales')

    def _made_progress(self, pos, straight):
        """True si el dron se acercó `nav.stuck_progress` m al objetivo, medido
        en línea recta O por el camino del A* (lo mejor de cada uno se guarda
        aparte). Sólo la línea recta: rodear una pared para entrar por una
        puerta parecía "no avanzar" (Gazebo, vuelta al despegue). Sólo el
        camino: cuando el A* descubre una U y alarga el camino, parecía un
        retroceso (QA 9e)."""
        step = self.p('nav.stuck_progress')
        progress = False
        if straight < self._progress_best - step:
            self._progress_best = straight
            progress = True
        if self._path and self._path_goal_id == self._goal_id:
            along = path_remaining_length(self._path, pos[:2])
            if along < self._progress_best_path - step:
                self._progress_best_path = along
                progress = True
        return progress

    def _step_navigation(self, now):
        goal = self._goal
        pos = self.position
        self._move_vertical(goal[2])
        dist = distance_2d(pos, goal)

        reach = self._goal_reachable
        if abs(pos[2] - goal[2]) <= 0.6 and (
                dist <= self.p('acceptance_radius')
                or (reach is not None and distance_2d(pos, reach) <= self.p('acceptance_radius'))):
            self._on_goal_reached(now)
            return

        # Progreso: un objetivo al que no nos acercamos en un buen rato no es alcanzable.
        if self._made_progress(pos, dist):
            self._progress_time = now
        elif now - self._progress_time > self.p('nav.stuck_timeout'):
            self._on_goal_failed(now, f'sin progreso en {self.p("nav.stuck_timeout"):.0f} s')
            return
        if self.mission == MissionType.MAPPING and self.state != State.RETURN:
            if now - self._goal_started > self.p('map_mission.goal_timeout'):
                self._on_goal_failed(now, 'tiempo por objetivo agotado')
                return
            if now - self._last_frontier_check >= 1.0:
                self._last_frontier_check = now
                if self._map_area is not None and self.snapshot is not None:
                    self.coverage = coverage(self.snapshot, self._map_area)
                if (self.p('map_mission.strategy') == 'frontier'
                        and not self._frontier_still_open()):
                    self.goals_reached += 1
                    self._next_goal(now)
                    return

        tracking_brake = self._tracking_failsafe(now)

        target = (goal[0], goal[1])
        if self._path is not None and self._path_goal_id == self._goal_id:
            look = path_lookahead(self._path, pos[:2], self.p('nav.path_lookahead'))
            if look is not None:
                target = look
        desired = bearing_between(pos, target)
        direction, scale = desired, 1.0
        self._avoid_active = False
        self._avoid_reason = ''
        cruise = self._ramped_speed(now)
        cap = math.inf
        self._fov_scale = 1.0

        if self.p('avoid.enabled'):
            if self._sectors_fresh(now):
                self._sensor_loss_warned = False
                age = self._sectors_age(now)
                # Para decidir hasta dónde mirar: la velocidad real o la pedida,
                # la mayor (con viento de cola o zanahoria adelantada, la real
                # supera a la pedida).
                speed_ref = max(math.hypot(self.velocity[0], self.velocity[1]), cruise)
                seen = self._seen_mask(now)
                cmd = self.avoider.update(self._sectors, desired, dist, self.heading,
                                          speed=speed_ref, data_age=age,
                                          sensor_range=self._sectors_range,
                                          live_ranges=self._sectors_live, seen=seen)
                self._nearest, self._nearest_bearing = cmd.nearest, cmd.nearest_bearing
                direction, scale, hold = self._apply_avoidance(cmd, desired, now)
                if hold:
                    self._freeze()
                    if cmd.unseen:
                        # Con un sensor de campo limitado lo libre puede estar
                        # fuera de la vista: girar en el lugar hacia el objetivo
                        # (y más allá) hasta verlo, en vez de esperar quieto.
                        self._update_yaw(wrap_pi(self._yaw_sp + math.pi / 2.0), goal, 0.0,
                                         force=True)
                    return
                if cmd.emergency:
                    # Alejarse a velocidad fija (no una fracción del crucero: con
                    # una ráfaga empujando hacia la pared, 0.25·crucero no alcanza).
                    cap = cmd.max_speed
                    scale = cmd.max_speed / max(cruise, 1e-3)
                else:
                    # Tope físico en la dirección que de verdad se va a seguir
                    # (durante el debounce puede no ser la que propuso el VFH).
                    if cmd.creep and direction == cmd.direction:
                        # Paso lento entre obstáculos: el tope ya viene calculado
                        # con radio + margen; con `stop_distance` (1.3 m) daría 0.
                        self._ahead, cap = cmd.ahead, cmd.max_speed
                    else:
                        self._ahead, cap = self.avoider.limit_for(
                            self._sectors, direction, age, self._sectors_range)
                    self._fov_scale = self._fov_factor(seen, direction)
                    if self._fov_scale < 1.0:
                        cap = min(cap, cruise * self._fov_scale)
                        if self._fov_scale <= 0.0:
                            self._avoid_active = True
                            self._avoid_reason = 'girando para mirar hacia donde va antes de avanzar'
            elif self._sectors_ever and self.p('avoid.hold_on_sensor_loss'):
                if not self._sensor_loss_warned:
                    self.log('warn', 'se cortaron los datos de obstáculos: frenando en el lugar')
                    self._sensor_loss_warned = True
                self._avoid_active = True
                self._avoid_reason = 'sin datos de obstáculos'
                self.message = self._avoid_reason
                self._freeze()
                return

        if tracking_brake and not (self._emergency_since is not None and self._avoid_active):
            # Frenar (la huida de emergencia, si hay, tiene prioridad).
            self._freeze()
            self._avoid_active = True
            self._avoid_reason = 'error de seguimiento: frenando'
            self.message = self._avoid_reason
            return
        speed = min(cruise * scale, cap)
        if self._narrow:
            speed = min(speed, float(self.p('plan.narrow_speed')))
        self._speed_cap = cap
        if (self._avoid_dir_prev is not None
                and angle_diff(direction, self._avoid_dir_prev) > math.radians(25)):
            # Cambio brusco de dirección: la zanahoria vieja quedó apuntando
            # hacia donde ya no hay que ir. Se re-ancla en el dron.
            self._carrot[0], self._carrot[1] = pos[0], pos[1]
        self._avoid_dir_prev = direction
        stop_at = target if (direction == desired and target == (goal[0], goal[1])) else None
        self._advance_carrot(direction, speed, stop_at)
        if self.p('nav.velocity_feedforward'):
            self.velocity_setpoint = (math.cos(direction) * speed, math.sin(direction) * speed)
        self._update_yaw(direction, goal, speed, force=self._fov_scale < 1.0)

        if self._avoid_active and self.state == State.NAVIGATE:
            self._enter(State.AVOID, self._avoid_reason)
        elif not self._avoid_active and self.state == State.AVOID:
            self._enter(State.NAVIGATE, f'rumbo a {self._goal_kind}')
        elif self._avoid_active:
            self.message = self._avoid_reason

    def _apply_avoidance(self, cmd, desired, now):
        """Debounce de las decisiones de la evasión. Devuelve (dirección, escala, frenar).

        Como en el repo de referencia, ninguna decisión se toma con una sola
        lectura: el simulador (y un lidar real con polvo) puede dar un dato
        espurio que se despeja solo en décimas de segundo.
        """
        if cmd.emergency:
            if self._emergency_since is None:
                self._emergency_since = now
            if now - self._emergency_since >= self.p('avoid.emergency_hold'):
                self._avoid_active = True
                self._avoid_reason = cmd.reason
                if cmd.direction is None:
                    # Ninguna salida vista: frenar en el lugar (no retroceder a ciegas).
                    return desired, 0.0, True
                return cmd.direction, cmd.speed_scale, False
            return desired, 0.0, True
        self._emergency_since = None

        if cmd.blocked:
            if self._blocked_since is None:
                self._blocked_since = now
                self._path = None    # forzar replanificación
                self._last_plan_time = -math.inf
            self._avoid_active = True
            self._avoid_reason = cmd.reason
            if now - self._blocked_since > self.p('avoid.blocked_timeout'):
                self._blocked_since = None
                self._on_goal_failed(now, 'rodeado de obstáculos')
            return desired, 0.0, True
        self._blocked_since = None

        if cmd.deviated:
            if self._deviate_since is None:
                self._deviate_since = now
            if now - self._deviate_since >= self.p('avoid.trigger_hold'):
                self._avoid_active = True
                self._avoid_reason = cmd.reason
                return cmd.direction, cmd.speed_scale, False
            # Dentro de la ventana de confirmación: no se avanza a ciegas hacia
            # el obstáculo, pero tampoco se desvía todavía.
            return desired, min(cmd.speed_scale, 0.3), False
        self._deviate_since = None
        return cmd.direction, cmd.speed_scale, False

    def _ramped_speed(self, now):
        """`cruise_speed`, en rampa si recién se arranca desde quieto.

        Un escalón de velocidad obliga a PX4 a cabecear fuerte, y eso apunta los
        sensores fijos al cuerpo hacia el piso: el dron "ve" una pared que no
        existe (lección del repo de referencia).
        """
        cruise = float(self.p('cruise_speed'))
        ramp = float(self.p('nav.accel_ramp_sec'))
        if self._ramp_start is None or ramp <= 0.0:
            return cruise
        elapsed = now - self._ramp_start
        if elapsed >= ramp:
            self._ramp_start = None
            return cruise
        low = min(0.3, cruise)
        return low + (cruise - low) * elapsed / ramp

    def _update_yaw(self, direction, goal, speed, force=False):
        """`force`: mirar hacia el avance aunque esté quieto (el sensor de campo
        limitado no ve hacia donde hay que ir: primero girar)."""
        mode = self.p('nav.yaw_mode')
        if mode == 'fixed' and not force:
            return
        if mode == 'goal' and not force:
            desired = bearing_between(self.position, goal)
        else:
            if speed < 0.2 and not force:
                return
            desired = direction
        max_step = float(self.p('nav.max_yaw_rate')) * self._dt
        delta = wrap_pi(desired - self._yaw_sp)
        self._yaw_sp = wrap_pi(self._yaw_sp + max(-max_step, min(max_step, delta)))

    # ------------------------------------------------------------------
    # Zanahoria
    # ------------------------------------------------------------------
    def _advance_carrot(self, direction, speed, stop_at=None):
        self._freeze_anchor = None
        step = speed * self._dt
        if stop_at is not None:
            remaining = distance_2d(self._carrot, stop_at)
            if remaining <= step:
                self._carrot[0], self._carrot[1] = stop_at
                self._limit_along_lead(direction, speed)
                self._clamp_lead()
                return
        self._carrot[0] += math.cos(direction) * step
        self._carrot[1] += math.sin(direction) * step
        self._limit_along_lead(direction, speed)
        self._clamp_lead()
        self._apply_fence()

    def _limit_along_lead(self, direction, speed):
        """La zanahoria no se adelanta más que `v·lead_time` EN LA DIRECCIÓN DE
        AVANCE: el control de posición de PX4 suma ~MPC_XY_P·(distancia a la
        zanahoria) a la velocidad, así que una zanahoria lejos con la velocidad
        ya recortada por el frenado seguiría empujando hacia el obstáculo. La
        componente lateral no se recorta (hasta `max_lead`): es la que le da al
        control autoridad para corregir una deriva por viento."""
        lead = speed * float(self.p('nav.lead_time'))
        un, ue = math.cos(direction), math.sin(direction)
        along = (self._carrot[0] - self.position[0]) * un + (self._carrot[1] - self.position[1]) * ue
        if along > lead:
            self._carrot[0] -= (along - lead) * un
            self._carrot[1] -= (along - lead) * ue

    def _freeze(self):
        """Frenar y sostener la posición donde se empezó a frenar (no la que el
        dron tenga en cada ciclo: con viento, seguir al dron dejaría el control
        sin error de posición y la deriva lo llevaría contra la pared)."""
        if self._freeze_anchor is None:
            self._freeze_anchor = (self.position[0], self.position[1])
        self._carrot[0], self._carrot[1] = self._freeze_anchor
        self._clamp_lead()
        self._avoid_dir_prev = None

    def _move_vertical(self, target_d):
        target_d = self._clamp_altitude_down(target_d)
        delta = target_d - self._carrot[2]
        step = float(self.p('climb_speed')) * self._dt
        self._carrot[2] += math.copysign(min(abs(delta), step), delta)

    def _clamp_lead(self, max_lead=None):
        if max_lead is None:
            max_lead = float(self.p('max_lead'))
        dn = self._carrot[0] - self.position[0]
        de = self._carrot[1] - self.position[1]
        lead = math.hypot(dn, de)
        if lead > max_lead:
            scale = max_lead / lead
            self._carrot[0] = self.position[0] + dn * scale
            self._carrot[1] = self.position[1] + de * scale

    # ------------------------------------------------------------------
    # Estado para publicar
    # ------------------------------------------------------------------
    def status(self):
        pos = self.position
        out = {
            'state': int(self.state),
            'state_name': self.state.name,
            'mission_type': int(self.mission),
            'message': self.message,
            'waypoint_index': self._wp_index,
            'waypoint_count': len(self._waypoints),
            'goal_kind': self._goal_kind,
            'distance_to_goal': float('nan'),
            'distance_to_home': float('nan'),
            'distance_traveled': self._distance_traveled,
            'tracking_error': float('nan'),
            'altitude': float('nan'),
            'ground_speed': math.hypot(self.velocity[0], self.velocity[1]),
            'avoiding': self._avoid_active,
            'avoid_reason': self._avoid_reason,
            'obstacle_distance': self._nearest if math.isfinite(self._nearest) else float('nan'),
            'obstacle_bearing': self._nearest_bearing,
            'path_points': len(self._path) if self._path else 0,
            'plan_status': self._plan_reason,
            'coverage': self.coverage,
            'frontiers': self.frontiers_open,
            'unreached': self.unreached,
            'mapping_result': self.mapping_result,
            'goals_reached': self.goals_reached,
            'walls_flat': self.walls_summary[0],
            'walls_irregular': self.walls_summary[1],
            'obstacles': self.walls_summary[2],
        }
        if pos is not None and self._goal is not None:
            out['distance_to_goal'] = distance_2d(pos, self._goal)
        if pos is not None and self.home is not None:
            out['distance_to_home'] = math.dist(pos, self.home)
            out['altitude'] = self.home[2] - pos[2]
        if pos is not None and self._carrot is not None:
            out['tracking_error'] = math.dist(pos, self._carrot)
        return out
