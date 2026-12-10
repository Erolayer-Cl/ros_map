"""Pruebas físicas por etapas (`./sala.sh hitl <etapa>`).

Idea: el primer vuelo real no es "mapear la sala". Se avanza de a un paso, y
cada paso prueba UNA cosa nueva con el menor riesgo posible:

    banco      dron sin hélices en la mesa: enlace, sensores, panel, grabación
    a_mano     sin hélices, se camina con el dron en la mano: ¿el mapa sale bien?
    manual     con hélices, vuela el piloto con la radio: posición y mapa en vuelo
    hover      despega solo a 1 m, se queda 20 s quieto y aterriza
    obstaculo  avanza 4 m despacio hacia una caja: ¿frena y la esquiva?
    sala       la misión completa, con área chica y velocidad baja

Este módulo es Python puro (sin ROS) y tiene tres partes:
  1. STAGES: la tabla de etapas (qué se lanza y qué límites tiene la misión).
  2. evaluate(): decide si las mediciones previas alcanzan para la etapa.
  3. Registro de aprobadas: qué etapas ya salieron bien en este dron.

    python3 -m uav_mission.hitl --lista
    python3 -m uav_mission.hitl --etapa hover --params      # parámetros de la misión
    python3 -m uav_mission.hitl --etapa hover --evaluar chequeo.json
"""
import argparse
import json
import os
import sys
import time

# ---------------------------------------------------------------------------
# 1. Etapas
# ---------------------------------------------------------------------------
# Cada etapa dice:
#   descripcion   lo que se prueba (sale en la consola y en el panel)
#   helices       si se vuela con hélices puestas
#   mision        si se lanza mission_node. Sin misión nadie manda setpoints a
#                 PX4: el dron sólo hace lo que hace el piloto con la radio.
#   vuela_solo    si la misión puede despegar (hace falta posición buena)
#   parametros    lo que la etapa le impone a mission_node (encima de sala.yaml)
#   ok_si         lo que el operador tiene que ver para darla por aprobada
STAGES = {
    'banco': {
        'descripcion': 'Dron en la mesa SIN hélices: enlace con PX4, sensores, panel y grabación.',
        'helices': False,
        'mision': False,
        'vuela_solo': False,
        'parametros': {},
        'ok_si': [
            'El panel muestra posición, batería y la nube del sensor.',
            'Al mover la mano frente a la cámara aparece un obstáculo en el panel.',
            'Con la radio se arma y desarma (sin hélices) y el panel lo muestra.',
        ],
    },
    'a_mano': {
        'descripcion': 'SIN hélices, caminar con el dron en la mano por la sala a ~1.5 m de altura.',
        'helices': False,
        'mision': False,
        'vuela_solo': False,
        'parametros': {},
        'ok_si': [
            'El rastro del panel sigue el camino que hiciste (sin saltos ni deriva de más de 0.3 m).',
            'Las paredes salen donde están y derechas (no espejadas ni giradas).',
        ],
    },
    'manual': {
        'descripcion': 'CON hélices, vuela el piloto con la radio (modo Position). La misión no se lanza.',
        'helices': True,
        'mision': False,
        'vuela_solo': False,
        'parametros': {},
        'ok_si': [
            'En Position el dron se queda quieto sin tocar los sticks (deriva < 0.3 m).',
            'El mapa en vuelo es tan bueno como el de la etapa a_mano.',
        ],
    },
    'hover': {
        'descripcion': 'Despega solo a 1 m, se queda 20 s quieto y aterriza.',
        'helices': True,
        'mision': True,
        'vuela_solo': True,
        'parametros': {
            'waypoints': [0.0, 0.0, 1.0],
            'takeoff_altitude': 1.0,
            'waypoint_hold': 20.0,
            'allowed_missions': 'waypoints',
            'cruise_speed': 0.3,
            'safety.geofence': [-2.0, -2.0, 2.0, 2.0],
            'safety.max_altitude': 1.8,
        },
        'ok_si': [
            'Despega, se queda en ±0.3 m durante 20 s y aterriza donde despegó.',
            'Al pasar la radio a Position el piloto recupera el control al instante.',
        ],
    },
    'obstaculo': {
        'descripcion': 'Avanza 4 m a 0.5 m/s hacia una caja puesta a ~3 m: tiene que frenar o rodearla.',
        'helices': True,
        'mision': True,
        'vuela_solo': True,
        'parametros': {
            'waypoints': [4.0, 0.0, 1.0],
            'takeoff_altitude': 1.0,
            'allowed_missions': 'waypoints',
            'cruise_speed': 0.5,
            'safety.geofence': [-2.0, -2.5, 6.0, 2.5],
            'safety.max_altitude': 1.8,
        },
        'ok_si': [
            'Frena antes de la caja (despeje > radio_dron + margen) y la rodea o se queda quieto.',
            'Nunca se acerca a menos de 0.5 m de la caja.',
        ],
    },
    'sala': {
        'descripcion': 'Misión de mapeo completa, con velocidad baja y tiempo corto.',
        'helices': True,
        'mision': True,
        'vuela_solo': True,
        'parametros': {
            'allowed_missions': 'mapeo',
            'cruise_speed': 0.5,
            'map_mission.max_duration': 300.0,
        },
        'ok_si': [
            'Explora sin acercarse a las paredes más de lo configurado.',
            'Vuelve al despegue, aterriza y el plano guardado se parece a la sala.',
        ],
    },
}

# El orden importa: una etapa no se hace sin haber aprobado la anterior.
ORDER = ('banco', 'a_mano', 'manual', 'hover', 'obstaculo', 'sala')


def mission_overrides(stage, sala_params):
    """Parámetros de mission_node para la etapa: los de sala.yaml + los de la etapa.

    La etapa gana: aunque sala.yaml diga velocidad 1.5, en `hover` se vuela a 0.3.
    En `sala` la velocidad es la MENOR entre la de sala.yaml y la de la etapa.
    """
    out = dict(sala_params)
    for key, value in STAGES[stage]['parametros'].items():
        if key in KEEP_SMALLER and key in out:
            value = min(float(out[key]), float(value))
        out[key] = value
    return out


# Límites en los que la etapa nunca puede subir lo que puso el usuario.
KEEP_SMALLER = ('cruise_speed', 'map_mission.max_duration')


# ---------------------------------------------------------------------------
# 2. Chequeos previos
# ---------------------------------------------------------------------------
# hitl_check_node mide unos segundos y escribe un JSON con estas claves (None =
# no llegó el dato). evaluate() lo compara con estos umbrales.
MIN_POSITION_HZ = 30.0      # PX4 manda la posición a ~50 Hz por serie a 921600
MIN_STATUS_HZ = 1.0
MIN_RANGE_HZ = 10.0         # el TF-Luna da 100 Hz; menos = cable o driver con problemas
MIN_CLOUD_HZ = 3.0          # el mapper necesita nubes seguidas para la evasión
MAX_CLOUD_AGE = 0.6         # s entre la captura y la llegada (avoid.sensor_timeout + margen)
MAX_TIMESYNC_RTT_MS = 20.0  # ida y vuelta Jetson <-> Pixhawk
MIN_BATTERY = 0.50          # fracción: con menos no se empieza una prueba
MAX_CPU_TEMP = 80.0         # °C de la Jetson
MIN_FREE_DISK_GB = 2.0      # para la grabación (~0.5 GB por minuto con imágenes)

# Fuentes de posición (texto de dashboard_core.position_source) aceptables
# para que la misión vuele sola en interiores.
GOOD_POSITION_LEVEL = 'ok'

OK, WARN, FAIL = 'ok', 'aviso', 'falla'


def evaluate(stage, m, simulated=False):
    """Compara las mediciones `m` (dict del JSON) con lo que pide la etapa.

    Devuelve una lista de (nivel, texto). Con una sola FAIL no se arranca. Un
    AVISO deja seguir: en etapas sin vuelo autónomo muchas cosas son avisos.
    `simulated`: ensayo contra PX4 SITL, donde no hay radio (sólo avisa).
    """
    info = STAGES[stage]
    flying = info['helices']
    autonomous = info['vuela_solo']
    # Lo que en una etapa de vuelo frena todo, en el banco sólo avisa.
    serious = FAIL if flying else WARN
    out = []

    def check(condition, ok_text, bad_text, level=FAIL):
        out.append((OK, ok_text) if condition else (level, bad_text))

    # --- enlace con PX4 ---
    hz = m.get('position_hz')
    check(hz is not None and hz >= MIN_POSITION_HZ,
          f'posición de PX4 a {hz:.0f} Hz' if hz else 'posición de PX4',
          f'posición de PX4 a {hz or 0:.0f} Hz (mínimo {MIN_POSITION_HZ:.0f}): '
          'revisar cable a TELEM2 y SER_TEL2_BAUD 921600')
    check((m.get('status_hz') or 0) >= MIN_STATUS_HZ,
          'estado de PX4 llega', 'no llega vehicle_status: ¿agente uXRCE-DDS corriendo?')
    rtt = m.get('timesync_rtt_ms')
    if rtt is not None:
        check(rtt <= MAX_TIMESYNC_RTT_MS, f'sincronía de reloj ({rtt:.0f} ms ida y vuelta)',
              f'sincronía de reloj lenta ({rtt:.0f} ms): enlace serie cargado', WARN)

    # --- posición: la misión necesita una buena para volar sola ---
    source, level = m.get('position_source'), m.get('position_level')
    if level == GOOD_POSITION_LEVEL:
        out.append((OK, source))
    elif autonomous and _waiting_for_takeoff(m):
        # Con flujo óptico PX4 recién fusiona al despegar: en tierra no hay
        # fuente todavía y eso es normal. Si en el aire no aparece, la misión
        # frena y aterriza sola (nav.pose_loss_land_after).
        out.append((WARN, f'{source}: con flujo óptico se confirma al despegar '
                          '(mirar el panel en el primer metro)'))
    elif autonomous:
        out.append((FAIL, f'{source or "posición: ninguna"}. Sin posición buena no se vuela '
                          'solo (flujo óptico o visión; docs/sensores.md §4)'))
    else:
        out.append((WARN, f'{source or "posición: ninguna"} (en esta etapa sólo se registra)'))

    # --- radio de mano: siempre que haya hélices ---
    rc = m.get('rc_ok')
    check(bool(rc), 'radio conectada', 'no hay radio (RC): el piloto tiene que poder tomar el control',
          WARN if simulated else serious)

    # --- batería ---
    bat = m.get('battery_remaining')
    if bat is None:
        check(False, '', 'no llega el estado de la batería', serious)
    else:
        check(bat >= MIN_BATTERY, f'batería {bat:.0%} ({m.get("battery_voltage") or 0:.1f} V)',
              f'batería {bat:.0%}: cargar antes de probar (mínimo {MIN_BATTERY:.0%})', serious)

    # --- sensor frontal (lo que ve las paredes) ---
    cloud_hz, cloud_age = m.get('cloud_hz'), m.get('cloud_age')
    check(cloud_hz is not None and cloud_hz >= MIN_CLOUD_HZ,
          f'nube del sensor a {cloud_hz or 0:.1f} Hz',
          f'nube del sensor a {cloud_hz or 0:.1f} Hz (mínimo {MIN_CLOUD_HZ:.0f}): '
          '¿driver de la cámara y cálculo de profundidad corriendo?')
    if cloud_age is not None:
        check(cloud_age <= MAX_CLOUD_AGE, f'nube con {cloud_age:.2f} s de retraso',
              f'nube con {cloud_age:.2f} s de retraso (máximo {MAX_CLOUD_AGE}): '
              'reloj de la Jetson o cálculo lento (nvpmodel -m 0)', serious)

    # --- telémetro frontal: con la estéreo es lo que ve las paredes lisas ---
    if m.get('range_topic'):
        range_hz = m.get('range_hz') or 0.0
        check(range_hz >= MIN_RANGE_HZ, f'telémetro a {range_hz:.0f} Hz',
              f'telémetro ({m["range_topic"]}) a {range_hz:.0f} Hz (mínimo {MIN_RANGE_HZ:.0f}): '
              'sin él la estéreo no ve paredes lisas', FAIL if autonomous else WARN)

    # --- la Jetson ---
    temp = m.get('cpu_temp_c')
    if temp is not None:
        check(temp <= MAX_CPU_TEMP, f'Jetson a {temp:.0f} °C',
              f'Jetson a {temp:.0f} °C: ventilación', WARN)
    disk = m.get('free_disk_gb')
    if disk is not None:
        check(disk >= MIN_FREE_DISK_GB, f'{disk:.0f} GB libres para grabar',
              f'sólo {disk:.1f} GB libres: la grabación se va a cortar', FAIL)
    return out


def _waiting_for_takeoff(m):
    """En tierra, sin GPS y sin fuente aún: el caso normal del flujo óptico."""
    source = m.get('position_source') or ''
    return m.get('in_air') is False and 'GPS' not in source and m.get('position_level') == 'warn'


def sensor_topics(mapper_config_path):
    """Tópicos de sensores de un perfil del mapper: nubes, scans y telémetros.

    Devuelve {'cloud': [...], 'scan': [...], 'range': [...]} ([] si falta).
    """
    import yaml
    try:
        with open(mapper_config_path, encoding='utf-8') as f:
            params = (yaml.safe_load(f) or {})['/**']['ros__parameters']
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        params = {}
    out = {}
    for kind in ('cloud', 'scan', 'range'):
        section = params.get(kind) if isinstance(params, dict) else None
        topics = section.get('topics') if isinstance(section, dict) else None
        out[kind] = [str(t) for t in (topics or []) if t]
    return out


def range_topic(profiles):
    """Primer telémetro (`range.topics`) de los perfiles separados por coma, o ''."""
    for path in profiles.split(','):
        found = sensor_topics(path)['range']
        if found:
            return found[0]
    return ''


def cloud_topic(mapper_config_path):
    """Primer tópico de nube del perfil, o '' (lo que mide hitl_check_node)."""
    clouds = sensor_topics(mapper_config_path)['cloud']
    return clouds[0] if clouds else ''


# Qué se graba en cada prueba. Las ENTRADAS del mapper se reproducen con
# `./sala.sh repetir`; las SALIDAS sólo se guardan para comparar (si se
# reprodujeran, pisarían lo que calcula el mapper nuevo).
PX4_INPUTS = (
    '/fmu/out/vehicle_local_position_v1',
    '/fmu/out/vehicle_attitude',
)
PX4_CONTEXT = (
    '/fmu/out/vehicle_status_v1',
    '/fmu/out/estimator_status_flags',
    '/fmu/out/battery_status_v1',
    '/fmu/out/manual_control_setpoint',
    '/fmu/out/timesync_status',
    '/fmu/in/trajectory_setpoint',
    '/fmu/in/vehicle_command',
    '/fmu/in/offboard_control_mode',
)
STACK_OUTPUTS = (
    '/map', '/walls', '/obstacles/sectors', '/mission/status', '/mission/path',
    '/rosout',
)


def replay_topics(profiles, simulated=False):
    """Lo que `./sala.sh repetir` le vuelve a dar al mapper.

    `profiles`: archivos del perfil del mapper, separados por coma (el perfil
    y sus agregados, p. ej. el del TF-Luna). En un ensayo con Gazebo también
    `/clock`: los datos vienen con el reloj simulado, no con el de la grabación.
    """
    topics = list(PX4_INPUTS)
    for path in profiles.split(','):
        sensors = sensor_topics(path)
        topics += sensors['cloud'] + sensors['scan'] + sensors['range']
    if simulated:
        topics.append('/clock')
    return list(dict.fromkeys(topics))      # sin repetidos, en orden


def record_topics(profiles, simulated=False):
    """Todo lo que graba `./sala.sh hitl`: entradas + contexto + salidas."""
    return replay_topics(profiles, simulated) + list(PX4_CONTEXT) + list(STACK_OUTPUTS)


def can_start(results):
    """True si ningún chequeo es FAIL."""
    return all(level != FAIL for level, _ in results)


# ---------------------------------------------------------------------------
# 3. Registro de etapas aprobadas
# ---------------------------------------------------------------------------
# Un JSON en la carpeta de pruebas: {"banco": {"fecha": ..., "carpeta": ...}}.
# Sirve para avisar si alguien se saltea una etapa; no lo impide (puede haber
# una razón), pero tiene que escribirlo.
DEFAULT_TESTS_DIR = os.path.expanduser('~/ros_map_pruebas')
APPROVALS_FILE = 'aprobadas.json'


def load_approvals(tests_dir=DEFAULT_TESTS_DIR):
    path = os.path.join(tests_dir, APPROVALS_FILE)
    try:
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_approval(stage, folder, tests_dir=DEFAULT_TESTS_DIR, note=''):
    data = load_approvals(tests_dir)
    data[stage] = {'fecha': time.strftime('%Y-%m-%d %H:%M'), 'carpeta': folder, 'nota': note}
    os.makedirs(tests_dir, exist_ok=True)
    with open(os.path.join(tests_dir, APPROVALS_FILE), 'w', encoding='utf-8') as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


def missing_before(stage, approvals):
    """Etapas anteriores a `stage` que todavía no se aprobaron."""
    previous = ORDER[:ORDER.index(stage)]
    return [s for s in previous if s not in approvals]


# ---------------------------------------------------------------------------
# Línea de comandos (la usa sala.sh)
# ---------------------------------------------------------------------------
ICONS = {OK: '✅', WARN: '⚠️ ', FAIL: '❌'}


def _print_stage(stage):
    info = STAGES[stage]
    print(f'Etapa {stage}: {info["descripcion"]}')
    print('  Hélices: ' + ('SÍ' if info['helices'] else 'NO (sacarlas)'))
    print('  Se aprueba si:')
    for line in info['ok_si']:
        print(f'    - {line}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--lista', action='store_true', help='etapas en orden')
    ap.add_argument('--etapa', choices=ORDER)
    ap.add_argument('--describir', action='store_true', help='qué se prueba y cuándo se aprueba')
    ap.add_argument('--mision', action='store_true', help='imprime true/false: ¿se lanza la misión?')
    ap.add_argument('--helices', action='store_true', help='imprime true/false: ¿con hélices?')
    ap.add_argument('--evaluar', metavar='JSON', help='mediciones de hitl_check_node')
    ap.add_argument('--simulado', action='store_true', help='ensayo contra PX4 SITL')
    ap.add_argument('--faltan', action='store_true', help='etapas anteriores sin aprobar')
    ap.add_argument('--aprobar', metavar='CARPETA', help='registra la etapa como aprobada')
    ap.add_argument('--nota', default='')
    ap.add_argument('--topicos', metavar='MAPPER_YAML[,MAPPER_YAML]',
                    help='imprime los tópicos a grabar (con --repetir: los a reproducir)')
    ap.add_argument('--repetir', action='store_true')
    ap.add_argument('--nube', metavar='MAPPER_YAML', help='imprime el tópico de la nube')
    ap.add_argument('--telemetro', metavar='MAPPER_YAML[,MAPPER_YAML]',
                    help="imprime el tópico del telémetro ('' si no hay)")
    ap.add_argument('--pruebas', default=DEFAULT_TESTS_DIR, help='carpeta de pruebas')
    a = ap.parse_args(argv)

    if a.lista:
        approvals = load_approvals(a.pruebas)
        for s in ORDER:
            mark = '✅' if s in approvals else '  '
            print(f'{mark} {s:10s} {STAGES[s]["descripcion"]}')
        return 0
    if a.topicos:
        pick = replay_topics if a.repetir else record_topics
        print(' '.join(pick(a.topicos, simulated=a.simulado)))
        return 0
    if a.nube:
        print(cloud_topic(a.nube))
        return 0
    if a.telemetro:
        print(range_topic(a.telemetro))
        return 0
    if not a.etapa:
        ap.error('falta --etapa')
    if a.describir:
        _print_stage(a.etapa)
    if a.mision:
        print('true' if STAGES[a.etapa]['mision'] else 'false')
    if a.helices:
        print('true' if STAGES[a.etapa]['helices'] else 'false')
    if a.faltan:
        missing = missing_before(a.etapa, load_approvals(a.pruebas))
        print(' '.join(missing))
    if a.evaluar:
        try:
            with open(a.evaluar, encoding='utf-8') as f:
                measured = json.load(f)
        except (OSError, ValueError):
            print(f'❌ El chequeo no dejó resultados ({a.evaluar}): ver chequeo.log en la misma carpeta.')
            return 1
        results = evaluate(a.etapa, measured, simulated=a.simulado)
        for level, text in results:
            print(f'{ICONS[level]} {text}')
        if not can_start(results):
            print('❌ No se puede empezar la etapa: arreglar lo marcado con ❌.')
            return 1
    if a.aprobar:
        save_approval(a.etapa, a.aprobar, a.pruebas, a.nota)
        print(f'✅ Etapa {a.etapa} aprobada ({a.aprobar}).')
    return 0


if __name__ == '__main__':
    sys.exit(main())
