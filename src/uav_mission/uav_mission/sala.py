"""config/sala.yaml: lo único que hay que tocar para mapear una sala.

Lee el archivo corto del usuario, lo completa con los valores por defecto, lo
valida y lo traduce a los parámetros de mapper_node, mission_node y
dashboard_node. Python puro (sin rclpy): lo usan los launch, `rmap` y las
pruebas.

    python3 -m uav_mission.sala config/sala.yaml --revisar
    python3 -m uav_mission.sala config/sala.yaml --valor simulacion.escenario
"""
import argparse
import copy
import os
import re
import sys

import yaml

DEFAULTS = {
    'sala': {
        'area': [-1.0, -5.0, 9.0, 5.0],   # norte_min, este_min, norte_max, este_max (m, desde el despegue)
        'altura': 1.5,
        'velocidad': 0.8,
        'duracion_max': 600.0,
        'volver_al_inicio': True,
        'techo': 0.0,                     # m desde el piso; 0 = no se sabe
        'mapa_previo': '',                # mapa guardado a cargar al arrancar ('' = ninguno)
        'cerrado': True,                  # sitio cerrado: no se vuela con GPS (nav.indoor)
    },
    'seguridad': {
        'radio_dron': 0.45,
        'margen': 0.35,
    },
    'panel': {
        'puerto': 8443,
        'https': True,
    },
    'simulacion': {
        'escenario': '15_casa_cerrada',
        'dron': 'ideal',
        'posicion': 'auto',
        'ventana': True,
        'arranque_automatico': True,
    },
    'dron': {
        'sensor': 'estereo',
        'telemetro': 'tfluna',
        'puerto_px4': '/dev/ttyTHS1',
        'baudios': 921600,
        'puerto_telemetro': '/dev/ttyUSB0',   # TF-Luna por un adaptador USB-serie (CP2102)
    },
}

# Perfil del mapper por sensor. Gazebo: el modelo de PX4 que lo lleva.
SIM_SENSORS = {
    'ideal': ('mapper_gazebo_depth.yaml',
              'dron ideal: cámara de profundidad + TF-Luna + flujo óptico (x500_ideal)'),
    'actual': ('mapper_gazebo_stereo.yaml',
               'dron actual: estéreo pasiva IMX219-83, sin telémetro (x500_estereo)'),
    'actual_tfluna': ('mapper_gazebo_stereo.yaml',
                      'dron actual + TF-Luna: estéreo IMX219-83 + telémetro frontal (x500_estereo)'),
    'lidar': ('mapper_gazebo_lidar.yaml', 'lidar 3D (x500_lidar3d)'),
    'camara': ('mapper_gazebo_depth.yaml', 'cámara de profundidad (x500_depth_vio)'),
}
# Perfiles que se suman al de SIM_SENSORS (el TF-Luna frontal).
SIM_OVERLAYS = {
    'ideal': ('mapper_gazebo_tfluna.yaml',),
    'actual_tfluna': ('mapper_gazebo_tfluna.yaml',),
}
# Los que calculan la nube con stereo_node (dos imágenes, SGBM).
SIM_STEREO = ('actual', 'actual_tfluna')
# Los que llevan telémetro hacia abajo + flujo óptico emulado (POSICION=flujo).
SIM_FLOW = ('ideal',)
DRONE_SENSORS = {
    'estereo': ('mapper_imx219_stereo.yaml', 'estéreo Waveshare IMX219-83'),
    'realsense': ('mapper_realsense.yaml', 'cámara de profundidad activa (RealSense/OAK-D/Orbbec)'),
    'mid360': ('mapper_mid360.yaml', 'lidar Livox Mid-360'),
}
# m libres que se dejan entre la parte de arriba del dron y el techo: el dron
# mide ~0.2 m sobre su centro y PX4 se pasa ~0.2 m de la altura pedida.
CEILING_CLEARANCE = 0.6

# Telémetro frontal del dron real: perfiles que se suman al del sensor.
DRONE_RANGEFINDERS = {
    'tfluna': ('mapper_tfluna.yaml',),
    'ninguno': (),
}
# Sensores que no ven superficies sin textura: sin telémetro no vuelan solos.
PASSIVE_SENSORS = ('estereo',)
# Nombre de un mapa guardado (como lo lista el panel): el mismo patrón que
# uav_wall_mapping.prior_map, para que no se salga de la carpeta de mapas.
MAP_NAME_PATTERN = re.compile(r'^[A-Za-z0-9_.-]{1,80}$')
# auto: flujo óptico con el dron ideal (como el real), visión con los demás.
POSITIONS = ('auto', 'vision', 'flujo', 'gps')


def _merge(base, user):
    out = copy.deepcopy(base)
    for key, value in (user or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _merge(out[key], value)
        else:
            out[key] = value
    return out


def load(path=None):
    """Configuración completa: DEFAULTS pisados por lo que tenga el archivo."""
    user = {}
    if path and os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            user = yaml.safe_load(f) or {}
        if not isinstance(user, dict):
            raise ValueError(f'{path}: tiene que ser un diccionario YAML')
        sim = user.get('simulacion')
        # Nombre viejo (antes de la fase B): simulacion.sensor = simulacion.dron.
        if isinstance(sim, dict) and 'sensor' in sim and 'dron' not in sim:
            sim['dron'] = sim.pop('sensor')
    return _merge(DEFAULTS, user)


# Claves que existieron y ya no se usan: un sala.yaml viejo que las tenga
# sigue andando (sólo aviso), en vez de fallar como una clave mal escrita.
OBSOLETE_KEYS = {
    'panel.token': 'el panel ya no usa token (se quitó para las pruebas): se puede borrar la línea',
}


def obsolete_keys(cfg):
    """Avisos por las claves de OBSOLETE_KEYS presentes en la config."""
    out = []
    for name, why in OBSOLETE_KEYS.items():
        section, key = name.split('.')
        if isinstance(cfg.get(section), dict) and key in cfg[section]:
            out.append(f'{name}: {why}')
    return out


def _unknown_keys(user, base, prefix=''):
    for key, value in (user or {}).items():
        name = prefix + str(key)
        if name in OBSOLETE_KEYS:
            continue
        if key not in base:
            yield name
        elif isinstance(base[key], dict) and isinstance(value, dict):
            yield from _unknown_keys(value, base[key], name + '.')


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and value == value


def _one_of(value, options):
    """`value in options` sin romperse con listas o dicts (no son hashables)."""
    return isinstance(value, str) and value in options


def problems(cfg):
    """Lista de errores (vacía = se puede volar). Mensajes para el usuario."""
    out = [f'clave desconocida: {k} (¿mal escrita?)' for k in _unknown_keys(cfg, DEFAULTS)]
    bad = [name for name in DEFAULTS if not isinstance(cfg.get(name), dict)]
    if bad:
        # `simulacion:` vacío o con un valor suelto: el resto no se puede revisar.
        return out + [f'{name}: tiene que ser una sección (claves debajo, con sangría)'
                      for name in bad]
    s, seg, p = cfg['sala'], cfg['seguridad'], cfg['panel']
    area = s.get('area')
    if not (isinstance(area, list) and len(area) == 4 and all(_number(v) for v in area)):
        out.append('sala.area: tienen que ser 4 números [norte_min, este_min, norte_max, este_max]')
    elif area[2] - area[0] < 2.0 or area[3] - area[1] < 2.0:
        out.append('sala.area: norte_max > norte_min y este_max > este_min, de al menos 2 m')
    elif not (area[0] <= 0.0 <= area[2] and area[1] <= 0.0 <= area[3]):
        out.append('sala.area: el despegue (0, 0) tiene que quedar dentro del área')
    checks = [
        ('sala.altura', s.get('altura'), 0.8, 10.0),
        ('sala.velocidad', s.get('velocidad'), 0.2, 3.0),
        ('sala.duracion_max', s.get('duracion_max'), 30.0, 3600.0),
        ('seguridad.radio_dron', seg.get('radio_dron'), 0.1, 1.5),
        ('seguridad.margen', seg.get('margen'), 0.1, 1.5),
        ('panel.puerto', p.get('puerto'), 1, 65535),
    ]
    for name, value, lo, hi in checks:
        if not _number(value) or not lo <= value <= hi:
            out.append(f'{name}: {value!r} fuera de rango [{lo}, {hi}]')
    ceiling = s.get('techo')
    if not _number(ceiling) or ceiling < 0.0:
        out.append(f'sala.techo: {ceiling!r}: metros desde el piso (0 = no se sabe)')
    elif ceiling > 0.0 and _number(s.get('altura')) and s['altura'] + CEILING_CLEARANCE > ceiling:
        out.append(f"sala.altura: {s['altura']} m con techo a {ceiling} m deja menos de "
                   f'{CEILING_CLEARANCE} m: bajar la altura a {ceiling - CEILING_CLEARANCE:.1f} m o menos')
    for name in ('sala.volver_al_inicio', 'sala.cerrado', 'panel.https', 'simulacion.ventana',
                 'simulacion.arranque_automatico'):
        section, key = name.split('.')
        if not isinstance(cfg[section].get(key), bool):
            out.append(f'{name}: tiene que ser true o false')
    prior = s.get('mapa_previo')
    if not isinstance(prior, str) or (prior and (not MAP_NAME_PATTERN.match(prior)
                                                 or prior.startswith('.'))):
        out.append(f'sala.mapa_previo: {prior!r}: nombre de un mapa guardado '
                   '(letras, números, _ . -) o vacío')
    if not _one_of(cfg['simulacion'].get('dron'), SIM_SENSORS):
        out.append(f"simulacion.dron: {' | '.join(SIM_SENSORS)}")
    if not _one_of(cfg['simulacion'].get('posicion'), POSITIONS):
        out.append(f"simulacion.posicion: {' | '.join(POSITIONS)}")
    elif (cfg['simulacion']['posicion'] == 'flujo'
          and cfg['simulacion'].get('dron') not in SIM_FLOW):
        out.append(f"simulacion.posicion: flujo sólo con simulacion.dron: {' | '.join(SIM_FLOW)} "
                   '(los que llevan sensor de flujo)')
    if not _one_of(cfg['dron'].get('sensor'), DRONE_SENSORS):
        out.append(f"dron.sensor: {' | '.join(DRONE_SENSORS)}")
    if not _one_of(cfg['dron'].get('telemetro'), DRONE_RANGEFINDERS):
        out.append(f"dron.telemetro: {' | '.join(DRONE_RANGEFINDERS)}")
    for name in ('puerto_px4', 'puerto_telemetro'):
        port = cfg['dron'].get(name)
        if not (isinstance(port, str) and port.startswith('/dev/')):
            out.append(f'dron.{name}: {port!r}: un puerto serie (/dev/...)')
    if not isinstance(cfg['simulacion'].get('escenario'), str):
        out.append('simulacion.escenario: nombre de src/uav_sim/scenarios (sin .yaml)')
    return out


def mapper_profile(cfg, mode):
    """(archivo de config del mapper, descripción del sensor) para el modo."""
    if mode == 'dron':
        return DRONE_SENSORS[cfg['dron']['sensor']]
    return SIM_SENSORS[cfg['simulacion']['dron']]


def drone_mapper_configs(cfg):
    """Perfiles del mapper del dron real: el del sensor + el del telémetro."""
    sensor = DRONE_SENSORS[cfg['dron']['sensor']][0]
    return (sensor,) + DRONE_RANGEFINDERS[cfg['dron']['telemetro']]


def autonomous_flight_problems(cfg):
    """Por qué el dron real NO puede volar solo con esta configuración.

    No son errores del archivo: con esto igual se puede hacer `rmap hitl`
    banco, a_mano o manual (vuela el piloto). Pero la misión no despega.
    """
    out = []
    if cfg['dron']['sensor'] in PASSIVE_SENSORS and cfg['dron']['telemetro'] == 'ninguno':
        out.append('dron.sensor: estereo sin dron.telemetro: la estéreo pasiva no ve paredes '
                   'lisas y el dron choca contra ellas (QA 9g; docs/revision-casos-falla.md). '
                   'Poner el TF-Luna (dron.telemetro: tfluna).')
    return out


def sim_position(cfg):
    """Fuente de posición de PX4 en SITL, con 'auto' resuelto."""
    sim = cfg['simulacion']
    if sim['posicion'] != 'auto':
        return sim['posicion']
    return 'flujo' if sim['dron'] == 'ideal' else 'vision'


# Valores calculados que rmap también puede pedir con --valor.
DERIVED = {
    'simulacion.posicion_efectiva': sim_position,
    'dron.perfil_mapper': lambda cfg: ','.join(drone_mapper_configs(cfg)),
    # Perfil + agregados (p. ej. el TF-Luna), separados por coma.
    'simulacion.perfil_mapper': lambda cfg: ','.join(
        (mapper_profile(cfg, 'sim')[0],) + SIM_OVERLAYS.get(cfg['simulacion']['dron'], ())),
}


def mission_params(cfg, area=None):
    """Parámetros de mission_node. `area`: la del escenario (simulación) o None = sala.area."""
    s, seg = cfg['sala'], cfg['seguridad']
    out = {
        'map_mission.area': [float(v) for v in (area if area is not None else s['area'])],
        'map_mission.altitude': float(s['altura']),
        'takeoff_altitude': float(s['altura']),
        # La ruta vuela a la altura del mapeo: la misma franja de la grilla.
        # Con la de mission.yaml (2.5 m) la cámara veía la sala desde otra
        # altura, el mapa "no coincidía" (1-2 %) y la ruta aterrizaba sin volar.
        'route.altitude': float(s['altura']),
        'cruise_speed': float(s['velocidad']),
        'map_mission.max_duration': float(s['duracion_max']),
        'map_mission.return_home': bool(s['volver_al_inicio']),
        'nav.indoor': bool(s['cerrado']),
    }
    if s['techo'] > 0.0:
        # La misión nunca sube más que esto (ni al escanear ni al esquivar).
        out['safety.max_altitude'] = round(float(s['techo']) - CEILING_CLEARANCE, 2)
    radius, margin = float(seg['radio_dron']), float(seg['margen'])
    base = DEFAULTS['seguridad']
    if (radius, margin) != (base['radio_dron'], base['margen']):
        # Lo que depende del tamaño del dron se recalcula con las mismas
        # proporciones que los valores probados (0.45 / 0.35 -> 0.7, 0.65, 1.3).
        emergency = round(radius + 0.7 * margin, 3)
        out.update({
            'avoid.robot_radius': radius,
            'avoid.safety_margin': margin,
            'avoid.emergency_distance': emergency,
            'avoid.narrow_emergency_distance': round(radius + 0.05, 3),
            'avoid.stop_distance': max(1.3, round(emergency + 0.6, 3)),
            'plan.inflation_radius': round(radius + 0.2, 3),
        })
    return out


def mapper_params(cfg):
    """Parámetros de mapper_node que salen de sala.yaml (el mapa previo)."""
    prior = cfg['sala']['mapa_previo']
    return {'prior_map': prior} if prior else {}


def panel_params(cfg):
    p = cfg['panel']
    return {'port': int(p['puerto']), 'https': bool(p['https'])}


def get_value(cfg, dotted):
    if dotted in DERIVED:
        return DERIVED[dotted](cfg)
    value = cfg
    for part in dotted.split('.'):
        value = value[part]
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Revisa config/sala.yaml y lee valores para rmap')
    ap.add_argument('archivo')
    ap.add_argument('--revisar', action='store_true', help='sale con 1 si hay errores')
    ap.add_argument('--valor', action='append', default=[], help='imprime un valor (p. ej. panel.puerto)')
    ap.add_argument('--vuelo-autonomo', action='store_true',
                    help='sale con 1 si el dron real no puede volar solo con esta config')
    args = ap.parse_args(argv)
    try:
        cfg = load(args.archivo)
    except (OSError, ValueError, yaml.YAMLError) as e:
        print(f'❌ {args.archivo}: {e}', file=sys.stderr)
        return 1
    errors = problems(cfg)
    if errors:
        print(f'❌ {args.archivo}:', file=sys.stderr)
        for e in errors:
            print(f'   - {e}', file=sys.stderr)
        return 1
    flight = autonomous_flight_problems(cfg)
    if args.vuelo_autonomo:
        for e in flight:
            print(f'❌ {e}', file=sys.stderr)
        return 1 if flight else 0
    for name in args.valor:
        try:
            print(get_value(cfg, name))
        except (KeyError, TypeError):
            print(f'❌ no existe {name}', file=sys.stderr)
            return 1
    if args.revisar and not args.valor:
        print(f'✅ {args.archivo} OK')
        for e in obsolete_keys(cfg):
            print(f'⚠️  {e}')
        for e in flight:
            print(f'⚠️  el dron real no va a volar solo: {e}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
