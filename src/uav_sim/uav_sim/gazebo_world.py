#!/usr/bin/env python3
"""Escenario YAML -> mundo de Gazebo (Harmonic, gz-sim 8) para PX4 SITL.

La misma geometría que usan `closed_loop`, `fake_px4_world` y Unreal, ahora
como un `.sdf`: cada caja del escenario es un `<model>` estático con colisión
y visual, cada cilindro igual. El mundo trae los plugins de sistema que pide
PX4 (física, sensores con ogre2, IMU, barómetro, magnetómetro, NavSat...) y
las coordenadas esféricas del `default.sdf` de PX4, así que PX4 con
`PX4_GZ_STANDALONE=1` se engancha sin cambios.

Marcos: el escenario es NED relativo al despegue; Gazebo es ENU con el dron
apareciendo en el origen. Un punto (n, e, d) va a (x=e, y=n, z=-d) y una
rotación R_ned (cuerpo -> NED) a T·R_ned con T = [[0,1,0],[1,0,0],[0,0,-1]]
(T es una rotación propia: 180° alrededor del eje (1,1,0)).

    ros2 run uav_sim scenario_to_sdf --escenario 15_casa_cerrada -o casa.sdf
    python3 -m uav_sim.gazebo_world --escenario 06_habitacion -o /tmp/hab.sdf

Python puro (numpy + PyYAML), sin ROS ni Gazebo: lo prueba `test_gazebo_world.py`.
"""

import argparse
import math
import os
import re
import struct
import sys
import zlib
from xml.sax.saxutils import escape

import numpy as np

from uav_sim.scenario import list_scenarios, load_scenario

NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])

# Colores por tipo de objeto (RGBA): ayudan a reconocer cada cosa en la GUI.
COLORS = {
    'pared': (0.85, 0.85, 0.80, 1.0),
    'caja': (0.75, 0.55, 0.35, 1.0),
    'cilindro': (0.55, 0.60, 0.70, 1.0),
    'pared_irregular': (0.60, 0.50, 0.42, 1.0),
    'pared_dentada': (0.70, 0.70, 0.62, 1.0),
    'pared_curva': (0.80, 0.78, 0.70, 1.0),
}

# Plugins de sistema del default.sdf de PX4 (Tools/simulation/gz/worlds).
# Sin Imu/AirPressure/Magnetometer/NavSat PX4 no tiene sensores y no arma.
WORLD_PLUGINS = [
    ('gz-sim-physics-system', 'gz::sim::systems::Physics', ''),
    ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands', ''),
    ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster', ''),
    ('gz-sim-contact-system', 'gz::sim::systems::Contact', ''),
    ('gz-sim-imu-system', 'gz::sim::systems::Imu', ''),
    ('gz-sim-air-pressure-system', 'gz::sim::systems::AirPressure', ''),
    ('gz-sim-air-speed-system', 'gz::sim::systems::AirSpeed', ''),
    ('gz-sim-apply-link-wrench-system', 'gz::sim::systems::ApplyLinkWrench', ''),
    ('gz-sim-navsat-system', 'gz::sim::systems::NavSat', ''),
    ('gz-sim-magnetometer-system', 'gz::sim::systems::Magnetometer', ''),
    ('gz-sim-sensors-system', 'gz::sim::systems::Sensors',
     '<render_engine>ogre2</render_engine>'),
]


def rotation_to_rpy(r):
    """Rotación 3x3 -> (roll, pitch, yaw) de SDF (R = Rz(yaw)·Ry(pitch)·Rx(roll))."""
    r = np.asarray(r, dtype=float)
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(r[2, 0]) < 0.999999:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:  # gimbal lock: cualquier reparto roll/yaw sirve, se pone todo en yaw
        roll = 0.0
        yaw = math.atan2(-r[0, 1], r[1, 1])
    return roll, pitch, yaw


def rpy_to_rotation(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rz @ ry @ rx


def ned_to_enu_point(p):
    n, e, d = (float(v) for v in p)
    return (e, n, -d)


def _fmt(values):
    return ' '.join(f'{v:.4f}'.rstrip('0').rstrip('.') if v != 0 else '0' for v in values)


def _safe_name(name, used):
    base = re.sub(r'[^A-Za-z0-9_]+', '_', str(name)).strip('_') or 'objeto'
    out, k = base, 1
    while out in used:
        k += 1
        out = f'{base}_{k}'
    used.add(out)
    return out


# Texturas (E9): sin textura una cámara estéreo no encuentra correspondencias y
# el mapa con la IMX219-83 simulada sale vacío. Están en un "modelo" de
# Gazebo (sólo archivos) para que model:// las encuentre por
# GZ_SIM_RESOURCE_PATH. Las superficies `lisa: true` quedan de un color.
TEXTURE_MODEL = 'ros_map_texturas'
TEXTURES = ('revoque', 'madera')


def texture_pixels(seed, size=512):
    """Ruido de varias escalas (manchas + grano fino), gris 0-255,
    determinístico: lo que una cámara estéreo necesita para correlacionar.

    El grano tiene que ser fino: la textura se estira sobre toda la cara (una
    pared de 9 m queda con ~2 cm por píxel) y con manchas grandes uniformes
    SGBM no encontraba nada (6 % de píxeles válidos, probado en Gazebo).
    """
    rng = np.random.default_rng(seed)
    img = np.zeros((size, size))
    for cells, weight in ((8, 0.15), (32, 0.2), (128, 0.3), (size, 0.35)):
        coarse = rng.random((cells, cells))
        rep = size // cells
        img += weight * np.kron(coarse, np.ones((rep, rep)))
    img = (img - img.min()) / max(float(np.ptp(img)), 1e-9)
    return (40 + 215 * img).astype(np.uint8)


def png_gray(pixels):
    """PNG en escala de grises (8 bits) sin dependencias."""
    h, w = pixels.shape
    raw = b''.join(b'\x00' + pixels[r].tobytes() for r in range(h))

    def chunk(kind, data):
        return (struct.pack('>I', len(data)) + kind + data
                + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff))
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


def write_textures(models_dir):
    """Escribe las texturas en `models_dir/ros_map_texturas/` (las del repo)."""
    out = os.path.join(models_dir, TEXTURE_MODEL)
    os.makedirs(out, exist_ok=True)
    for seed, name in enumerate(TEXTURES):
        with open(os.path.join(out, f'{name}.png'), 'wb') as f:
            f.write(png_gray(texture_pixels(seed + 1)))
    return out


def _material(rgba, texture=None):
    color = _fmt(rgba)
    pbr = (f'<pbr><metal><albedo_map>model://{TEXTURE_MODEL}/{texture}.png</albedo_map>'
           '<roughness>0.9</roughness><metalness>0</metalness></metal></pbr>'
           if texture else '')
    if texture:
        color = _fmt((1.0, 1.0, 1.0, 1.0))   # el color lo da la textura (multiplica)
    return (f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular>{pbr}</material>')


def _visual_tiles(size, max_len=None):
    """Tramos (centro local, tamaño) para el visual de una caja con textura.

    Gazebo estira la textura sobre cada cara entera: en una pared de 9 x 2.6 m
    quedaba 3.5 veces más estirada a lo ancho, casi sin gradiente horizontal, y
    la estéreo no encontraba nada. Partiendo el visual en tramos de largo
    parecido al alto, cada tramo lleva la textura con la misma escala. La
    colisión sigue siendo una sola caja.
    """
    size = [float(v) for v in size]
    axis = int(np.argmax(size))
    other = sorted(size)[1]
    length = size[axis]
    n = max(1, int(math.ceil(length / max(other, max_len or 1.0, 0.5))))
    if n == 1:
        return [((0.0, 0.0, 0.0), tuple(size))]
    piece = list(size)
    piece[axis] = length / n
    tiles = []
    for i in range(n):
        center = [0.0, 0.0, 0.0]
        center[axis] = -length / 2.0 + (i + 0.5) * length / n
        tiles.append((tuple(center), tuple(piece)))
    return tiles


def box_model(box, name):
    """`<model>` estático para una caja del escenario."""
    x, y, z = ned_to_enu_point(box.center)
    roll, pitch, yaw = rotation_to_rpy(NED_TO_ENU @ box.rotation())
    size = _fmt(box.size)
    geometry = f'<geometry><box><size>{size}</size></box></geometry>'
    color = COLORS.get(box.kind, COLORS['pared'])
    if getattr(box, 'smooth', False):
        visuals = f'        <visual name="visual">{geometry}{_material(color)}</visual>\n'
    else:
        texture = 'madera' if box.kind == 'caja' else 'revoque'
        visuals = ''
        for i, (center, piece) in enumerate(_visual_tiles(box.size)):
            visuals += (f'        <visual name="visual_{i}"><pose>{_fmt(center + (0, 0, 0))}</pose>'
                        f'<geometry><box><size>{_fmt(piece)}</size></box></geometry>'
                        f'{_material(color, texture)}</visual>\n')
    return (f'    <model name="{name}">\n'
            f'      <static>true</static>\n'
            f'      <pose>{_fmt((x, y, z, roll, pitch, yaw))}</pose>\n'
            f'      <link name="link">\n'
            f'        <collision name="collision">{geometry}</collision>\n'
            f'{visuals}'
            f'      </link>\n'
            f'    </model>\n')


def cylinder_model(cyl, name):
    height = abs(cyl.bottom_d - cyl.top_d)
    center_d = (cyl.bottom_d + cyl.top_d) / 2.0
    x, y, z = ned_to_enu_point((cyl.center_ne[0], cyl.center_ne[1], center_d))
    geometry = (f'<geometry><cylinder><radius>{cyl.radius:.4f}</radius>'
                f'<length>{height:.4f}</length></cylinder></geometry>')
    return (f'    <model name="{name}">\n'
            f'      <static>true</static>\n'
            f'      <pose>{_fmt((x, y, z, 0.0, 0.0, 0.0))}</pose>\n'
            f'      <link name="link">\n'
            f'        <collision name="collision">{geometry}</collision>\n'
            f'        <visual name="visual">{geometry}{_material(COLORS["cilindro"], "revoque")}'
            '</visual>\n'
            f'      </link>\n'
            f'    </model>\n')


def world_name_for(scenario_name):
    """`15_casa_cerrada` -> `casa_cerrada` (nombre de mundo válido para PX4_GZ_WORLD)."""
    name = re.sub(r'^\d+_', '', scenario_name)
    return re.sub(r'[^A-Za-z0-9_]+', '_', name).strip('_') or 'ros_map'


def scenario_to_sdf(scenario, world_name=None, include_vehicle=None, vehicle_pose=(0, 0, 0.25),
                    latitude=-33.4489, longitude=-70.6693, elevation=520.0):
    """SDF (str) del mundo de un escenario.

    `include_vehicle`: nombre de un modelo (p. ej. `x500_lidar3d`) para dejarlo
    puesto en el mundo; sólo para probar el sensor sin PX4 (con PX4, el dron lo
    crea PX4 al arrancar). Coordenadas esféricas por defecto: Santiago de Chile
    (cualquier lugar sirve, PX4 sólo necesita una referencia).
    """
    if isinstance(scenario, str):
        scenario = load_scenario(scenario)
    world_name = world_name or world_name_for(scenario.name)
    used = set()
    parts = [
        '<?xml version="1.0" encoding="UTF-8"?>\n',
        f'<!-- Generado por uav_sim.gazebo_world desde el escenario {escape(scenario.name)}.\n'
        f'     {escape(scenario.description or "")}\n'
        '     No editar a mano: cambiar el YAML y regenerar. -->\n',
        '<sdf version="1.9">\n',
        f'  <world name="{world_name}">\n',
        '    <physics type="ode">\n'
        '      <max_step_size>0.004</max_step_size>\n'
        '      <real_time_factor>1.0</real_time_factor>\n'
        '      <real_time_update_rate>250</real_time_update_rate>\n'
        '    </physics>\n',
        '    <gravity>0 0 -9.8</gravity>\n',
        '    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>\n',
        '    <atmosphere type="adiabatic"/>\n',
    ]
    for filename, plugin, body in WORLD_PLUGINS:
        parts.append(f'    <plugin filename="{filename}" name="{plugin}">{body}</plugin>\n')
    parts.append(
        '    <scene>\n'
        '      <grid>false</grid>\n'
        '      <ambient>0.5 0.5 0.5 1</ambient>\n'
        '      <background>0.75 0.8 0.85 1</background>\n'
        '      <shadows>true</shadows>\n'
        '    </scene>\n'
        '    <light type="directional" name="sol">\n'
        '      <cast_shadows>true</cast_shadows>\n'
        '      <pose>0 0 30 0 0 0</pose>\n'
        '      <diffuse>0.9 0.9 0.9 1</diffuse>\n'
        '      <specular>0.2 0.2 0.2 1</specular>\n'
        '      <direction>-0.3 0.2 -0.9</direction>\n'
        '    </light>\n'
        # Relleno sin sombras desde dos lados: con sólo el sol desde arriba las
        # paredes (verticales) quedaban grises oscuras, con poco contraste.
        + ''.join(
            f'    <light type="directional" name="relleno_{k}">\n'
            '      <cast_shadows>false</cast_shadows>\n'
            '      <pose>0 0 20 0 0 0</pose>\n'
            '      <diffuse>0.5 0.5 0.5 1</diffuse>\n'
            '      <specular>0 0 0 1</specular>\n'
            f'      <direction>{d}</direction>\n'
            '    </light>\n'
            for k, d in ((1, '0.6 0.4 -0.4'), (2, '-0.6 -0.4 -0.4'))))
    if scenario.ground:
        parts.append(
            '    <model name="piso">\n'
            '      <static>true</static>\n'
            '      <link name="link">\n'
            '        <collision name="collision"><geometry><plane><normal>0 0 1</normal>'
            '<size>200 200</size></plane></geometry>\n'
            '          <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface>'
            '</collision>\n'
            '        <visual name="visual"><geometry><plane><normal>0 0 1</normal>'
            '<size>200 200</size></plane></geometry>'
            f'{_material((0.45, 0.47, 0.45, 1.0))}</visual>\n'
            '      </link>\n'
            '    </model>\n')
    for box in scenario.boxes:
        parts.append(box_model(box, _safe_name(box.name, used)))
    for cyl in scenario.cylinders:
        parts.append(cylinder_model(cyl, _safe_name(cyl.name, used)))
    if include_vehicle:
        parts.append(f'    <include>\n      <uri>model://{include_vehicle}</uri>\n'
                     f'      <name>{include_vehicle}_0</name>\n'
                     f'      <pose>{_fmt(tuple(vehicle_pose) + (0.0, 0.0, math.pi / 2))}</pose>\n'
                     '    </include>\n')
    parts.append(
        '    <spherical_coordinates>\n'
        '      <surface_model>EARTH_WGS84</surface_model>\n'
        '      <world_frame_orientation>ENU</world_frame_orientation>\n'
        f'      <latitude_deg>{latitude}</latitude_deg>\n'
        f'      <longitude_deg>{longitude}</longitude_deg>\n'
        f'      <elevation>{elevation}</elevation>\n'
        '      <heading_deg>0</heading_deg>\n'
        '    </spherical_coordinates>\n')
    parts.append('  </world>\n</sdf>\n')
    return ''.join(parts)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Convierte un escenario YAML en un mundo de Gazebo.')
    parser.add_argument('--escenario', default='15_casa_cerrada',
                        help=f'nombre o ruta .yaml. Disponibles: {", ".join(list_scenarios())}')
    parser.add_argument('-o', '--salida', default=None, help='archivo .sdf (sin esto, a stdout)')
    parser.add_argument('--mundo', default=None, help='nombre del <world> (= PX4_GZ_WORLD)')
    parser.add_argument('--con-dron', default=None, metavar='MODELO',
                        help='dejar un modelo puesto (p. ej. x500_lidar3d) para probar el sensor sin PX4')
    parser.add_argument('--texturas', metavar='DIR_MODELOS', default=None,
                        help='(re)escribir las texturas en DIR_MODELOS/ros_map_texturas y salir')
    args = parser.parse_args(argv)
    if args.texturas:
        print(write_textures(args.texturas))
        return 0
    sdf = scenario_to_sdf(args.escenario, world_name=args.mundo, include_vehicle=args.con_dron)
    if args.salida:
        with open(args.salida, 'w', encoding='utf-8') as fh:
            fh.write(sdf)
        print(args.salida)
    else:
        sys.stdout.write(sdf)
    return 0


if __name__ == '__main__':
    sys.exit(main())
