#!/usr/bin/env python3
"""Ficha de un dron (YAML) -> modelo de Gazebo + airframe de PX4 SITL + montaje del mapper.

El dron del laboratorio no es un x500: es más grande (6 kg, hélices de 17")
y lleva los sensores en otro lado. Escribir el `.sdf` a mano dejaba tres
cosas que se desincronizan sin avisar: la inercia (que depende de dónde va
cada pieza), los parámetros de PX4 (posición de los motores, empuje en
vuelo estacionario) y el montaje de la cámara en el mapper (un error de
signo espeja el mapa). Por eso todo sale de una sola ficha
(`<nombre>.yaml`, en esta misma carpeta extras/dron_lab/):

- `models/<nombre>/model.sdf` y `model.config`
- `airframes/<n>_gz_<nombre>` (lo copia scripts/launch_sim_gazebo.sh a PX4)
- `mapper_gazebo_<sufijo>.yaml` (montaje de la estéreo y el TF-Luna)

Es un extra: el stack no lo conoce. `sim.sh` se lo pasa a `rmap sim`
por variables (docs/gazebo.md §5.3).

    python3 extras/dron_lab/drone_model.py               # regenera
    python3 extras/dron_lab/drone_model.py --check       # falla si algo quedó viejo
    python3 extras/dron_lab/drone_model.py --resumen     # masa, inercia, empuje

Marcos: la ficha y el SDF van en FLU (Gazebo); PX4 y el mapper en FRD
(x, -y, -z). El origen del modelo queda en el PISO bajo el dron (los patines
apoyados): PX4 lo hace aparecer en z = 0 y así no arranca enterrado. El
`base_link` (IMU) queda arriba, a la altura del tren.

Python puro (numpy + PyYAML): lo prueba `test_drone_model.py`.
"""

import argparse
import math
import os
import sys
from dataclasses import dataclass

import numpy as np
import yaml

# Todo (ficha y lo generado) vive junto a este archivo: es un extra aparte.
HERE = os.path.dirname(os.path.abspath(__file__))
GRAVITY = 9.81
# Orden y giro de los motores de PX4 en un quad X (como el x500): 0 adelante-
# derecha, 1 atrás-izquierda, 2 adelante-izquierda, 3 atrás-derecha. (signo x,
# signo y en FLU, sentido de giro visto desde arriba).
QUAD_X = ((1, -1, 'ccw'), (-1, 1, 'ccw'), (1, 1, 'cw'), (-1, -1, 'cw'))
# PX4 usa KM como "torque de giro / empuje" en la asignación. El x500 trae 0.05
# con un momentConstant real de 0.016: las ganancias de guiñada están afinadas
# así, por eso se copia el mismo valor en vez del real.
PX4_YAW_KM = 0.05
# Hélice del x500 (malla de PX4): diámetro a escala 1 y la posición de la malla
# respecto del eje, también a escala 1 (x500_base/model.sdf, dividido por 0.846).
PROP_MESH_DIAMETER = 0.33
PROP_MESH_OFFSET = (-0.026, -0.173, -0.0189)
# Masa de un sensor chico (su link aparte): no cambia nada pero Gazebo exige una.
SENSOR_MASS = {'estereo': 0.03, 'tfluna': 0.005, 'telemetro_abajo': 0.001}
CAMERA_HFOV = 1.274          # rad, 73° (IMX219-83), igual que x500_estereo
MOTOR_RADIUS = 0.04          # m, sólo el dibujo de la campana
GROUND_CLEARANCE = 0.005     # m entre los patines y el piso al aparecer


# ---------------------------------------------------------------- piezas e inercia

@dataclass
class Part:
    """Una pieza rígida del cuerpo: aporta masa, se dibuja y quizás choca."""
    name: str
    mass: float
    shape: str                  # 'box' o 'cylinder'
    size: tuple                 # caja: (x, y, z); cilindro: (radio, largo)
    pos: tuple
    rpy: tuple = (0.0, 0.0, 0.0)
    color: tuple = (0.1, 0.1, 0.1)
    collide: bool = False


def rotation(rpy):
    """Matriz de rotación (fija X-Y-Z, como el <pose> de SDF)."""
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def local_inertia(part):
    """Tensor de inercia en el marco de la pieza (sólido uniforme)."""
    m = part.mass
    if part.shape == 'box':
        x, y, z = part.size
        return m / 12.0 * np.diag([y * y + z * z, x * x + z * z, x * x + y * y])
    radius, length = part.size
    side = m * (3 * radius * radius + length * length) / 12.0
    return np.diag([side, side, m * radius * radius / 2.0])     # eje del cilindro = z


def composite_inertia(parts):
    """(masa, centro de masa, inercia en el centro de masa) del conjunto.

    Steiner pieza por pieza: lo que pesa lejos del centro (motores, tren)
    domina la inercia, y eso es lo que decide cómo responde a las ganancias.
    """
    mass = sum(p.mass for p in parts)
    com = sum(p.mass * np.asarray(p.pos, float) for p in parts) / mass
    total = np.zeros((3, 3))
    for p in parts:
        rot = rotation(p.rpy)
        d = np.asarray(p.pos, float) - com
        total += rot @ local_inertia(p) @ rot.T + p.mass * (d @ d * np.eye(3) - np.outer(d, d))
    return mass, com, total


# ---------------------------------------------------------------- geometría del dron

def load_spec(name_or_path):
    path = name_or_path
    if not os.path.isfile(path):
        path = os.path.join(HERE, f'{name_or_path}.yaml')
    with open(path, encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def motor_positions(spec):
    """[(x, y, sentido)] en FLU, en el orden de PX4."""
    arm = spec['motores']['radio'] / math.sqrt(2.0)
    return [(sx * arm, sy * arm, turn) for sx, sy, turn in QUAD_X]


def base_height(spec):
    """Altura del base_link sobre el piso con los patines apoyados."""
    gear = spec['tren']
    return gear['alto'] + gear['patin_radio'] + GROUND_CLEARANCE


def arm_parts(spec):
    """Un tubo del centro a cada motor, más el motor con su soporte."""
    arms, motors = spec['brazos'], spec['motores']
    height = motors['altura'] - arms['lado'] / 2.0
    parts = []
    for i, (x, y, _) in enumerate(motor_positions(spec)):
        yaw = math.atan2(y, x)
        parts.append(Part(f'brazo_{i}', arms['masa'], 'box',
                          (motors['radio'], arms['lado'], arms['lado']),
                          (x / 2.0, y / 2.0, 0.0), (0.0, 0.0, yaw), tuple(arms['color']), True))
        parts.append(Part(f'motor_{i}', motors['masa'], 'cylinder', (MOTOR_RADIUS, height),
                          (x, y, arms['lado'] / 2.0 + height / 2.0)))
    return parts


def gear_parts(spec):
    """Cuatro patas verticales y dos patines a lo largo de x (los que tocan el piso)."""
    gear = spec['tren']
    px, py = gear['patas_xy']
    color = tuple(gear['color'])
    legs_mass, skid_mass = 0.4 * gear['masa'] / 4.0, 0.6 * gear['masa'] / 2.0
    parts = []
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        parts.append(Part(f'pata_{sx:+d}{sy:+d}', legs_mass, 'box',
                          (gear['lado_pata'], gear['lado_pata'], gear['alto']),
                          (sx * px, sy * py, -gear['alto'] / 2.0), color=color))
    for sy in (1, -1):
        parts.append(Part(f'patin_{sy:+d}', skid_mass, 'cylinder',
                          (gear['patin_radio'], gear['patin_largo']), (0.0, sy * py, -gear['alto']),
                          (0.0, math.pi / 2.0, 0.0), color, True))
    return parts


def component_parts(spec):
    return [Part(name, c['masa'], 'box', tuple(c['tamano']), tuple(c['centro']),
                 color=tuple(c.get('color', (0.1, 0.1, 0.1))))
            for name, c in spec.get('componentes', {}).items()]


def separate_link_mass(spec):
    """Masa que NO va en base_link: hélices (giran) y sensores (links propios)."""
    return 4 * spec['helices']['masa'] + sum(SENSOR_MASS.values())


def body_parts(spec):
    """Todas las piezas del base_link; el cuerpo central lleva la masa que falta."""
    parts = arm_parts(spec) + gear_parts(spec) + component_parts(spec)
    rest = spec['masa_total'] - separate_link_mass(spec) - sum(p.mass for p in parts)
    if rest <= 0:
        raise ValueError(f'las piezas pesan más que masa_total ({spec["masa_total"]} kg)')
    body = spec['cuerpo']
    parts.append(Part('cuerpo', rest, 'box', tuple(body['tamano']), tuple(body['centro']),
                      color=(0.08, 0.08, 0.08), collide=True))
    return parts


# ---------------------------------------------------------------- motores y PX4

def motor_physics(spec):
    """Constantes del plugin de motor de Gazebo y lo que implican.

    Gazebo: empuje = motorConstant·ω². Con el empuje máximo medido (4 kg) y la
    velocidad máxima, sale motorConstant; el vuelo estacionario es masa·g/4.
    PX4 manda ω entre SIM_GZ_EC_MIN y MAX en línea recta con el mando, así que
    el mando de vuelo estacionario (MPC_THR_HOVER) es (ω_h - min)/(max - min).
    """
    m = spec['motores']
    thrust_max = m['empuje_max_kg'] * GRAVITY
    k = thrust_max / m['vel_max'] ** 2
    hover_thrust = spec['masa_total'] * GRAVITY / 4.0
    hover_omega = math.sqrt(hover_thrust / k)
    return {'motor_constant': k, 'thrust_max': thrust_max, 'hover_omega': hover_omega,
            'hover_throttle': (hover_omega - m['vel_min']) / (m['vel_max'] - m['vel_min']),
            'thrust_to_weight': 4.0 * thrust_max / (spec['masa_total'] * GRAVITY)}


def frd(xyz):
    """FLU -> FRD (el + 0.0 evita escribir -0)."""
    x, y, z = xyz
    return (x + 0.0, -y + 0.0, -z + 0.0)


def px4_params(spec):
    """Parámetros del airframe: geometría de asignación, motores y sensores.

    El EKF necesita saber dónde está cada sensor respecto de la IMU (base_link):
    la pose de Gazebo (visión) es la del origen del modelo, que está en el piso,
    `base_height` más abajo; sin EKF2_EV_POS_Z cada inclinación se leería como
    un desplazamiento.
    """
    phys = motor_physics(spec)
    params = {'CA_AIRFRAME': 0, 'CA_ROTOR_COUNT': 4}
    for i, (x, y, turn) in enumerate(motor_positions(spec)):
        px, py, _ = frd((x, y, 0.0))
        params.update({f'CA_ROTOR{i}_PX': round(px, 3), f'CA_ROTOR{i}_PY': round(py, 3),
                       f'CA_ROTOR{i}_KM': PX4_YAW_KM if turn == 'ccw' else -PX4_YAW_KM})
    for i in range(1, 5):
        params.update({f'SIM_GZ_EC_FUNC{i}': 100 + i,
                       f'SIM_GZ_EC_MIN{i}': int(spec['motores']['vel_min']),
                       f'SIM_GZ_EC_MAX{i}': int(spec['motores']['vel_max'])})
    down = frd(spec['sensores']['telemetro_abajo']['centro'])
    params.update({
        'MPC_THR_HOVER': round(phys['hover_throttle'], 2),
        'EKF2_EV_POS_Z': round(base_height(spec), 3),
        'EKF2_RNG_POS_X': down[0], 'EKF2_RNG_POS_Y': down[1], 'EKF2_RNG_POS_Z': down[2],
        'EKF2_OF_POS_X': down[0], 'EKF2_OF_POS_Y': down[1], 'EKF2_OF_POS_Z': down[2],
        # Distancia del telémetro al piso con el dron apoyado.
        'EKF2_MIN_RNG': round(base_height(spec) - GROUND_CLEARANCE - down[2], 2),
        'NAV_DLL_ACT': 2,
    })
    return params


# ---------------------------------------------------------------- SDF

def num(value):
    """Número para el SDF: 6 cifras, y 0 en vez de restos como 3e-18."""
    return f'{value:.6g}' if abs(value) > 1e-9 else '0'


def fmt(values):
    return ' '.join(num(v) for v in values)


def inertial_xml(mass, com, tensor, indent='      '):
    i = tensor
    return (f'{indent}<inertial>\n'
            f'{indent}  <pose>{fmt(com)} 0 0 0</pose>\n'
            f'{indent}  <mass>{num(mass)}</mass>\n'
            f'{indent}  <inertia>\n'
            f'{indent}    <ixx>{num(i[0, 0])}</ixx><iyy>{num(i[1, 1])}</iyy><izz>{num(i[2, 2])}</izz>\n'
            f'{indent}    <ixy>{num(i[0, 1])}</ixy><ixz>{num(i[0, 2])}</ixz><iyz>{num(i[1, 2])}</iyz>\n'
            f'{indent}  </inertia>\n'
            f'{indent}</inertial>\n')


def geometry_xml(part):
    if part.shape == 'box':
        return f'<box><size>{fmt(part.size)}</size></box>'
    return f'<cylinder><radius>{part.size[0]:.6g}</radius><length>{part.size[1]:.6g}</length></cylinder>'


def material_xml(color):
    rgba = fmt(tuple(color) + (1.0,))
    return f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>'


def part_xml(part):
    pose = f'<pose>{fmt(tuple(part.pos) + tuple(part.rpy))}</pose>'
    out = (f'      <visual name="{part.name}_visual">{pose}\n'
           f'        <geometry>{geometry_xml(part)}</geometry>{material_xml(part.color)}\n'
           f'      </visual>\n')
    if part.collide:
        out += (f'      <collision name="{part.name}_collision">{pose}\n'
                f'        <geometry>{geometry_xml(part)}</geometry>\n'
                f'      </collision>\n')
    return out


def base_link_xml(spec):
    parts = body_parts(spec)
    mass, com, tensor = composite_inertia(parts)
    return ('    <link name="base_link">\n'
            f'      <pose>0 0 {base_height(spec):.6g} 0 0 0</pose>\n'
            + inertial_xml(mass, com, tensor)
            + ''.join(part_xml(p) for p in parts)
            + PX4_SENSORS_XML
            + '    </link>\n')


def rotor_xml(spec, index, x, y, turn):
    """Una hélice: link que gira sobre un eje vertical (el motor lo mueve el plugin)."""
    prop = spec['helices']
    scale = prop['diametro'] / PROP_MESH_DIAMETER
    offset = fmt(tuple(v * scale for v in PROP_MESH_OFFSET))
    rod = Part('h', prop['masa'], 'box', (prop['diametro'], 0.03, 0.005), (0, 0, 0))
    tensor = local_inertia(rod)
    z = spec['motores']['altura']
    return (f'    <link name="rotor_{index}">\n'
            f'      <pose relative_to="base_link">{fmt((x, y, z))} 0 0 0</pose>\n'
            + inertial_xml(prop['masa'], (0.0, 0.0, 0.0), tensor)
            + f'      <visual name="rotor_{index}_visual">\n'
            f'        <pose>{offset} 0 0 0</pose>\n'
            f'        <geometry><mesh><scale>{fmt((scale,) * 3)}</scale>'
            f'<uri>model://x500_base/meshes/1345_prop_{turn}.stl</uri></mesh></geometry>\n'
            f'        {material_xml((0.05, 0.05, 0.05))}\n'
            '      </visual>\n'
            f'    </link>\n'
            f'    <joint name="rotor_{index}_joint" type="revolute">\n'
            '      <parent>base_link</parent>\n'
            f'      <child>rotor_{index}</child>\n'
            '      <axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis>\n'
            '    </joint>\n')


def motor_plugin_xml(spec, index, turn):
    m, phys = spec['motores'], motor_physics(spec)
    return ('    <plugin filename="gz-sim-multicopter-motor-model-system"\n'
            '            name="gz::sim::systems::MulticopterMotorModel">\n'
            f'      <jointName>rotor_{index}_joint</jointName>\n'
            f'      <linkName>rotor_{index}</linkName>\n'
            f'      <turningDirection>{turn}</turningDirection>\n'
            f'      <timeConstantUp>{m["tau_subida"]}</timeConstantUp>\n'
            f'      <timeConstantDown>{m["tau_bajada"]}</timeConstantDown>\n'
            f'      <maxRotVelocity>{m["vel_max"]}</maxRotVelocity>\n'
            f'      <motorConstant>{phys["motor_constant"]:.6g}</motorConstant>\n'
            f'      <momentConstant>{m["momento"]}</momentConstant>\n'
            '      <commandSubTopic>command/motor_speed</commandSubTopic>\n'
            f'      <motorNumber>{index}</motorNumber>\n'
            f'      <rotorDragCoefficient>{m["arrastre"]}</rotorDragCoefficient>\n'
            '      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>\n'
            '      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>\n'
            '      <motorType>velocity</motorType>\n'
            '    </plugin>\n')


def sensor_link_xml(name, xyz, mass, body, rpy=(0.0, 0.0, 0.0)):
    """Link fijo al base_link con un sensor adentro (`body`: el XML del sensor)."""
    tensor = np.eye(3) * 1e-5
    return (f'    <link name="{name}">\n'
            f'      <pose relative_to="base_link">{fmt(tuple(xyz) + tuple(rpy))}</pose>\n'
            + inertial_xml(mass, (0.0, 0.0, 0.0), tensor)
            + body
            + '    </link>\n'
            f'    <joint name="{name}_joint" type="fixed">\n'
            '      <parent>base_link</parent>\n'
            f'      <child>{name}</child>\n'
            '    </joint>\n')


def camera_xml(side, y):
    return (f'      <sensor name="{side}" type="camera">\n'
            '        <gz_frame_id>stereo_link</gz_frame_id>\n'
            f'        <pose>0 {y:.6g} 0 0 0 0</pose>\n'
            '        <camera>\n'
            f'          <horizontal_fov>{CAMERA_HFOV}</horizontal_fov>\n'
            '          <image><width>640</width><height>480</height><format>L8</format></image>\n'
            '          <clip><near>0.1</near><far>30</far></clip>\n'
            '          <noise><type>gaussian</type><mean>0.0</mean><stddev>0.007</stddev></noise>\n'
            f'          <camera_info_topic>stereo/{side}/camera_info</camera_info_topic>\n'
            '        </camera>\n'
            '        <always_on>1</always_on>\n'
            '        <update_rate>5</update_rate>\n'
            '        <visualize>false</visualize>\n'
            f'        <topic>stereo/{side}/image_raw</topic>\n'
            '      </sensor>\n')


def single_ray_xml(name, frame, rng, noise, rate, topic=None):
    """Telémetro de un rayo como gpu_lidar (así lo leen PX4 y ros_gz_bridge)."""
    topic_xml = f'        <topic>{topic}</topic>\n' if topic else ''
    one = '<samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle>'
    return (f'      <sensor name="{name}" type="gpu_lidar">\n'
            f'        <gz_frame_id>{frame}</gz_frame_id>\n'
            + topic_xml
            + f'        <update_rate>{rate}</update_rate>\n'
            f'        <ray><scan><horizontal>{one}</horizontal><vertical>{one}</vertical></scan>\n'
            f'          <range><min>{rng[0]}</min><max>{rng[1]}</max><resolution>0.01</resolution></range>\n'
            f'          <noise><type>gaussian</type><mean>0.0</mean><stddev>{noise}</stddev></noise>\n'
            '        </ray>\n'
            '        <always_on>1</always_on>\n'
            '        <visualize>false</visualize>\n'
            '      </sensor>\n')


def sensors_xml(spec):
    """Estéreo IMX219-83 + TF-Luna al frente y el telémetro del flujo hacia abajo.

    Mismos nombres y tópicos que x500_estereo/x500_ideal: el puente, PX4
    (`lidar_sensor_link`/`lidar` = distance_sensor) y stereo_node no cambian.
    Un rayo mira a +x de su link: el de abajo va girado 90° en pitch.
    """
    s = spec['sensores']
    half = s['estereo']['base'] / 2.0
    stereo_body = (f'      <visual name="stereo_visual"><pose>-0.01 0 0 0 0 0</pose>\n'
                   f'        <geometry><box><size>0.01 0.085 0.024</size></box></geometry>'
                   f'{material_xml((0.05, 0.3, 0.1))}\n      </visual>\n'
                   + camera_xml('left', half) + camera_xml('right', -half))
    luna_body = ('      <visual name="tfluna_visual">\n'
                 f'        <geometry><box><size>0.02 0.035 0.021</size></box></geometry>'
                 f'{material_xml((0.1, 0.1, 0.1))}\n      </visual>\n'
                 # Hoja de datos: ±6 cm hasta 3 m (≈ 2σ con σ 3 cm)
                 + single_ray_xml('tfluna', 'tfluna_link', (0.2, 8.0), 0.03, 10, 'tfluna'))
    down_body = single_ray_xml('lidar', 'lidar_sensor_link', (0.08, 30.0), 0.01, 20)
    return (sensor_link_xml('stereo_link', s['estereo']['centro'], SENSOR_MASS['estereo'], stereo_body)
            + sensor_link_xml('tfluna_link', s['tfluna']['centro'], SENSOR_MASS['tfluna'], luna_body)
            + sensor_link_xml('lidar_sensor_link', s['telemetro_abajo']['centro'],
                              SENSOR_MASS['telemetro_abajo'], down_body, (0.0, math.pi / 2.0, 0.0)))


# IMU, barómetro, brújula y GPS: los de x500_base (PX4 los busca en base_link
# con estos nombres). Ruido de los sensores de una Pixhawk 6C.
PX4_SENSORS_XML = '''\
      <sensor name="air_pressure_sensor" type="air_pressure">
        <gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <air_pressure><pressure><noise type="gaussian"><mean>0</mean><stddev>3</stddev></noise></pressure></air_pressure>
      </sensor>
      <sensor name="magnetometer_sensor" type="magnetometer">
        <gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>100</update_rate>
        <magnetometer>
          <x><noise type="gaussian"><stddev>0.0001</stddev></noise></x>
          <y><noise type="gaussian"><stddev>0.0001</stddev></noise></y>
          <z><noise type="gaussian"><stddev>0.0001</stddev></noise></z>
        </magnetometer>
      </sensor>
      <sensor name="imu_sensor" type="imu">
        <gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>250</update_rate>
        <imu>
          <angular_velocity>
            <x><noise type="gaussian"><mean>0.0</mean><stddev>0.0008726646</stddev></noise></x>
            <y><noise type="gaussian"><mean>0.0</mean><stddev>0.0008726646</stddev></noise></y>
            <z><noise type="gaussian"><mean>0.0</mean><stddev>0.0008726646</stddev></noise></z>
          </angular_velocity>
          <linear_acceleration>
            <x><noise type="gaussian"><mean>0.0</mean><stddev>0.00637</stddev></noise></x>
            <y><noise type="gaussian"><mean>0.0</mean><stddev>0.00637</stddev></noise></y>
            <z><noise type="gaussian"><mean>0.0</mean><stddev>0.00686</stddev></noise></z>
          </linear_acceleration>
        </imu>
      </sensor>
      <sensor name="navsat_sensor" type="navsat">
        <gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>30</update_rate>
      </sensor>
'''


def model_sdf(spec):
    name = spec['nombre']
    rotors = ''.join(rotor_xml(spec, i, x, y, turn)
                     for i, (x, y, turn) in enumerate(motor_positions(spec)))
    plugins = ''.join(motor_plugin_xml(spec, i, turn)
                      for i, (_, _, turn) in enumerate(motor_positions(spec)))
    return ('<?xml version="1.0" encoding="UTF-8"?>\n'
            f'<!-- GENERADO por extras/dron_lab/drone_model.py desde {name}.yaml: no editar a mano. -->\n'
            '<sdf version="1.9">\n'
            f'  <model name="{name}">\n'
            + base_link_xml(spec) + rotors + sensors_xml(spec) + plugins
            + '    <!-- Pose exacta: visión externa para PX4 (POSICION=vision) y el flujo emulado -->\n'
            '    <plugin filename="gz-sim-odometry-publisher-system"\n'
            '            name="gz::sim::systems::OdometryPublisher">\n'
            '      <dimensions>3</dimensions>\n'
            '    </plugin>\n'
            '  </model>\n'
            '</sdf>\n')


def model_config(spec):
    phys = motor_physics(spec)
    return ('<?xml version="1.0"?>\n'
            '<model>\n'
            f'  <name>{spec["nombre"]}</name>\n'
            '  <version>1.0</version>\n'
            '  <sdf version="1.9">model.sdf</sdf>\n'
            '  <author><name>ros_map</name></author>\n'
            '  <description>\n'
            f'    Dron del laboratorio: quad X de {spec["masa_total"]:g} kg, motores a '
            f'{spec["motores"]["radio"]:g} m del centro,\n'
            f'    {spec["motores"]["empuje_max_kg"]:g} kg de empuje cada uno '
            f'(empuje/peso {phys["thrust_to_weight"]:.2f}), estéreo IMX219-83 y\n'
            '    TF-Luna al frente, telémetro + flujo óptico abajo. Generado desde\n'
            f'    extras/dron_lab/{spec["nombre"]}.yaml (drone_model.py).\n'
            '  </description>\n'
            '</model>\n')


def airframe(spec):
    """Airframe de PX4 SITL: rcS lo busca por número en etc/init.d-posix/airframes.

    Con un número propio, cambiar de dron hace que PX4 resetee los parámetros
    (SYS_AUTOSTART distinto): no quedan los del x500 guardados en parameters.bson.
    """
    lines = ['#!/bin/sh', '#', f'# @name Gazebo {spec["nombre"]} (dron del laboratorio)', '#',
             '# @type Quadrotor', '#',
             f'# GENERADO por ros_map/extras/dron_lab/drone_model.py desde {spec["nombre"]}.yaml.',
             '# Lo copia scripts/launch_sim_gazebo.sh a build/px4_sitl_default/etc/init.d-posix/airframes.',
             '', '. ${R}etc/init.d/rc.mc_defaults', '',
             'PX4_SIMULATOR=${PX4_SIMULATOR:=gz}',
             'PX4_GZ_WORLD=${PX4_GZ_WORLD:=default}',
             f'PX4_SIM_MODEL=${{PX4_SIM_MODEL:={spec["nombre"]}}}', '',
             'param set-default SIM_GZ_EN 1']
    lines += [f'param set-default {k} {v}' for k, v in px4_params(spec).items()]
    return '\n'.join(lines) + '\n'


def ros_doubles(values):
    """Lista YAML de decimales: ROS rechaza el archivo si una lista mezcla 0 y 0.17."""
    return '[' + ', '.join(repr(round(float(v), 6) + 0.0) for v in values) + ']'


def mapper_overlay(spec):
    """Montaje (FRD) de la cámara izquierda y del TF-Luna, para el mapper."""
    s = spec['sensores']
    left = np.asarray(s['estereo']['centro'], float) + [0.0, s['estereo']['base'] / 2.0, 0.0]
    luna = s['tfluna']['centro']
    return (f'# GENERADO por extras/dron_lab/drone_model.py desde {spec["nombre"]}.yaml:\n'
            '# no editar a mano. Se suma DESPUÉS de mapper_gazebo_stereo.yaml (y de\n'
            '# mapper_gazebo_tfluna.yaml): sólo cambia dónde van los sensores en este dron.\n'
            '# FRD respecto del base_link (= FLU con y y z cambiados de signo).\n'
            '/**:\n'
            '  ros__parameters:\n'
            '    cloud:\n'
            f'      mount_xyz: {ros_doubles(frd(left))}\n'
            '    scan:\n'
            f'      mount_xyz: {ros_doubles(frd(luna))}\n')


def outputs(spec, overlay_suffix='lab'):
    """{ruta: contenido} de todo lo que se genera."""
    name = spec['nombre']
    model_dir = os.path.join(HERE, 'models', name)
    return {
        os.path.join(model_dir, 'model.sdf'): model_sdf(spec),
        os.path.join(model_dir, 'model.config'): model_config(spec),
        os.path.join(HERE, 'airframes', f'{spec["airframe"]}_gz_{name}'): airframe(spec),
        os.path.join(HERE, f'mapper_gazebo_{overlay_suffix}.yaml'): mapper_overlay(spec),
    }


def summary(spec):
    mass, com, tensor = composite_inertia(body_parts(spec))
    phys = motor_physics(spec)
    return '\n'.join([
        f'{spec["nombre"]}: {spec["masa_total"]:g} kg (base_link {mass:.3f} kg + hélices y sensores)',
        f'  centro de masa (FLU, desde el cruce de brazos): {fmt(com)} m',
        f'  inercia Ixx Iyy Izz: {tensor[0, 0]:.3f} {tensor[1, 1]:.3f} {tensor[2, 2]:.3f} kg·m²',
        f'  motorConstant {phys["motor_constant"]:.4g}, empuje/peso {phys["thrust_to_weight"]:.2f}',
        f'  vuelo estacionario: {phys["hover_omega"]:.0f} rad/s, MPC_THR_HOVER {phys["hover_throttle"]:.2f}',
    ])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--dron', default='dron_lab', help='ficha en extras/dron_lab (sin .yaml)')
    parser.add_argument('--check', action='store_true', help='no escribe: falla si algo está viejo')
    parser.add_argument('--resumen', action='store_true', help='masa, inercia y empuje')
    args = parser.parse_args(argv)
    spec = load_spec(args.dron)
    if args.resumen:
        print(summary(spec))
        return 0
    stale = []
    for path, text in outputs(spec).items():
        old = open(path, encoding='utf-8').read() if os.path.isfile(path) else None
        if old == text:
            continue
        stale.append(path)
        if not args.check:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write(text)
            print(f'escrito {os.path.relpath(path, HERE)}')
    if args.check and stale:
        print('desactualizado (python3 extras/dron_lab/drone_model.py):\n  ' + '\n  '.join(stale))
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
