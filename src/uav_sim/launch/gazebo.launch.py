"""Stack con Gazebo (Harmonic) + PX4 SITL: puente gz->ROS, mapper, misión y panel.

Gazebo, PX4 SITL y el agente uXRCE-DDS se arrancan aparte (scripts/launch_sim_gazebo.sh
lo hace todo junto; PX4 con UXRCE_DDS_SYNCT=0, ver docs/gazebo.md §5). Esto
lanza la parte ROS, con use_sim_time:

    ros2 launch uav_sim gazebo.launch.py escenario:=15_casa_cerrada sensor:=lidar
    # y abrir https://localhost:8443/ -> "Mapear sala"

Normalmente se usa a través de `rmap sim`, que pasa sala:=config/sala.yaml.

Argumentos:
- escenario: el YAML del que salió el mundo (área y altura de la misión).
- sensor: 'ideal' (x500_ideal: cámara + flujo óptico + TF-Luna, el de docs/dron-minimo.md) |
  'actual' / 'actual_tfluna' (x500_estereo: estéreo pasiva IMX219-83, nube por
  stereo_node; con o sin el TF-Luna en el mapper) | 'lidar' (x500_lidar3d, 360°) |
  'camara' o 'depth' (x500_depth_vio = x500_depth de PX4 + odometría, cámara al frente).
- mapper_extra: un YAML más para el mapper, con ruta absoluta, que va al final y
  pisa al perfil del sensor. Lo usa un dron de extras/ (otro montaje de sensores).
- auto: arrancar sola la misión del escenario.
- panel_port: puerto del panel (0 = sin panel).
- sala: config/sala.yaml (altura, velocidad, tamaño del dron, panel); el área es la del escenario.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _common import (dashboard_node, load_sala, mapper_node, mission_node,  # noqa: E402
                     sala_panel, scenario_mission, with_sala)

from uav_mission import sala as sala_cfg  # noqa: E402
from uav_mission.sala import SIM_FLOW, SIM_OVERLAYS, SIM_SENSORS, SIM_STEREO  # noqa: E402

SENSORS = dict(SIM_SENSORS)
SENSORS['depth'] = SENSORS['camara']
# Instancia que crea PX4 SITL: <PX4_SIM_MODEL sin gz_>_<instancia>. Sólo hace
# falta para los que llevan flujo óptico (sus tópicos de Gazebo van por modelo).
FLOW_MODELS = {'ideal': 'x500_ideal_0'}
TFLUNA_BRIDGE = '/tfluna@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'


def _flow_sensors(world, sim_time, model):
    """Puente de la pose y del telémetro hacia abajo, y el flujo óptico
    emulado con ellos (uav_sim/flow_sensor.py): el plugin de PX4 necesita OpenCV."""
    odom = f'/model/{model}/odometry'
    down = f'/world/{world}/model/{model}/link/lidar_sensor_link/sensor/lidar/scan'
    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge_flujo',
             output='screen', parameters=[sim_time],
             arguments=[f'{odom}@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                        f'{down}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
             remappings=[(odom, '/gz/ideal/odometry'), (down, '/gz/ideal/range_down')]),
        Node(package='uav_sim', executable='flow_sensor_sim', name='flow_sensor_sim',
             output='screen',
             parameters=[dict(sim_time, odom_topic='/gz/ideal/odometry',
                              range_topic='/gz/ideal/range_down')]),
    ]


def _tfluna_bridge(sim_time):
    """TF-Luna del dron ideal (los de la estéreo van en _stereo_sensors)."""
    return Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge_ideal',
                output='screen', parameters=[sim_time], arguments=[TFLUNA_BRIDGE],
                remappings=[('/tfluna', '/gz/tfluna/scan')])


def _stereo_sensors(sim_time):
    """Dron actual: puente de las dos imágenes + TF-Luna, y la nube por SGBM."""
    topics = []
    for side in ('left', 'right'):
        topics += [f'/stereo/{side}/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                   f'/stereo/{side}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge_estereo',
             output='screen', parameters=[sim_time],
             arguments=topics + [TFLUNA_BRIDGE],
             remappings=[('/tfluna', '/gz/tfluna/scan')]),
        Node(package='uav_wall_mapping', executable='stereo_node', name='stereo_node',
             output='screen',
             parameters=[dict(sim_time, left_topic='/stereo/left/image_raw',
                              right_topic='/stereo/right/image_raw',
                              left_info_topic='/stereo/left/camera_info', baseline=0.06,
                              # Las cámaras del modelo ya van a 5 Hz (lo que da SGBM): el
                              # tope por reloj de pared sólo descartaba cuadros con jitter.
                              max_rate=10.0)]),
    ]


POSITION_LABELS = {'vision': 'visión (pose de Gazebo, como VIO)', 'flujo': 'flujo óptico + telémetro',
                   'gps': 'GPS simulado'}


def _setup(context):
    scenario = LaunchConfiguration('escenario').perform(context)
    sensor = LaunchConfiguration('sensor').perform(context)
    if sensor not in SENSORS:
        raise RuntimeError(f"sensor:={sensor!r}: tiene que ser {' o '.join(SENSORS)}")
    config, sensor_label = SENSORS[sensor]
    config = (config,) + SIM_OVERLAYS.get(sensor, ())
    # Ruta absoluta: os.path.join(share, '/abs') la deja tal cual en mapper_node().
    extra = LaunchConfiguration('mapper_extra').perform(context)
    if extra:
        config += (os.path.abspath(extra),)
    kind, overrides = scenario_mission(scenario, LaunchConfiguration('mision').perform(context))
    cfg = load_sala(LaunchConfiguration('sala').perform(context))
    overrides = with_sala(cfg, overrides)
    # Probar con GPS simulado es a propósito: ahí no rige la regla de sitio
    # cerrado (si no, la misión no despegaría).
    if LaunchConfiguration('posicion').perform(context) == 'gps':
        overrides['nav.indoor'] = False
    auto = LaunchConfiguration('auto').perform(context).lower() in ('1', 'true', 'si', 'sí')
    port = int(LaunchConfiguration('panel_port').perform(context))
    panel_extra = {}
    if cfg is not None:
        panel_extra = sala_panel(cfg)
        port = panel_extra.pop('port')
    bridge = os.path.join(get_package_share_directory('uav_sim'), 'gazebo', 'bridge.yaml')
    # Reloj simulado en todos los nodos: PX4 SITL (UXRCE_DDS_SYNCT=0) y la nube de
    # Gazebo vienen en tiempo simulado; /clock lo puentea gz_bridge.
    sim_time = {'use_sim_time': True}
    actions = [Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
                    output='screen', parameters=[{'config_file': bridge}])]
    if sensor in SIM_FLOW:
        from uav_sim.gazebo_world import world_name_for
        actions.extend(_flow_sensors(world_name_for(scenario), sim_time, FLOW_MODELS[sensor]))
    if sensor == 'ideal':
        actions.append(_tfluna_bridge(sim_time))
    elif sensor in SIM_STEREO:
        actions.extend(_stereo_sensors(sim_time))
    # stack:=false: sólo simulador y sensores. Lo usa `PX4_SITL=1 rmap hitl`
    # para ensayar las pruebas físicas con el mismo launch que el dron real.
    if LaunchConfiguration('stack').perform(context).lower() == 'false':
        return actions
    mapper_extra = dict(sim_time, map_prefix=scenario or 'mapa',
                        **(sala_cfg.mapper_params(cfg) if cfg is not None else {}))
    actions += [mapper_node(config, mapper_extra),
                mission_node(dict(overrides, **sim_time), kind if auto else '')]
    panel_extra['info.position'] = POSITION_LABELS.get(
        LaunchConfiguration('posicion').perform(context), '')
    panel = dashboard_node(port, 'Gazebo + PX4 SITL', scenario, sensor_label, overrides, panel_extra)
    if panel is not None:
        actions.append(panel)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('escenario', default_value='15_casa_cerrada',
                              description='escenario de src/uav_sim/scenarios (el mundo .sdf sale de acá)'),
        DeclareLaunchArgument('sensor', default_value='lidar', description="'ideal' | 'actual' | 'actual_tfluna' | 'lidar' | 'camara'"),
        DeclareLaunchArgument('mapper_extra', default_value='',
                              description='YAML extra del mapper (ruta absoluta; lo usan los drones de extras/)'),
        DeclareLaunchArgument('posicion', default_value='',
                              description="fuente de posición de PX4 (sólo para mostrar): vision | flujo | gps"),
        DeclareLaunchArgument('mision', default_value='',
                              description="'mapeo' | 'waypoints' (vacío = el del escenario)"),
        DeclareLaunchArgument('auto', default_value='false',
                              description='arrancar la misión sola, sin el panel ni el servicio'),
        DeclareLaunchArgument('panel_port', default_value='8443',
                              description='puerto del panel (0 = sin panel); sala:= lo pisa'),
        DeclareLaunchArgument('sala', default_value='',
                              description='config/sala.yaml (vacío = valores de los YAML de cada paquete)'),
        DeclareLaunchArgument('stack', default_value='true',
                              description='false = sólo puente y sensores (sin mapper, misión ni panel)'),
        OpaqueFunction(function=_setup),
    ])
