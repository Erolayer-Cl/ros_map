"""Stack con Gazebo (Harmonic) + PX4 SITL: puente gz->ROS, mapper, misión y panel.

Gazebo, PX4 SITL y el agente uXRCE-DDS se arrancan aparte (launch_sim_gazebo.sh
lo hace todo junto; PX4 con UXRCE_DDS_SYNCT=0, ver docs/gazebo.md §5). Esto
lanza la parte ROS, con use_sim_time:

    ros2 launch uav_sim gazebo.launch.py escenario:=15_casa_cerrada sensor:=lidar
    # y abrir https://localhost:8443/ -> "Mapear sala"

Normalmente se usa a través de `./sala.sh gazebo`, que pasa sala:=config/sala.yaml.

Argumentos:
- escenario: el YAML del que salió el mundo (área y altura de la misión).
- sensor: 'lidar' (x500_lidar3d, 360°) | 'camara' o 'depth' (x500_depth_vio = x500_depth de PX4 + odometría, cámara al frente).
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

SENSORS = {
    'lidar': ('mapper_gazebo_lidar.yaml', 'lidar 3D (x500_lidar3d)'),
    'depth': ('mapper_gazebo_depth.yaml', 'cámara de profundidad (x500_depth_vio)'),
}
SENSORS['camara'] = SENSORS['depth']


def _setup(context):
    scenario = LaunchConfiguration('escenario').perform(context)
    sensor = LaunchConfiguration('sensor').perform(context)
    if sensor not in SENSORS:
        raise RuntimeError(f"sensor:={sensor!r}: tiene que ser {' o '.join(SENSORS)}")
    config, sensor_label = SENSORS[sensor]
    kind, overrides = scenario_mission(scenario, LaunchConfiguration('mision').perform(context))
    cfg = load_sala(LaunchConfiguration('sala').perform(context))
    overrides = with_sala(cfg, overrides)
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
    actions = [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
             output='screen', parameters=[{'config_file': bridge}]),
        mapper_node(config, sim_time),
        mission_node(dict(overrides, **sim_time), kind if auto else ''),
    ]
    panel = dashboard_node(port, 'Gazebo + PX4 SITL', scenario, sensor_label, overrides, panel_extra)
    if panel is not None:
        actions.append(panel)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('escenario', default_value='15_casa_cerrada',
                              description='escenario de src/uav_sim/scenarios (el mundo .sdf sale de acá)'),
        DeclareLaunchArgument('sensor', default_value='lidar', description="'lidar' | 'camara'"),
        DeclareLaunchArgument('mision', default_value='',
                              description="'mapeo' | 'waypoints' (vacío = el del escenario)"),
        DeclareLaunchArgument('auto', default_value='false',
                              description='arrancar la misión sola, sin el panel ni el servicio'),
        DeclareLaunchArgument('panel_port', default_value='8443',
                              description='puerto del panel (0 = sin panel); sala:= lo pisa'),
        DeclareLaunchArgument('sala', default_value='',
                              description='config/sala.yaml (vacío = valores de los YAML de cada paquete)'),
        OpaqueFunction(function=_setup),
    ])
