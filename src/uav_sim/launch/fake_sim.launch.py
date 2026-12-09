"""Stack completo SIN Unreal ni GPU: PX4 + lidar falsos, mapper y misión.

    ros2 launch uav_sim fake_sim.launch.py escenario:=06_habitacion
    ros2 service call /mission/map std_srvs/srv/Trigger

    # o que arranque sola la misión que propone el escenario:
    ros2 launch uav_sim fake_sim.launch.py escenario:=05_trampa_U auto:=true

Panel de control: https://localhost:8443/ (panel_port:=0 lo apaga).
Normalmente se usa a través de `./sala.sh falso` (pasa sala:=config/sala.yaml).
También: foxglove_bridge (ros2 launch foxglove_bridge foxglove_bridge_launch.xml)
y en Foxglove los paneles 3D (/map, /walls/markers, /fake_world/markers,
/map/cloud, /mission/path) y Plot de /mission/status.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _common import (dashboard_node, load_sala, mapper_node, mission_node,  # noqa: E402
                     sala_panel, scenario_mission, with_sala)


def _setup(context):
    scenario = LaunchConfiguration('escenario').perform(context)
    kind, overrides = scenario_mission(scenario, LaunchConfiguration('mision').perform(context))
    cfg = load_sala(LaunchConfiguration('sala').perform(context))
    overrides = with_sala(cfg, overrides)
    port = LaunchConfiguration('panel_port').perform(context)
    panel_extra = sala_panel(cfg) if cfg is not None else {}
    port = panel_extra.pop('port', port)
    auto = LaunchConfiguration('auto').perform(context).lower() in ('1', 'true', 'si', 'sí')
    pitch = float(LaunchConfiguration('lidar_pitch').perform(context))
    lidar_rpy = [0.0, pitch, 0.0]
    actions = [
        Node(package='uav_sim', executable='fake_px4_world', name='fake_px4_world', output='screen',
             parameters=[{'escenario': scenario, 'lidar.mount_rpy_deg': lidar_rpy}]),
        mapper_node('mapper_unreal.yaml', {'cloud.mount_rpy_deg': lidar_rpy}),
        mission_node(overrides, kind if auto else ''),
    ]
    panel = dashboard_node(port, 'PX4 + lidar falsos (fake_px4_world)', scenario, 'lidar simulado',
                           overrides, panel_extra)
    return actions + ([panel] if panel is not None else [])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('escenario', default_value='06_habitacion',
                              description='escenario de src/uav_sim/scenarios'),
        DeclareLaunchArgument('mision', default_value='',
                              description="'mapeo' | 'waypoints' (vacío = el del escenario)"),
        DeclareLaunchArgument('auto', default_value='false',
                              description='arrancar la misión sola, sin llamar al servicio'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0',
                              description='inclinación del lidar en grados (negativo = hacia abajo)'),
        DeclareLaunchArgument('panel_port', default_value='8443',
                              description='puerto del panel (0 = sin panel); sala:= lo pisa'),
        DeclareLaunchArgument('sala', default_value='',
                              description='config/sala.yaml (vacío = valores de los YAML de cada paquete)'),
        OpaqueFunction(function=_setup),
    ])
