"""Dron real (Jetson): mapper, misión y panel con config/sala.yaml.

    ros2 launch uav_sim dron.launch.py sala:=/ruta/a/config/sala.yaml
    # normalmente: ./sala.sh dron (además arranca el agente uXRCE-DDS por serie)

Está en uav_sim porque comparte las piezas de _common.py con los launch de
simulación; no levanta nada simulado.

NO arranca la cámara ni el cálculo de profundidad: eso depende del driver
(p. ej. isaac_ros_argus_camera + stereo_image_proc / Isaac ROS ESS para la
IMX219-83) y tiene que publicar la nube que espera el perfil del sensor
(`cloud.topics` en src/uav_wall_mapping/config/mapper_<sensor>.yaml).

La misión NO despega sola: espera "Mapear sala" en el panel (o
`ros2 service call /mission/map std_srvs/srv/Trigger`). Desde ahí es autónoma:
explora, escanea, vuelve y aterriza.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _common import dashboard_node, load_sala, mapper_node, mission_node, sala_panel  # noqa: E402
from uav_mission import sala as sala_cfg  # noqa: E402


def _setup(context):
    path = LaunchConfiguration('sala').perform(context)
    cfg = load_sala(path)
    if cfg is None:
        raise RuntimeError('dron.launch.py necesita sala:=config/sala.yaml')
    config, sensor_label = sala_cfg.mapper_profile(cfg, 'dron')
    overrides = sala_cfg.mission_params(cfg)
    panel = sala_panel(cfg)
    port = panel.pop('port')
    actions = [mapper_node(config), mission_node(overrides, '')]
    node = dashboard_node(port, 'dron real (PX4 por uXRCE-DDS)', '', sensor_label, overrides, panel)
    return actions + ([node] if node is not None else [])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sala', default_value='', description='config/sala.yaml'),
        OpaqueFunction(function=_setup),
    ])
