"""Dron real (Jetson): mapper, misión y panel con config/sala.yaml.

    ros2 launch uav_sim dron.launch.py sala:=/ruta/a/config/sala.yaml
    # normalmente: rmap drone (además arranca el agente uXRCE-DDS por serie)

Argumentos:
    sala      config/sala.yaml (obligatorio)
    etapa     una etapa de las pruebas físicas (`rmap hitl <etapa>`, ver
              uav_mission/hitl.py). Aplica sus límites a la misión y, en las
              etapas sin vuelo autónomo (banco, a_mano, manual), NO lanza la
              misión: nadie le manda setpoints a PX4.
    repetir   true = reproducir una grabación (`rmap replay`): sólo
              mapper y panel, con el reloj de la grabación (use_sim_time).
    perfil    archivos del perfil del mapper separados por coma (vacío = el de
              sala.yaml). `rmap replay` pasa el que usó la prueba.
    simulado  true = ensayo contra PX4 SITL + Gazebo (`PX4_SITL=1 rmap hitl`):
              el perfil del mapper del dron simulado y el reloj de Gazebo.

Está en uav_sim porque comparte las piezas de _common.py con los launch de
simulación; no levanta nada simulado.

Arranca el driver del TF-Luna (`tfluna_node`, en `dron.puerto_telemetro`)
cuando `dron.telemetro: tfluna`, salvo al repetir (la grabación ya trae
`/tfluna/range`) o en el ensayo simulado (Gazebo lo publica).

NO arranca la cámara ni el cálculo de profundidad: eso depende del driver
(p. ej. isaac_ros_argus_camera + stereo_image_proc / Isaac ROS ESS para la
IMX219-83) y tiene que publicar la nube que espera el perfil del sensor
(`cloud.topics` en src/uav_wall_mapping/config/mapper_<sensor>.yaml).

La misión NO despega sola: espera "Mapear sala" en el panel (o
`ros2 service call /mission/map std_srvs/srv/Trigger`). Desde ahí es autónoma:
explora, escanea, vuelve y aterriza. Fuera de una etapa se puede mapear o volar
una ruta sobre un mapa guardado (validada sobre espacio libre conocido); la
misión por waypoints (sus valores por defecto van a 15 m) queda bloqueada.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _common import dashboard_node, load_sala, mapper_node, mission_node, sala_panel  # noqa: E402
from uav_mission import hitl  # noqa: E402
from uav_mission import sala as sala_cfg  # noqa: E402


def _rangefinder_driver(cfg):
    """El nodo que publica el telémetro frontal real (lista vacía si no hay)."""
    if cfg['dron']['telemetro'] != 'tfluna':
        return []
    return [Node(package='uav_wall_mapping', executable='tfluna_node', name='tfluna_node',
                 output='screen',
                 parameters=[{'port': cfg['dron']['puerto_telemetro'],
                              'topic': '/tfluna/range'}])]


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    cfg = load_sala(arg('sala'))
    if cfg is None:
        raise RuntimeError('dron.launch.py necesita sala:=config/sala.yaml')
    stage = arg('etapa')
    if stage and stage not in hitl.STAGES:
        raise RuntimeError(f'etapa "{stage}" no existe: {" | ".join(hitl.ORDER)}')
    replay = arg('repetir').lower() == 'true'
    simulated = arg('simulado').lower() == 'true'

    if simulated:
        config, sensor_label = sala_cfg.mapper_profile(cfg, 'sim')
        config = (config,) + sala_cfg.SIM_OVERLAYS.get(cfg['simulacion']['dron'], ())
    else:
        config = sala_cfg.drone_mapper_configs(cfg)
        sensor_label = sala_cfg.mapper_profile(cfg, 'dron')[1]
        if cfg['dron']['telemetro'] != 'ninguno':
            sensor_label += f" + {cfg['dron']['telemetro']}"
    if arg('perfil'):
        config = tuple(arg('perfil').split(','))
        sensor_label = ' + '.join(config)
    overrides = sala_cfg.mission_params(cfg)
    overrides['allowed_missions'] = 'mapeo,ruta'   # uso normal: "Mapear sala" y "Volar ruta"
    if stage:
        overrides = hitl.mission_overrides(stage, overrides)
    launch_mission = not replay and (not stage or hitl.STAGES[stage]['mision'])
    if launch_mission and not simulated:
        # Doble seguro: rmap ya lo revisa antes de arrancar el agente.
        problems = sala_cfg.autonomous_flight_problems(cfg)
        if problems:
            raise RuntimeError('el dron no puede volar solo:\n  - ' + '\n  - '.join(problems))

    use_sim_time = replay or simulated      # el reloj de la grabación o el de Gazebo
    clock = {'use_sim_time': True} if use_sim_time else None
    actions = [mapper_node(config, dict(clock or {}, **sala_cfg.mapper_params(cfg)))]
    if not (replay or simulated):
        actions += _rangefinder_driver(cfg)
    if launch_mission:
        actions.append(mission_node(dict(overrides, **(clock or {})), ''))

    panel = sala_panel(cfg)
    port = panel.pop('port')
    panel['info.stage'] = stage
    if use_sim_time:
        panel['use_sim_time'] = True
    if replay:
        panel['allow_commands'] = False      # repetir sólo mira: no hay dron
    source = ('grabación (repetir)' if replay else
              'ensayo en PX4 SITL' if simulated else 'dron real (PX4 por uXRCE-DDS)')
    node = dashboard_node(port, source, '', sensor_label, overrides, panel)
    return actions + ([node] if node is not None else [])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sala', default_value='', description='config/sala.yaml'),
        DeclareLaunchArgument('etapa', default_value='', description=' | '.join(hitl.ORDER)),
        DeclareLaunchArgument('repetir', default_value='false', description='true: sólo mapper + panel'),
        DeclareLaunchArgument('perfil', default_value='', description='perfil(es) del mapper, con coma'),
        DeclareLaunchArgument('simulado', default_value='false', description='true: contra PX4 SITL + Gazebo'),
        OpaqueFunction(function=_setup),
    ])
