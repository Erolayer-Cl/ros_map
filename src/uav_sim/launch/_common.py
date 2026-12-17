"""Piezas compartidas por los launch de simulación (no es un launch en sí)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from uav_mission import sala as sala_cfg
from uav_sim.scenario import load_scenario, mission_overrides


def load_sala(path):
    """config/sala.yaml validado (None si path vacío). Con errores no arranca nada."""
    if not path:
        return None
    cfg = sala_cfg.load(path)
    errors = sala_cfg.problems(cfg)
    if errors:
        raise RuntimeError(f'{path}:\n  - ' + '\n  - '.join(errors))
    return cfg


def with_sala(cfg, overrides):
    """Overrides de la misión: sala.yaml de base y lo del escenario encima.

    En simulación el escenario manda en lo que define (área, altura y sus
    `parametros`): son parte de su geometría y de lo que verifica la prueba.
    """
    if cfg is None:
        return overrides
    out = sala_cfg.mission_params(cfg, area=overrides.get('map_mission.area'))
    if 'map_mission.altitude' in overrides:
        out['takeoff_altitude'] = overrides['map_mission.altitude']
        out['route.altitude'] = overrides['map_mission.altitude']
    out.update(overrides)
    return out


def sala_panel(cfg):
    """{'port', 'https', 'token'} del panel según sala.yaml."""
    return sala_cfg.panel_params(cfg)


def scenario_mission(scenario_name, mission):
    """(tipo de misión, overrides) para un escenario; mission vacío = el del escenario."""
    if not scenario_name:
        return mission, {}
    scenario = load_scenario(scenario_name)
    kind = mission or scenario.mission.get('tipo', 'mapeo')
    return kind, mission_overrides(scenario, kind)


def mapper_node(config_name='mapper_unreal.yaml', extra=None):
    """`config_name`: un perfil de uav_wall_mapping/config o varios (los
    siguientes pisan al primero)."""
    names = [config_name] if isinstance(config_name, str) else list(config_name)
    share = os.path.join(get_package_share_directory('uav_wall_mapping'), 'config')
    configs = [os.path.join(share, name) for name in names]
    return Node(package='uav_wall_mapping', executable='mapper_node', name='mapper_node',
                output='screen', parameters=configs + ([extra] if extra else []))


def mission_node(overrides, auto_start=''):
    config = os.path.join(get_package_share_directory('uav_mission'), 'config', 'mission.yaml')
    params = dict(overrides)
    params['auto_start'] = auto_start
    return Node(package='uav_mission', executable='mission_node', name='mission_node',
                output='screen', parameters=[config, params])


def dashboard_node(port, source, scenario='', sensor='', overrides=None, extra=None):
    """Panel de control (uav_dashboard, HTTPS por defecto); None si port <= 0."""
    if int(port) <= 0:
        return None
    area = [float(v) for v in (overrides or {}).get('map_mission.area', [])]
    params = {'port': int(port), 'info.source': source, 'info.scenario': scenario,
              'info.sensor': sensor, 'info.area': area if len(area) == 4 else [0.0]}
    params.update(extra or {})
    return Node(package='uav_dashboard', executable='dashboard_node', name='dashboard_node',
                output='screen', parameters=[params])
