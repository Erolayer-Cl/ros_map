"""El mundo de Gazebo generado desde un escenario: XML válido, marcos y plugins.

Sin Gazebo: se parsea el SDF y se compara la geometría con el escenario.
(Con Gazebo Harmonic, la nube del lidar de x500_lidar3d en este mundo se
probó a mano: ver docs/gazebo.md §5.)
"""
import math
import os
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(os.path.dirname(HERE))
for package in ('uav_sim', 'uav_mission', 'uav_wall_mapping'):
    sys.path.insert(0, os.path.join(SRC, package))

from uav_sim.gazebo_world import (NED_TO_ENU, TEXTURE_MODEL, TEXTURES, WORLD_PLUGINS,  # noqa: E402
                                  rotation_to_rpy,
                                  rpy_to_rotation, scenario_to_sdf, world_name_for)
from uav_sim.scenario import list_scenarios, load_scenario  # noqa: E402

GAZEBO_DIR = os.path.join(SRC, 'uav_sim', 'gazebo')


def _pose(model):
    return [float(v) for v in model.find('pose').text.split()]


class GazeboWorldTest(unittest.TestCase):

    def test_todos_los_escenarios_son_xml_valido(self):
        for name in list_scenarios():
            root = ET.fromstring(scenario_to_sdf(name).encode('utf-8'))
            world = root.find('world')
            self.assertEqual(world.get('name'), world_name_for(name))
            names = [m.get('name') for m in world.findall('model')]
            self.assertEqual(len(names), len(set(names)), f'{name}: nombres de modelo repetidos')
            scenario = load_scenario(name)
            self.assertEqual(len(names), len(scenario.boxes) + len(scenario.cylinders) + 1, name)

    def test_plugins_de_px4(self):
        world = ET.fromstring(scenario_to_sdf('15_casa_cerrada').encode()).find('world')
        plugins = {p.get('name') for p in world.findall('plugin')}
        for _, plugin, _ in WORLD_PLUGINS:
            self.assertIn(plugin, plugins)
        self.assertIsNotNone(world.find('spherical_coordinates'))
        sensors = [p for p in world.findall('plugin') if p.get('name') == 'gz::sim::systems::Sensors']
        self.assertEqual(sensors[0].find('render_engine').text, 'ogre2')

    def test_rpy_ida_y_vuelta(self):
        rng = np.random.default_rng(1)
        for _ in range(50):
            r, p, y = rng.uniform(-math.pi, math.pi), rng.uniform(-1.5, 1.5), rng.uniform(-math.pi, math.pi)
            np.testing.assert_allclose(rpy_to_rotation(*rotation_to_rpy(rpy_to_rotation(r, p, y))),
                                       rpy_to_rotation(r, p, y), atol=1e-9)
        self.assertAlmostEqual(np.linalg.det(NED_TO_ENU), 1.0)

    def test_pared_norte_va_a_y_en_enu(self):
        # Pared a 17 m al norte (n=17), de e=-7 a e=7: en Gazebo (ENU) es y=17,
        # larga en x. El largo local (size x) tiene que quedar sobre el eje x mundo.
        world = ET.fromstring(scenario_to_sdf('06_habitacion').encode()).find('world')
        models = {m.get('name'): m for m in world.findall('model')}
        wall = models['pared_2']
        x, y, z, roll, pitch, yaw = _pose(wall)
        self.assertAlmostEqual(x, 0.0, places=3)
        self.assertAlmostEqual(y, 17.0, places=3)
        self.assertAlmostEqual(z, 2.0, places=3)        # alto 4 m apoyado en el piso
        size = [float(v) for v in wall.find('link/collision/geometry/box/size').text.split()]
        axis = rpy_to_rotation(roll, pitch, yaw) @ np.array([1.0, 0.0, 0.0])
        self.assertAlmostEqual(abs(axis[0]), 1.0, places=6)   # el largo va a lo largo de x (este)
        self.assertAlmostEqual(size[0], 14.0, places=3)
        up = rpy_to_rotation(roll, pitch, yaw) @ np.array([0.0, 0.0, 1.0])
        self.assertAlmostEqual(abs(up[2]), 1.0, places=6)     # vertical

    def test_pared_inclinada_conserva_la_base(self):
        # La pared inclinada del caso 7: la cara inferior tiene que tocar el piso (z ~ 0).
        scenario = load_scenario('07_pared_inclinada')
        world = ET.fromstring(scenario_to_sdf(scenario).encode()).find('world')
        models = [m for m in world.findall('model') if m.get('name') != 'piso']
        for model, box in zip(models, scenario.boxes):
            x, y, z, roll, pitch, yaw = _pose(model)
            size = np.array([float(v) for v in model.find('link/collision/geometry/box/size').text.split()])
            rot = rpy_to_rotation(roll, pitch, yaw)
            corners = np.array([[sx, sy, sz] for sx in (-.5, .5) for sy in (-.5, .5) for sz in (-.5, .5)]) * size
            world_z = (corners @ rot.T)[:, 2] + z
            # mismas esquinas que en el escenario (NED), pasadas a ENU
            ned = (corners @ box.rotation().T) + box.center
            np.testing.assert_allclose(np.sort(world_z), np.sort(-ned[:, 2]), atol=1e-3)

    def test_mundos_incluidos_al_dia(self):
        # Los .sdf versionados tienen que coincidir con lo que genera el YAML.
        for scenario in ('15_casa_cerrada', '06_habitacion', '16_casa_obstaculos',
                         '17_sala_pared_lisa', '18_casa_obstaculos_movidos'):
            path = os.path.join(GAZEBO_DIR, 'worlds', world_name_for(scenario) + '.sdf')
            with open(path, encoding='utf-8') as fh:
                self.assertEqual(fh.read(), scenario_to_sdf(scenario),
                                 f'{path} desactualizado: python3 -m uav_sim.gazebo_world '
                                 f'--escenario {scenario} -o {path}')

    def test_modelo_lidar(self):
        root = ET.parse(os.path.join(GAZEBO_DIR, 'models', 'x500_lidar3d', 'model.sdf')).getroot()
        sensor = root.find('model/link/sensor')
        self.assertEqual(sensor.get('type'), 'gpu_lidar')
        self.assertEqual(sensor.find('topic').text, 'lidar')
        pose = [float(v) for v in root.find("model/link[@name='lidar_link']/pose").text.split()]
        # mapper_gazebo_lidar.yaml: mount_xyz FRD (0, 0, -0.15) = 0.15 m arriba
        self.assertEqual(pose[:3], [0.0, 0.0, 0.15])
        import yaml
        cfg_path = os.path.join(SRC, 'uav_wall_mapping', 'config', 'mapper_gazebo_lidar.yaml')
        with open(cfg_path, encoding='utf-8') as fh:
            cloud = yaml.safe_load(fh)['/**']['ros__parameters']['cloud']
        self.assertEqual(cloud['mount_xyz'], [0.0, 0.0, -0.15])
        self.assertEqual(cloud['axes'], ['flu'])

    def test_modelos_publican_odometria(self):
        # POSICION=vision: el EKF de PX4 usa la odometría de Gazebo; sin el
        # plugin el dron no tiene posición y no despega.
        for name in ('x500_lidar3d', 'x500_depth_vio', 'x500_ideal', 'x500_estereo'):
            root = ET.parse(os.path.join(GAZEBO_DIR, 'models', name, 'model.sdf')).getroot()
            model = root.find('model')
            self.assertEqual(model.get('name'), name)
            plugins = [p.get('name') for p in model.findall('plugin')]
            self.assertIn('gz::sim::systems::OdometryPublisher', plugins, name)

    def test_modelo_estereo(self):
        # Dos cámaras a 60 mm (IMX219-83) y el montaje de mapper_gazebo_stereo.yaml.
        import yaml
        root = ET.parse(os.path.join(GAZEBO_DIR, 'models', 'x500_estereo', 'model.sdf')).getroot()
        link = root.find("model/link[@name='stereo_link']")
        base = np.array([float(v) for v in link.find('pose').text.split()[:3]])
        cams = {s.get('name'): s for s in link.findall('sensor')}
        self.assertEqual(set(cams), {'left', 'right'})
        ys = {}
        for side, cam in cams.items():
            self.assertEqual(cam.get('type'), 'camera')
            self.assertEqual(cam.find('topic').text, f'stereo/{side}/image_raw')
            self.assertAlmostEqual(float(cam.find('camera/horizontal_fov').text), 1.274)
            ys[side] = float(cam.find('pose').text.split()[1])
        self.assertAlmostEqual(ys['left'] - ys['right'], 0.06)      # base 60 mm
        cfg_path = os.path.join(SRC, 'uav_wall_mapping', 'config', 'mapper_gazebo_stereo.yaml')
        with open(cfg_path, encoding='utf-8') as fh:
            cloud = yaml.safe_load(fh)['/**']['ros__parameters']['cloud']
        left_flu = base + [0.0, ys['left'], 0.0]
        np.testing.assert_allclose(cloud['mount_xyz'], [left_flu[0], -left_flu[1], -left_flu[2]])
        self.assertEqual(cloud['axes'], ['optical'])

    def test_texturas(self):
        # Sin textura la estéreo no ve: las paredes llevan una, salvo las lisas.
        world = ET.fromstring(scenario_to_sdf('17_sala_pared_lisa')).find('world')
        scenario = load_scenario('17_sala_pared_lisa')
        smooth = sum(1 for b in scenario.boxes if b.smooth)
        self.assertGreater(smooth, 0)
        textured = plain = 0
        for model in world.findall('model'):
            if model.get('name') == 'piso':
                continue
            if model.find('.//albedo_map') is not None:
                textured += 1
            else:
                plain += 1
        self.assertEqual(plain, smooth)
        self.assertGreater(textured, 0)
        for tex in TEXTURES:
            self.assertTrue(os.path.exists(os.path.join(GAZEBO_DIR, 'models', TEXTURE_MODEL,
                                                        tex + '.png')))


if __name__ == '__main__':
    unittest.main()
