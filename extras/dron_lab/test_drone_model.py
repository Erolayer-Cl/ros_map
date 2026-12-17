"""Modelo del dron del laboratorio (drone_model.py): física y archivos al día.

    python3 -m unittest discover -s extras/dron_lab -p 'test_*.py'
"""

import math
import os
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import drone_model as dm  # noqa: E402

SPEC = dm.load_spec('dron_lab')


class TestInercia(unittest.TestCase):

    def test_caja_sola(self):
        part = dm.Part('c', 12.0, 'box', (1.0, 2.0, 3.0), (0, 0, 0))
        mass, com, tensor = dm.composite_inertia([part])
        np.testing.assert_allclose(np.diag(tensor), [13.0, 10.0, 5.0])
        np.testing.assert_allclose(com, 0.0)

    def test_steiner_y_rotacion(self):
        # Dos masas iguales a ±1 m en x: Izz = Iyy = 2·m·1², Ixx casi 0.
        tiny = (0.001, 0.001, 0.001)
        parts = [dm.Part(n, 1.0, 'box', tiny, (s, 0, 0)) for n, s in (('a', 1), ('b', -1))]
        _, com, tensor = dm.composite_inertia(parts)
        np.testing.assert_allclose(com, 0.0, atol=1e-12)
        self.assertAlmostEqual(tensor[2, 2], 2.0, places=5)
        self.assertAlmostEqual(tensor[0, 0], 0.0, places=5)
        # Una barra girada 90° en yaw intercambia Ixx e Iyy.
        rod = dm.Part('r', 1.0, 'box', (2.0, 0.1, 0.1), (0, 0, 0), (0, 0, math.pi / 2))
        _, _, turned = dm.composite_inertia([rod])
        np.testing.assert_allclose(np.diag(turned), np.diag(dm.local_inertia(rod))[[1, 0, 2]])


class TestDronLab(unittest.TestCase):

    def test_masa_total(self):
        mass, _, _ = dm.composite_inertia(dm.body_parts(SPEC))
        self.assertAlmostEqual(mass + dm.separate_link_mass(SPEC), SPEC['masa_total'])

    def test_inercia_fisica(self):
        _, com, tensor = dm.composite_inertia(dm.body_parts(SPEC))
        ixx, iyy, izz = np.diag(tensor)
        self.assertGreater(min(ixx, iyy, izz), 0.0)
        self.assertLessEqual(izz, ixx + iyy)          # desigualdad triangular
        self.assertLess(np.linalg.norm(com[:2]), 0.05)  # centrado: si no, no vuela parejo

    def test_empuje(self):
        phys = dm.motor_physics(SPEC)
        self.assertAlmostEqual(phys['thrust_max'], 4.0 * dm.GRAVITY)
        self.assertGreater(phys['thrust_to_weight'], 2.0)
        # PX4 necesita margen arriba y abajo del vuelo estacionario.
        self.assertTrue(0.3 < phys['hover_throttle'] < 0.7, phys['hover_throttle'])

    def test_motores_como_px4(self):
        # Orden de PX4 en quad X y giro: el par de guiñada tiene que sumar 0.
        params = dm.px4_params(SPEC)
        signs = [(math.copysign(1, params[f'CA_ROTOR{i}_PX']),
                  math.copysign(1, params[f'CA_ROTOR{i}_PY'])) for i in range(4)]
        self.assertEqual(signs, [(1, 1), (-1, -1), (1, -1), (-1, 1)])   # FRD: +y = derecha
        self.assertEqual(sum(params[f'CA_ROTOR{i}_KM'] for i in range(4)), 0)

    def test_hélices_no_se_tocan(self):
        motors = dm.motor_positions(SPEC)
        gap = math.dist(motors[0][:2], motors[2][:2])        # adelante: derecha e izquierda
        self.assertGreater(gap, SPEC['helices']['diametro'] + 0.05)

    def test_patines_en_el_piso(self):
        # El origen del modelo es el piso: lo más bajo del tren queda apenas arriba.
        gear = SPEC['tren']
        bottom = dm.base_height(SPEC) - gear['alto'] - gear['patin_radio']
        self.assertAlmostEqual(bottom, dm.GROUND_CLEARANCE)

    def test_montaje_del_mapper_coincide_con_el_modelo(self):
        root = ET.fromstring(dm.model_sdf(SPEC).split('\n', 2)[2])
        link = root.find("model/link[@name='stereo_link']")
        base = np.array([float(v) for v in link.find('pose').text.split()[:3]])
        left = link.find("sensor[@name='left']")
        left_flu = base + [0.0, float(left.find('pose').text.split()[1]), 0.0]
        cfg = yaml.safe_load(dm.mapper_overlay(SPEC))['/**']['ros__parameters']
        np.testing.assert_allclose(cfg['cloud']['mount_xyz'],
                                   [left_flu[0], -left_flu[1], -left_flu[2]])
        # ROS no carga una lista que mezcle enteros y decimales (0 y 0.17).
        for mount in (cfg['cloud']['mount_xyz'], cfg['scan']['mount_xyz']):
            self.assertTrue(all(isinstance(v, float) for v in mount), mount)
        luna = root.find("model/link[@name='tfluna_link']/pose").text.split()[:3]
        np.testing.assert_allclose(cfg['scan']['mount_xyz'],
                                   dm.frd([float(v) for v in luna]))

    def test_sensores_que_busca_px4(self):
        root = ET.fromstring(dm.model_sdf(SPEC).split('\n', 2)[2])
        model = root.find('model')
        names = {s.get('name') for s in model.find("link[@name='base_link']").findall('sensor')}
        self.assertEqual(names, {'air_pressure_sensor', 'magnetometer_sensor', 'imu_sensor',
                                 'navsat_sensor'})
        self.assertIsNotNone(model.find("link[@name='lidar_sensor_link']/sensor[@name='lidar']"))
        plugins = [p.get('name') for p in model.findall('plugin')]
        self.assertEqual(plugins.count('gz::sim::systems::MulticopterMotorModel'), 4)
        self.assertIn('gz::sim::systems::OdometryPublisher', plugins)

    def test_archivos_al_dia(self):
        for path, text in dm.outputs(SPEC).items():
            with open(path, encoding='utf-8') as fh:
                self.assertEqual(fh.read(), text,
                                 f'{path} desactualizado: python3 extras/dron_lab/drone_model.py')
        self.assertTrue(os.path.isfile(os.path.join(dm.HERE, 'airframes',
                                                    f'{SPEC["airframe"]}_gz_dron_lab')))


if __name__ == '__main__':
    unittest.main()
