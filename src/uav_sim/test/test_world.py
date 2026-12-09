"""Mundo simulado: paredes lisas (estéreo sin puntos) y el telémetro TF-Luna."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(os.path.dirname(HERE))
for package in ('uav_sim', 'uav_wall_mapping', 'uav_mission'):
    sys.path.insert(0, os.path.join(SRC, package))

from uav_sim.scenario import load_scenario  # noqa: E402
from uav_sim.world import LidarModel, RangefinderModel, World, quat_from_euler  # noqa: E402

LEVEL = quat_from_euler(0.0, 0.0, 0.0)          # mirando al norte (pared lisa a 7 m)
WEST = quat_from_euler(0.0, 0.0, -math.pi / 2)  # mirando al oeste (pared lisa a 3.5 m)
SOUTH = quat_from_euler(0.0, 0.0, math.pi)      # mirando al sur (pared con textura a 2 m)


class WorldTest(unittest.TestCase):

    def setUp(self):
        self.world = World(load_scenario('17_sala_pared_lisa'))
        self.pos = np.array([0.0, 0.0, -1.3])
        self.rng = np.random.default_rng(0)

    def test_stereo_sees_nothing_on_a_smooth_wall(self):
        stereo = LidarModel(channels=10, vertical_min_deg=-10, vertical_max_deg=10,
                            horizontal_samples=40, horizontal_fov_deg=30.0, max_range=8.0,
                            smooth_dropout=1.0)
        lidar = LidarModel(channels=10, vertical_min_deg=-10, vertical_max_deg=10,
                           horizontal_samples=40, horizontal_fov_deg=30.0, max_range=8.0)
        self.assertEqual(len(stereo.scan(self.world, self.pos, WEST, self.rng)), 0)
        self.assertGreater(len(lidar.scan(self.world, self.pos, WEST, self.rng)), 300)
        # La pared sur tiene textura: la estéreo la ve igual que el lidar.
        self.assertEqual(len(stereo.scan(self.world, self.pos, SOUTH, self.rng)),
                         len(lidar.scan(self.world, self.pos, SOUTH, self.rng)))

    def test_tfluna_reads_the_smooth_wall_and_infinite_outside_range(self):
        luna = RangefinderModel(noise_std=0.0)
        self.assertAlmostEqual(luna.read(self.world, self.pos, LEVEL), 7.0 - 0.1 - 0.15, places=2)
        self.assertAlmostEqual(luna.read(self.world, self.pos, WEST), 3.5 - 0.1 - 0.15, places=2)
        far = RangefinderModel(noise_std=0.0, max_range=2.0)
        self.assertTrue(math.isinf(far.read(self.world, self.pos, LEVEL)))

    def test_rangefinder_from_spec(self):
        luna = RangefinderModel.from_spec({'nombre': 'frente', 'montaje': [0.1, 0, 0], 'max': 12,
                                           'sin_eco_libre': 4})
        self.assertEqual((luna.name, luna.mount_frd, luna.max_range, luna.no_hit_range),
                         ('frente', (0.1, 0.0, 0.0), 12, 4))


if __name__ == '__main__':
    unittest.main()
