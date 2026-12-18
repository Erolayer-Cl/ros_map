"""Pruebas del extractor de paredes con geometrías sintéticas (sin ROS).

    python3 -m unittest discover -s src/uav_wall_mapping/test -t src/uav_wall_mapping
"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from uav_wall_mapping.walls import (FLAT, IRREGULAR, OBSTACLE, WallExtractor,  # noqa: E402
                                    corner_pieces, fit_plane)

RES = 0.15


def raster(points, viewer=(0.0, 0.0)):
    """Celdas ocupadas (centros) + dirección desde la que se vieron."""
    cells = np.unique(np.floor(np.asarray(points) / RES).astype(int), axis=0)
    centers = (cells + 0.5) * RES
    rel = centers - np.asarray(viewer)
    return centers, rel / np.hypot(*rel.T)[:, None]


def segment(a, b, step=0.05):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = int(np.linalg.norm(b - a) / step) + 1
    return a + np.linspace(0.0, 1.0, n)[:, None] * (b - a)


def kinds(walls):
    return sorted(w.kind for w in walls)


class WallExtractorTest(unittest.TestCase):

    def setUp(self):
        self.ex = WallExtractor(resolution=RES)

    def test_straight_wall_is_flat(self):
        rng = np.random.default_rng(0)
        pts = segment((10, -6), (10, 6)) + rng.normal(0, 0.03, (241, 2))
        walls = self.ex.extract(*raster(pts))
        self.assertEqual(kinds(walls), [FLAT])
        self.assertAlmostEqual(walls[0].length, 12.0, delta=0.4)

    def test_diagonal_wall_is_flat(self):
        walls = self.ex.extract(*raster(segment((3, 3), (10, 9))))
        self.assertEqual(kinds(walls), [FLAT])

    def test_corner_gives_two_flat_walls(self):
        pts = np.vstack((segment((10, -6), (10, 6)), segment((10, 6), (2, 6))))
        walls = self.ex.extract(*raster(pts))
        self.assertEqual(kinds(walls), [FLAT, FLAT])

    def test_closed_room_gives_four_walls(self):
        pts = np.vstack((segment((-5, -5), (-5, 5)), segment((-5, 5), (5, 5)),
                         segment((5, 5), (5, -5)), segment((5, -5), (-5, -5))))
        walls = self.ex.extract(*raster(pts))
        self.assertEqual(kinds(walls), [FLAT] * 4)

    def test_zigzag_wall_is_irregular(self):
        pts = np.vstack([segment((10 + 0.5 * (i % 2), -6 + i), (10 + 0.5 * ((i + 1) % 2), -5 + i))
                         for i in range(12)])
        walls = self.ex.extract(*raster(pts))
        self.assertEqual(kinds(walls), [IRREGULAR])

    def test_curved_wall_is_irregular(self):
        arc = np.array([[8 * math.cos(t), 8 * math.sin(t)] for t in np.linspace(-0.8, 0.8, 400)])
        walls = self.ex.extract(*raster(arc))
        self.assertEqual(kinds(walls), [IRREGULAR])

    def test_wall_with_protrusions_is_irregular(self):
        base = [segment((10, -6), (10, 6))]
        bumps = [segment((9.6, -5 + 2 * i), (9.6, -4.4 + 2 * i)) for i in range(6)]
        sides = [segment((10, -5 + 2 * i), (9.6, -5 + 2 * i)) for i in range(6)]
        walls = self.ex.extract(*raster(np.vstack(base + bumps + sides)))
        self.assertEqual(kinds(walls), [IRREGULAR])

    def test_thick_wall_seen_from_both_sides_is_flat(self):
        """Las dos caras de una pared de 30 cm, cada una vista desde su lado."""
        front, views_f = raster(segment((10, -6), (10, 6)), viewer=(0, 0))
        back, views_b = raster(segment((10.3, -6), (10.3, 6)), viewer=(20, 0))
        walls = self.ex.extract(np.vstack((front, back)), np.vstack((views_f, views_b)))
        self.assertEqual(kinds(walls), [FLAT])

    def test_pillar_is_obstacle(self):
        circle = np.array([[5 + 0.4 * math.cos(t), 5 + 0.4 * math.sin(t)]
                           for t in np.linspace(0, 2 * math.pi, 100)])
        walls = self.ex.extract(*raster(circle))
        self.assertEqual(kinds(walls), [OBSTACLE])

    def test_wall_with_t_junction_stays_flat(self):
        """Un tabique que llega en T al medio de una pared no la vuelve irregular."""
        pts = np.vstack((segment((0, -6), (12, -6)), segment((6, -6), (6, -2))))
        walls = self.ex.extract(*raster(pts, viewer=(3, -3)))
        self.assertEqual(kinds(walls), [FLAT, FLAT, FLAT][:len(walls)])
        long_walls = [w for w in walls if w.length > 5.0]
        self.assertTrue(long_walls, [(w.kind, w.length) for w in walls])
        self.assertTrue(all(w.kind == FLAT for w in long_walls))

    def test_short_walls_between_two_corners_stay_flat(self):
        """Una sala angosta (2.6 m): las esquinas de las dos puntas no son
        "uniones repetidas" (la pared corta salía obstáculo o irregular)."""
        def rect(w, h):
            return np.vstack((segment((0, 0), (w, 0)), segment((w, 0), (w, h)),
                              segment((w, h), (0, h)), segment((0, h), (0, 0))))
        flats = 0
        for seed in range(12):
            rng = np.random.default_rng(seed)
            pts = rect(2.6, 7.0)
            pts = pts + rng.normal(0, 0.03, pts.shape)
            flats += sum(w.kind == FLAT for w in self.ex.extract(*raster(pts, (1.3, 3.5))))
        # Con la regla vieja salían 33 de 48; ahora 38.
        self.assertGreaterEqual(flats, 36, 'casi todas las paredes de la sala, planas')

    def test_pilaster_is_kept_in_the_plan(self):
        """Una pilastra de 0.6 x 0.4 m contra una pared no ensucia la pared,
        pero tampoco desaparece del plano: queda como obstáculo."""
        pts = np.vstack((segment((0, 0), (8, 0)), segment((3.7, 0), (3.7, 0.4)),
                         segment((3.7, 0.4), (4.3, 0.4)), segment((4.3, 0.4), (4.3, 0))))
        cells, views = raster(pts, (4, 3))
        walls = self.ex.extract(cells, views)
        used = np.vstack([w.points[:, :2] for w in walls])
        pilaster = cells[cells[:, 1] > 0.2]
        kept = sum(bool(np.any(np.all(np.isclose(used, c), axis=1))) for c in pilaster)
        self.assertGreaterEqual(kept, len(pilaster) - 2, [(w.kind, w.length) for w in walls])
        self.assertTrue(any(w.kind == FLAT and w.length > 3.0 for w in walls))

    def test_rubble_against_a_smooth_wall_is_split(self):
        """Pared lisa de 14 m con escombros contra los últimos 5 m: un tramo
        plano largo y una pared irregular, no una sola irregular de 14 m."""
        rng = np.random.default_rng(3)
        wall = segment((0, -6), (14, -6))
        rubble = np.vstack([segment((9 + 0.5 * i, -5.4 + rng.uniform(-0.3, 0.3)),
                                    (9.5 + 0.5 * i, -5.4 + rng.uniform(-0.3, 0.3)))
                            for i in range(10)])
        walls = self.ex.extract(*raster(np.vstack((wall, rubble)), viewer=(5, 0)))
        flats = [w for w in walls if w.kind == FLAT]
        self.assertTrue(any(w.length >= 7.5 for w in flats), [(w.kind, round(w.length, 1)) for w in walls])
        self.assertIn(IRREGULAR, kinds(walls))
        self.assertFalse(any(w.kind == IRREGULAR and w.length > 8.0 for w in walls))

    def test_dentated_wall_is_not_flattened(self):
        """Dientes cortos y repetidos son la forma de la pared, no uniones."""
        base = [segment((0, -6), (14, -6))]
        teeth = [segment((0.5 + 1.0 * i, -5.6), (0.8 + 1.0 * i, -5.6)) for i in range(13)]
        walls = self.ex.extract(*raster(np.vstack(base + teeth), viewer=(5, 0)))
        self.assertNotIn(FLAT, kinds(walls))

    def test_door_gap_is_kept(self):
        """Una puerta de 1 m no se tiene que "cerrar" uniendo las dos paredes."""
        pts = np.vstack((segment((0, -6), (0, -0.5)), segment((0, 0.5), (0, 6))))
        walls = self.ex.extract(*raster(pts))
        self.assertEqual(kinds(walls), [FLAT, FLAT])

    def test_corner_pieces_cut_between_long_legs(self):
        """Una esquina biselada por RDP (arista corta en diagonal) se corta;
        una pared de dientes cortos, no."""
        bevel = [(0, 0), (6, 0), (7, 1), (7, 7)]
        self.assertEqual(corner_pieces(bevel, 2.0, math.radians(50)), [(0, 1), (2, 3)])
        teeth = [(0.8 * i, 0.4 * (i % 2)) for i in range(12)]
        self.assertEqual(corner_pieces(teeth, 2.0, math.radians(50)), [(0, len(teeth) - 1)])
        gentle = [(0, 0), (5, 0), (10, 2)]                      # 22°: no es esquina
        self.assertEqual(corner_pieces(gentle, 2.0, math.radians(50)), [(0, 2)])

    def test_irregular_walls_do_not_wrap_a_corner(self):
        """Dos paredes con salientes que se juntan en un rincón: dos paredes
        irregulares, no una polilínea que dobla (caso 18: salían de 20-30 m
        dando la vuelta a la sala)."""
        def bumpy(a, b, normal):
            a, b, normal = np.asarray(a, float), np.asarray(b, float), np.asarray(normal, float)
            u = (b - a) / np.linalg.norm(b - a)
            out = [segment(a, b)]
            for k in range(1, int(np.linalg.norm(b - a) / 2)):
                p = a + u * 2.0 * k
                out += [segment(p, p + 0.4 * normal), segment(p + 0.4 * normal, p + 0.4 * normal + 0.6 * u)]
            return np.vstack(out)
        pts = np.vstack((bumpy((0, 0), (10, 0), (0, 1)), bumpy((10, 0), (10, 10), (-1, 0))))
        walls = self.ex.extract(*raster(pts, viewer=(5, 5)))
        report = [(w.kind, round(w.length, 1)) for w in walls]
        for w in walls:
            span = np.ptp(np.asarray(w.vertices), axis=0)
            self.assertLess(span.min(), 2.5, f'dobla la esquina: {report}')
        self.assertGreaterEqual(sum(w.length > 6.0 for w in walls), 2, report)

    def test_stereo_noise_bow_is_flat_with_stereo_limits(self):
        """Pared recta de 4 m con el ruido de la estéreo a 3-4 m (σ 5 cm y una
        flecha de 7 cm por el error que crece con la distancia): con los
        límites del perfil estéreo (0.10 / 0.10) es plana; una curva de
        verdad (cuarto de círculo de 1.8 m, el macetero del caso 16) no."""
        ex = WallExtractor(resolution=RES, flat_max_rms=0.10, flat_max_bow=0.10)
        flats = 0
        for seed in range(10):
            rng = np.random.default_rng(seed)
            y = np.linspace(-2.0, 2.0, 200)
            x = 4.0 + 0.07 * (1.0 - (y / 2.0) ** 2) + rng.normal(0, 0.05, len(y))
            flats += kinds(ex.extract(*raster(np.column_stack((x, y))))) == [FLAT]
        self.assertGreaterEqual(flats, 8)
        t = np.linspace(0.0, math.pi / 2, 200)
        arc = np.column_stack((10 - 1.8 * np.cos(t), -6 + 1.8 * np.sin(t)))
        self.assertNotIn(FLAT, kinds(ex.extract(*raster(arc, viewer=(5, 0)))))

    def test_plane_tilt(self):
        rng = np.random.default_rng(1)
        h = rng.uniform(0.3, 4.0, 500)
        e = rng.uniform(-5, 5, 500)
        n = 10.0 + h * math.tan(math.radians(20))      # pared inclinada 20°
        plane = fit_plane(np.column_stack((n, e, h)))
        self.assertAlmostEqual(plane.tilt_deg, 20.0, delta=1.0)


if __name__ == '__main__':
    unittest.main()
