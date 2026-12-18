"""Estéreo pasiva -> nube (stereo.py). SGBM sólo si hay OpenCV."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from uav_wall_mapping.stereo import (MAX_SKEW_ERROR_PX, crop_left,  # noqa: E402
                                     disparity_to_points, drop_depth_edges,
                                     drop_padded_matches,
                                     focal_from_fov, image_to_gray, low_texture,
                                     max_pair_skew, pad_left, sgbm_settings)

try:
    import cv2
except ImportError:
    cv2 = None

W, H = 640, 480
HFOV = 1.274           # 73° como la IMX219-83
B = 0.06


class TestStereo(unittest.TestCase):

    def test_focal(self):
        f = focal_from_fov(W, HFOV)
        self.assertAlmostEqual(f, 320 / math.tan(HFOV / 2), places=6)
        self.assertTrue(420 < f < 440)

    def test_sgbm_settings(self):
        f = focal_from_fov(W, HFOV)
        num, block = sgbm_settings(W, f, B, 0.3)
        self.assertEqual(num % 16, 0)
        self.assertGreaterEqual(num, f * B / 0.3)      # ve desde 0.3 m
        self.assertIn(block, (5, 7))
        num2, _ = sgbm_settings(W, f, B, 0.01)          # tope por el ancho
        self.assertLessEqual(num2, 16 * (W // 64))

    def test_plane_depth(self):
        f = focal_from_fov(W, HFOV)
        z = 2.0
        disp = np.full((H, W), f * B / z, dtype=np.float32)
        pts = disparity_to_points(disp, f, W / 2, H / 2, B, step=4)
        self.assertGreater(len(pts), 1000)
        np.testing.assert_allclose(pts[:, 2], z, rtol=1e-5)
        # marco óptico: x a la derecha, y abajo
        self.assertTrue(pts[:, 0].min() < 0 < pts[:, 0].max())
        self.assertTrue(pts[:, 1].min() < 0 < pts[:, 1].max())
        half = z * math.tan(HFOV / 2)
        self.assertLessEqual(np.abs(pts[:, 0]).max(), half + 0.01)

    def test_invalid_is_unknown(self):
        f = focal_from_fov(W, HFOV)
        disp = np.full((H, W), -1.0, dtype=np.float32)     # SGBM: sin coincidencia
        disp[:10, :] = np.nan
        disp[10:20, :] = f * B / 10.0                      # 10 m: fuera de max_depth
        disp[20:30, :] = f * B / 0.1                       # 0.1 m: bajo min_depth
        self.assertEqual(len(disparity_to_points(disp, f, W / 2, H / 2, B)), 0)
        self.assertEqual(len(disparity_to_points(np.zeros((0, 0)), f, 0, 0, B)), 0)
        self.assertEqual(len(disparity_to_points(disp, 0.0, 0, 0, B)), 0)

    def test_image_to_gray(self):
        rgb = np.zeros((4, 3, 3), dtype=np.uint8)
        rgb[..., 0] = 255
        g = image_to_gray(rgb.tobytes(), 3, 4, 'rgb8')
        self.assertEqual(g.shape, (4, 3))
        self.assertEqual(int(g[0, 0]), 76)
        g = image_to_gray(rgb.tobytes(), 3, 4, 'bgr8')
        self.assertEqual(int(g[0, 0]), 29)
        # filas con relleno (step > ancho)
        mono = np.arange(4 * 5, dtype=np.uint8).reshape(4, 5)
        g = image_to_gray(mono.tobytes(), 3, 4, 'mono8', step=5)
        np.testing.assert_array_equal(g, mono[:, :3])
        self.assertIsNone(image_to_gray(b'', 3, 4, 'mono8'))
        self.assertIsNone(image_to_gray(rgb.tobytes(), 3, 4, '16UC1'))

    def test_low_texture(self):
        rng = np.random.default_rng(1)
        img = np.full((60, 80), 128.0)
        img[:, 40:] = rng.random((60, 40)) * 200          # mitad derecha con textura
        img += rng.normal(0, 1.0, img.shape)               # ruido del sensor
        mask = low_texture(img, 7, 4.0)
        self.assertTrue(mask[:, :30].all())                # liso: "no sé"
        self.assertFalse(mask[:, 50:].any())
        self.assertTrue(mask[:, :39].all())                # lo liso pegado al borde: tampoco
        self.assertTrue(low_texture(np.zeros((1, 5))).all())

    @unittest.skipIf(cv2 is None, 'sin OpenCV')
    def test_sgbm_textured_wall(self):
        """Pared con textura a 2 m: SGBM la ve a 2 m (± 5 cm)."""
        rng = np.random.default_rng(3)
        f = focal_from_fov(W, HFOV)
        z = 2.0
        d = int(round(f * B / z))
        tex = (rng.random((H // 4, (W + d) // 4)) * 255).astype(np.uint8)
        tex = cv2.resize(tex, (W + d, H), interpolation=cv2.INTER_NEAREST)
        left, right = tex[:, :W], tex[:, d:d + W]   # derecha: lo mismo d px a la izquierda
        num, block = sgbm_settings(W, f, B, 0.3)
        m = cv2.StereoSGBM_create(minDisparity=0, numDisparities=num, blockSize=block,
                                  P1=8 * block * block, P2=32 * block * block)
        disp = m.compute(left, right).astype(np.float32) / 16.0
        pts = disparity_to_points(disp, f, W / 2, H / 2, B, step=4)
        self.assertGreater(len(pts), 3000)
        self.assertAlmostEqual(float(np.median(pts[:, 2])), f * B / d, delta=0.05)

    def test_max_pair_skew(self):
        """Con giro, el desfase tolerado da como mucho 0.25 px de disparidad."""
        f = focal_from_fov(W, HFOV)
        self.assertEqual(max_pair_skew(f, 0.0, 0.005), 0.005)      # quieto
        self.assertEqual(max_pair_skew(f, None, 0.005), 0.005)     # sin dato de giro
        self.assertEqual(max_pair_skew(f, float('nan'), 0.005), 0.005)
        skew = max_pair_skew(f, 0.8, 0.005)
        self.assertLess(skew, 0.005)
        self.assertAlmostEqual(f * 0.8 * skew, MAX_SKEW_ERROR_PX, places=6)
        self.assertEqual(max_pair_skew(f, -0.8, 0.005), skew)      # el signo no importa

    def test_pad_crop(self):
        img = np.arange(12, dtype=np.uint8).reshape(3, 4)
        padded = pad_left(img, 2)
        self.assertEqual(padded.shape, (3, 6))
        np.testing.assert_array_equal(padded[:, :2], img[:, :1].repeat(2, axis=1))
        np.testing.assert_array_equal(crop_left(padded, 2), img)
        np.testing.assert_array_equal(pad_left(img, 0), img)

    def test_drop_depth_edges(self):
        """Una columna (d 20 px, ~1.3 m) delante de una pared (d 6.5 px, 4 m)
        con la rampa de valores intermedios que deja SGBM en el borde: esos
        puntos "voladores" se van; la columna y la pared quedan."""
        row = np.full(60, 6.5, dtype=np.float32)
        row[20:40] = 20.0
        row[18:20] = (10.0, 15.0)                # rampa del borde izquierdo
        row[40:42] = (15.0, 10.0)
        disp = np.tile(row, (10, 1))
        out = drop_depth_edges(disp)
        finite = out[np.isfinite(out)]
        self.assertFalse(np.any((finite > 7.0) & (finite < 19.0)))
        self.assertTrue(np.isfinite(out[:, 25:35]).all())    # el centro de la columna
        self.assertTrue(np.isfinite(out[:, :15]).all())      # la pared de fondo
        self.assertEqual(float(disp[0, 18]), 10.0)           # no toca la entrada

    def test_drop_depth_edges_keeps_a_slanted_wall(self):
        """Una pared vista de costado cambia de a poco: no es un borde. Un
        hueco (NaN) al lado tampoco borra nada."""
        disp = np.tile(np.linspace(6.0, 30.0, W, dtype=np.float32), (8, 1))
        disp[:, 100:110] = np.nan
        out = drop_depth_edges(disp)
        self.assertEqual(int(np.isnan(out).sum()), int(np.isnan(disp).sum()))

    def test_drop_padded_matches(self):
        disp = np.full((2, 10), 4.0, dtype=np.float32)
        out = drop_padded_matches(disp)
        self.assertTrue(np.isnan(out[:, :4]).all())        # u − d < 0: cae en el relleno
        self.assertTrue(np.isfinite(out[:, 4:]).all())
        self.assertEqual(float(disp[0, 0]), 4.0)           # no toca la entrada

    @unittest.skipIf(cv2 is None, 'sin OpenCV')
    def test_sgbm_left_band_with_padding(self):
        """Sin relleno SGBM deja ciegas las primeras numDisparities columnas;
        con relleno una pared a 2 m (d ≈ 13 px) aparece también ahí."""
        rng = np.random.default_rng(5)
        f = focal_from_fov(W, HFOV)
        d = int(round(f * B / 2.0))
        tex = (rng.random((H // 4, (W + d) // 4)) * 255).astype(np.uint8)
        tex = cv2.resize(tex, (W + d, H), interpolation=cv2.INTER_NEAREST)
        left, right = tex[:, :W], tex[:, d:d + W]   # columna u de la izq. = u − d de la der.
        num, block = sgbm_settings(W, f, B, 0.3)
        m = cv2.StereoSGBM_create(minDisparity=0, numDisparities=num, blockSize=block,
                                  P1=8 * block * block, P2=32 * block * block)
        plain = m.compute(left, right).astype(np.float32) / 16.0
        padded = m.compute(np.ascontiguousarray(pad_left(left, num)),
                           np.ascontiguousarray(pad_left(right, num)))
        padded = drop_padded_matches(crop_left(padded, num).astype(np.float32) / 16.0)
        band = slice(d + block, num - block)       # franja que SGBM no calcula
        self.assertLess(np.mean(plain[:, band] > 0.5), 0.05)
        found = padded[:, band]
        ok = np.isfinite(found) & (found > 0.5)
        self.assertGreater(np.mean(ok), 0.8)
        self.assertAlmostEqual(float(np.median(found[ok])), d, delta=1.0)


if __name__ == '__main__':
    unittest.main()
