"""Estéreo pasiva -> nube (stereo.py). SGBM sólo si hay OpenCV."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from uav_wall_mapping.stereo import (disparity_to_points, focal_from_fov,  # noqa: E402
                                     image_to_gray, low_texture, sgbm_settings)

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


if __name__ == '__main__':
    unittest.main()
