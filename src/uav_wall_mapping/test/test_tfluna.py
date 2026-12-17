"""Tramas serie del TF-Luna (tfluna.py): sin rclpy ni puerto serie."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from uav_wall_mapping.tfluna import (FRAME_LEN, checksum_ok, parse_frames,  # noqa: E402
                                     reading_to_range)


def frame(dist_cm, amp=1000, temp_raw=(25 + 256) * 8):
    """Trama de 9 bytes como la manda el TF-Luna."""
    body = bytes([0x59, 0x59, dist_cm & 0xFF, dist_cm >> 8, amp & 0xFF, amp >> 8,
                  temp_raw & 0xFF, temp_raw >> 8])
    return body + bytes([sum(body) & 0xFF])


class TestTfLuna(unittest.TestCase):

    def test_single_frame(self):
        readings, rest = parse_frames(frame(234))
        self.assertEqual(rest, b'')
        self.assertEqual(len(readings), 1)
        dist, amp, temp = readings[0]
        self.assertEqual((dist, amp), (234, 1000))
        self.assertAlmostEqual(temp, 25.0)

    def test_bad_checksum_is_skipped(self):
        bad = bytearray(frame(100))
        bad[-1] ^= 0xFF
        self.assertFalse(checksum_ok(bytes(bad)))
        readings, _ = parse_frames(bytes(bad) + frame(300))
        self.assertEqual([r[0] for r in readings], [300])

    def test_frame_split_between_reads(self):
        """El puerto corta tramas por cualquier lado: el resto se junta con lo próximo."""
        data = frame(150) + frame(160)
        readings, rest = parse_frames(data[:13])
        self.assertEqual([r[0] for r in readings], [150])
        readings, rest = parse_frames(rest + data[13:])
        self.assertEqual([r[0] for r in readings], [160])
        self.assertEqual(rest, b'')

    def test_garbage_before_header(self):
        readings, rest = parse_frames(b'\x00\x13\x59' + frame(500))
        self.assertEqual([r[0] for r in readings], [500])
        _, rest = parse_frames(b'\x00\x01\x02\x59')
        self.assertEqual(rest, b'\x59')            # puede ser el principio de una trama
        _, rest = parse_frames(b'\x00' * 40)
        self.assertEqual(rest, b'')

    def test_incomplete_frame_is_kept(self):
        _, rest = parse_frames(frame(120)[:FRAME_LEN - 1])
        self.assertEqual(len(rest), FRAME_LEN - 1)

    def test_weak_or_saturated_signal_is_unknown(self):
        """Señal débil o saturada = NaN ("no sé"), nunca libre."""
        self.assertAlmostEqual(reading_to_range(234, 1000), 2.34)
        self.assertTrue(math.isnan(reading_to_range(800, 50)))
        self.assertTrue(math.isnan(reading_to_range(20, 65535)))
        self.assertAlmostEqual(reading_to_range(20, 100), 0.20)


if __name__ == '__main__':
    unittest.main()
