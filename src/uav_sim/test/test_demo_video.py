"""Video del mapeo (`demo_video`): el gancho `on_frame` no cambia la simulación
y los cuadros salen del tamaño del video. Sin matplotlib se salta."""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(os.path.dirname(HERE))
for package in ('uav_sim', 'uav_wall_mapping', 'uav_mission'):
    sys.path.insert(0, os.path.join(SRC, package))

from uav_sim.closed_loop import run  # noqa: E402
from uav_sim.scenario import load_scenario  # noqa: E402

try:
    import matplotlib  # noqa: F401
    HAVE_MPL = True
except ImportError:
    HAVE_MPL = False

SCENARIO = '01_pared_plana'
SHORT = 8.0        # s simulados: alcanza para despegar y ver la pared


class ListSink:
    """En lugar de ffmpeg: guarda los cuadros."""

    def __init__(self):
        self.frames = []

    def write(self, rgb):
        self.frames.append(rgb)


class FrameHookTest(unittest.TestCase):

    def test_hook_does_not_change_the_result(self):
        plain = run(SCENARIO, max_time=SHORT)
        seen = []
        hooked = run(SCENARIO, max_time=SHORT, on_frame=lambda f: seen.append(f.t))
        self.assertEqual((plain.final_state, plain.sim_time, plain.min_clearance),
                         (hooked.final_state, hooked.sim_time, hooked.min_clearance))
        # Un llamado por paso de 0.05 s, hasta el final (t suma en coma flotante:
        # el último paso puede caer apenas debajo de SHORT y contar uno más).
        self.assertTrue(np.allclose(np.diff(seen), 0.05))
        self.assertAlmostEqual(seen[-1], SHORT, delta=0.051)

    def test_failing_hook_is_dropped_not_fatal(self):
        calls = []

        def broken(frame):
            calls.append(frame.t)
            raise ValueError('cuadro roto')

        result = run(SCENARIO, max_time=SHORT, on_frame=broken)
        self.assertEqual(len(calls), 1)
        self.assertTrue(any('on_frame' in msg for _, msg in result.log))


@unittest.skipUnless(HAVE_MPL, 'falta matplotlib')
class RendererTest(unittest.TestCase):

    def test_frames_have_video_size(self):
        from uav_sim.demo_video import FRAME_HEIGHT, FRAME_WIDTH, FrameRenderer, Recorder
        scenario = load_scenario(SCENARIO)
        renderer = FrameRenderer(scenario, 'lidar', 'waypoints')
        sink = ListSink()
        recorder = Recorder(renderer, sink, every=1.0)
        try:
            result = run(scenario, 'waypoints', max_time=SHORT, on_frame=recorder)
            recorder.finish(result, 'lidar', hold_frames=2)
        finally:
            renderer.close()
        # Un cuadro por segundo simulado (t = 0, 1, ..., 7 y quizás ~8 por la
        # suma en coma flotante) + los 2 del resumen.
        self.assertIn(len(sink.frames), (int(SHORT) + 2, int(SHORT) + 3))
        for frame in sink.frames:
            self.assertEqual(frame.shape, (FRAME_HEIGHT, FRAME_WIDTH, 3))
            self.assertEqual(frame.dtype, np.uint8)
        self.assertGreater(np.abs(sink.frames[0].astype(int) - sink.frames[-3].astype(int)).sum(), 0)

    def test_view_covers_scenario_and_skips_ceilings(self):
        from uav_sim.demo_video import SLAB_MIN_AREA, ground_truth, view_bounds
        scenario = load_scenario('12_habitacion_con_techo')
        n0, e0, n1, e1 = view_bounds(scenario)
        polygons, _ = ground_truth(scenario)
        self.assertLess(len(polygons), len(scenario.boxes))          # el techo no se dibuja
        for poly in polygons:
            sides = np.linalg.norm(poly[1] - poly[0]) * np.linalg.norm(poly[2] - poly[1])
            self.assertLess(sides, SLAB_MIN_AREA)
            self.assertTrue(np.all(poly[:, 0] >= n0) and np.all(poly[:, 0] <= n1))
            self.assertTrue(np.all(poly[:, 1] >= e0) and np.all(poly[:, 1] <= e1))


if __name__ == '__main__':
    unittest.main()
