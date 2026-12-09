"""Flujo óptico emulado: tiene que dar lo que el EKF de PX4 espera de un sensor real."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from uav_sim.flow_sensor import (FlowEmulator, ekf_compensated_flow,  # noqa: E402
                                 ekf_predicted_flow, enu_flu_to_ned_frd, quat_to_matrix)


def yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class FlowSensorTest(unittest.TestCase):

    def _run(self, v_ned, yaw_rate=0.0, yaw0=0.3, range_m=1.5, dt=0.02, steps=5):
        emu = FlowEmulator(noise_std=0.0)
        out = None
        for k in range(steps):
            t = k * dt
            rot = yaw_matrix(yaw0 + yaw_rate * t)
            out = emu.update(t, np.asarray(v_ned) * t, rot, range_m) or out
        return out, yaw_matrix(yaw0 + yaw_rate * (steps - 2) * dt)

    def test_avance_coincide_con_la_prediccion_del_ekf(self):
        sample, rot = self._run([1.0, 0.5, 0.0])
        v_frd = rot.T @ np.array([1.0, 0.5, 0.0])
        np.testing.assert_allclose(ekf_compensated_flow(sample, [0, 0, 0]),
                                   ekf_predicted_flow(v_frd, 1.5), atol=1e-6)
        self.assertEqual(sample.quality, 255)

    def test_giro_puro_no_da_velocidad(self):
        """Girando en el lugar, flujo - giro = 0 (el EKF no ve movimiento)."""
        emu = FlowEmulator(noise_std=0.0)
        rates = np.array([0.4, -0.3, 0.2])
        sample = None
        rot = np.eye(3)
        dt = 0.02
        for k in range(4):
            sample = emu.update(k * dt, np.zeros(3), rot, 1.0) or sample
            # integrar la rotación en el cuerpo
            angle = np.linalg.norm(rates) * dt
            axis = rates / np.linalg.norm(rates)
            kx = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            rot = rot @ (np.eye(3) + math.sin(angle) * kx + (1 - math.cos(angle)) * kx @ kx)
        np.testing.assert_allclose(ekf_compensated_flow(sample, rates), [0.0, 0.0], atol=1e-6)

    def test_apoyado_en_el_piso_calidad_cero(self):
        sample, _ = self._run([0.0, 0.0, 0.0], range_m=0.03)
        self.assertEqual(sample.quality, 0)

    def test_saltos_de_tiempo_no_dan_muestras(self):
        emu = FlowEmulator()
        self.assertIsNone(emu.update(0.0, np.zeros(3), np.eye(3), 1.0))
        self.assertIsNone(emu.update(5.0, np.zeros(3), np.eye(3), 1.0))   # hueco > max_dt
        self.assertIsNone(emu.update(4.0, np.zeros(3), np.eye(3), 1.0))   # reloj hacia atrás
        self.assertIsNone(emu.update(4.1, [math.nan, 0, 0], np.eye(3), 1.0))

    def test_gazebo_enu_flu_a_ned_frd(self):
        """Dron en Gazebo mirando al norte (yaw ENU 90°): en NED mira a 0°."""
        q = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
        p, rot = enu_flu_to_ned_frd([1.0, 2.0, 3.0], q)
        np.testing.assert_allclose(p, [2.0, 1.0, -3.0])
        np.testing.assert_allclose(rot, np.eye(3), atol=1e-9)
        self.assertIsNone(quat_to_matrix(0.0, 0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
