"""Pruebas de uav_mission.hitl (etapas de las pruebas físicas)."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from uav_mission import hitl  # noqa: E402
from uav_mission.mission_core import DEFAULTS, validate_params  # noqa: E402

# Mediciones de un dron sano (lo que escribiría hitl_check_node).
HEALTHY = {
    'position_hz': 50.0, 'status_hz': 2.0, 'timesync_rtt_ms': 4.0,
    'position_source': 'flujo óptico', 'position_level': 'ok',
    'rc_ok': True, 'battery_remaining': 0.9, 'battery_voltage': 16.4,
    'cloud_hz': 8.0, 'cloud_age': 0.15, 'cpu_temp_c': 50.0, 'free_disk_gb': 40.0,
}


def levels(results):
    return [level for level, _ in results]


class StagesTest(unittest.TestCase):
    def test_tabla_completa(self):
        self.assertEqual(set(hitl.ORDER), set(hitl.STAGES))
        for name, info in hitl.STAGES.items():
            for key in ('descripcion', 'helices', 'mision', 'vuela_solo', 'parametros', 'ok_si'):
                self.assertIn(key, info, name)
            # Sólo vuela solo si se lanza la misión y tiene hélices.
            if info['vuela_solo']:
                self.assertTrue(info['mision'] and info['helices'], name)

    def test_parametros_validos_para_la_mision(self):
        """Cada etapa produce parámetros que mission_core acepta (si no, no despega)."""
        for name in hitl.ORDER:
            params = dict(DEFAULTS)
            params.update(hitl.mission_overrides(name, {}))
            errors, _ = validate_params(lambda key: params[key])
            self.assertEqual(errors, [], f'{name}: {errors}')

    def test_etapa_no_sube_la_velocidad(self):
        slow = hitl.mission_overrides('sala', {'cruise_speed': 0.3})
        self.assertEqual(slow['cruise_speed'], 0.3)
        fast = hitl.mission_overrides('sala', {'cruise_speed': 1.5})
        self.assertEqual(fast['cruise_speed'], 0.5)

    def test_hover_sin_mapeo(self):
        self.assertEqual(hitl.mission_overrides('hover', {})['allowed_missions'], 'waypoints')
        self.assertEqual(hitl.mission_overrides('sala', {})['allowed_missions'], 'mapeo')


class EvaluateTest(unittest.TestCase):
    def test_dron_sano_pasa_todas(self):
        for name in hitl.ORDER:
            results = hitl.evaluate(name, HEALTHY)
            self.assertTrue(hitl.can_start(results), f'{name}: {results}')

    def test_sin_posicion_no_vuela_solo(self):
        m = dict(HEALTHY, position_source='GPS', position_level='bad')
        self.assertFalse(hitl.can_start(hitl.evaluate('hover', m)))
        # En el banco y a mano sólo avisa: justamente se está mirando eso.
        self.assertTrue(hitl.can_start(hitl.evaluate('banco', m)))
        self.assertTrue(hitl.can_start(hitl.evaluate('manual', m)))

    def test_sin_radio_no_hay_helices(self):
        m = dict(HEALTHY, rc_ok=False)
        self.assertFalse(hitl.can_start(hitl.evaluate('manual', m)))
        self.assertTrue(hitl.can_start(hitl.evaluate('banco', m)))

    def test_flujo_en_tierra_avisa(self):
        """Con flujo óptico PX4 no tiene posición hasta despegar: avisa, no bloquea."""
        m = dict(HEALTHY, position_source='posición: todavía ninguna (en tierra)',
                 position_level='warn', in_air=False)
        results = hitl.evaluate('hover', m)
        self.assertTrue(hitl.can_start(results))
        self.assertIn(hitl.WARN, levels(results))

    def test_solo_gps_no_vuela_solo(self):
        m = dict(HEALTHY, position_source='posición: GPS (adentro deriva)',
                 position_level='warn', in_air=False)
        self.assertFalse(hitl.can_start(hitl.evaluate('hover', m)))

    def test_topico_de_nube(self):
        here = os.path.dirname(__file__)
        path = os.path.join(here, '..', '..', 'uav_wall_mapping', 'config', 'mapper_imx219_stereo.yaml')
        self.assertEqual(hitl.cloud_topic(path), '/stereo/points2')
        self.assertEqual(hitl.cloud_topic('/no/existe.yaml'), '')

    def test_grabacion(self):
        here = os.path.dirname(__file__)
        path = os.path.join(here, '..', '..', 'uav_wall_mapping', 'config', 'mapper_imx219_stereo.yaml')
        replay, record = hitl.replay_topics(path), hitl.record_topics(path)
        self.assertIn('/stereo/points2', replay)
        self.assertIn('/fmu/out/vehicle_local_position_v1', replay)
        # Las salidas del mapper se graban pero NO se reproducen (pisarían las nuevas).
        self.assertIn('/map', record)
        self.assertNotIn('/map', replay)
        self.assertEqual(len(record), len(set(record)))
        self.assertNotIn('/clock', replay)
        self.assertIn('/clock', hitl.replay_topics(path, simulated=True))

    def test_perfil_con_agregados(self):
        here = os.path.join(os.path.dirname(__file__), '..', '..', 'uav_wall_mapping', 'config')
        both = ','.join(os.path.join(here, n) for n in
                        ('mapper_gazebo_stereo.yaml', 'mapper_gazebo_tfluna.yaml'))
        topics = hitl.replay_topics(both)
        self.assertIn('/stereo/points2', topics)
        self.assertIn('/gz/tfluna/scan', topics)

    def test_bateria_baja(self):
        m = dict(HEALTHY, battery_remaining=0.3)
        self.assertFalse(hitl.can_start(hitl.evaluate('hover', m)))

    def test_datos_faltantes_no_rompen(self):
        """Sin ningún dato (agente caído): falla, pero no lanza excepción."""
        results = hitl.evaluate('hover', {})
        self.assertFalse(hitl.can_start(results))
        self.assertIn(hitl.FAIL, levels(results))

    def test_sin_nube(self):
        m = dict(HEALTHY, cloud_hz=0.0, cloud_age=None)
        self.assertFalse(hitl.can_start(hitl.evaluate('banco', m)))

    def test_telemetro_mudo_no_vuela_solo(self):
        m = dict(HEALTHY, range_topic='/tfluna/range', range_hz=0.0)
        self.assertFalse(hitl.can_start(hitl.evaluate('hover', m)))
        self.assertTrue(hitl.can_start(hitl.evaluate('banco', m)))
        ok = dict(HEALTHY, range_topic='/tfluna/range', range_hz=100.0)
        self.assertTrue(hitl.can_start(hitl.evaluate('hover', ok)))

    def test_topico_del_telemetro(self):
        here = os.path.join(os.path.dirname(__file__), '..', '..', 'uav_wall_mapping', 'config')
        both = ','.join(os.path.join(here, n) for n in
                        ('mapper_imx219_stereo.yaml', 'mapper_tfluna.yaml'))
        self.assertEqual(hitl.range_topic(both), '/tfluna/range')
        self.assertEqual(hitl.range_topic(os.path.join(here, 'mapper_imx219_stereo.yaml')), '')

    def test_disco_lleno(self):
        m = dict(HEALTHY, free_disk_gb=0.5)
        self.assertFalse(hitl.can_start(hitl.evaluate('banco', m)))


class ApprovalsTest(unittest.TestCase):
    def test_registro(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(hitl.missing_before('hover', hitl.load_approvals(d)),
                             ['banco', 'a_mano', 'manual'])
            hitl.save_approval('banco', '2026-12-10_banco', d)
            hitl.save_approval('a_mano', '2026-12-10_a_mano', d)
            self.assertEqual(hitl.missing_before('hover', hitl.load_approvals(d)), ['manual'])
            self.assertEqual(hitl.missing_before('banco', hitl.load_approvals(d)), [])

    def test_archivo_roto(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, hitl.APPROVALS_FILE), 'w') as f:
                f.write('{roto')
            self.assertEqual(hitl.load_approvals(d), {})


if __name__ == '__main__':
    unittest.main()
