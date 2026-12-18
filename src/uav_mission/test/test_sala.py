"""config/sala.yaml: carga, validación y traducción a parámetros de los nodos."""
import os
import tempfile
import unittest

from uav_mission import sala
from uav_mission.mission_core import DEFAULTS, validate_params

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SALA_YAML = os.path.join(REPO, 'config', 'sala.yaml')


def _write(text):
    f = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    f.write(text)
    f.close()
    return f.name


def _mission_ok(params):
    merged = dict(DEFAULTS, **params)
    errors, _ = validate_params(lambda name: merged[name])
    return errors


class SalaTest(unittest.TestCase):
    def test_el_archivo_del_repo_es_valido(self):
        cfg = sala.load(SALA_YAML)
        self.assertEqual(sala.problems(cfg), [])
        self.assertEqual(_mission_ok(sala.mission_params(cfg)), [])

    def test_sin_archivo_valen_los_defaults(self):
        cfg = sala.load(None)
        self.assertEqual(cfg, sala.DEFAULTS)
        self.assertEqual(sala.problems(cfg), [])

    def test_sitio_cerrado(self):
        """sala.cerrado pasa a la misión como nav.indoor (por defecto: cerrado)."""
        self.assertTrue(sala.mission_params(sala.load(_write('')))['nav.indoor'])
        cfg = sala.load(_write('sala:\n  cerrado: false\n'))
        self.assertEqual(sala.problems(cfg), [])
        self.assertFalse(sala.mission_params(cfg)['nav.indoor'])
        cfg = sala.load(_write('sala:\n  cerrado: si\n'))
        self.assertTrue(any('sala.cerrado' in p for p in sala.problems(cfg)))

    def test_puertos_serie(self):
        """El TF-Luna va por su propio puerto (adaptador USB-serie)."""
        self.assertEqual(sala.DEFAULTS['dron']['puerto_telemetro'], '/dev/ttyUSB0')
        cfg = sala.load(_write('dron:\n  puerto_telemetro: COM3\n  puerto_px4: 5\n'))
        probs = ' '.join(sala.problems(cfg))
        self.assertIn('dron.puerto_telemetro', probs)
        self.assertIn('dron.puerto_px4', probs)

    def test_clave_mal_escrita(self):
        cfg = sala.load(_write('sala:\n  alutra: 2\n'))
        self.assertTrue(any('sala.alutra' in p for p in sala.problems(cfg)))

    def test_token_viejo_del_panel_solo_avisa(self):
        """Un sala.yaml de antes con `panel.token` sigue valiendo (el panel ya no lo usa)."""
        cfg = sala.load(_write("panel:\n  token: 'abc'\n"))
        self.assertEqual(sala.problems(cfg), [])
        self.assertTrue(any('panel.token' in w for w in sala.obsolete_keys(cfg)))
        self.assertNotIn('token', sala.panel_params(cfg))
        self.assertEqual(sala.obsolete_keys(sala.load(None)), [])

    def test_valores_fuera_de_rango(self):
        cfg = sala.load(_write('sala:\n  velocidad: 9\n  area: [1, 1, 5, 5]\n'
                               'dron:\n  sensor: webcam\n'))
        probs = ' '.join(sala.problems(cfg))
        self.assertIn('sala.velocidad', probs)
        self.assertIn('despegue', probs)
        self.assertIn('dron.sensor', probs)

    def test_dron_simulado_y_fuente_de_posicion(self):
        cfg = sala.load(None)
        self.assertEqual(cfg['simulacion']['dron'], 'ideal')
        self.assertEqual(sala.get_value(cfg, 'simulacion.posicion_efectiva'), 'flujo')
        self.assertEqual(sala.mapper_profile(cfg, 'sim')[0], 'mapper_gazebo_depth.yaml')
        cfg = sala.load(_write('simulacion:\n  dron: lidar\n'))
        self.assertEqual(sala.sim_position(cfg), 'vision')
        cfg = sala.load(_write('simulacion:\n  dron: lidar\n  posicion: gps\n'))
        self.assertEqual(sala.sim_position(cfg), 'gps')
        # El flujo óptico sólo lo lleva el dron ideal.
        cfg = sala.load(_write('simulacion:\n  dron: camara\n  posicion: flujo\n'))
        self.assertTrue(any('flujo' in p for p in sala.problems(cfg)))
        # El dron de hoy: estéreo pasiva (con o sin TF-Luna), posición por visión.
        for name in ('actual', 'actual_tfluna'):
            cfg = sala.load(_write(f'simulacion:\n  dron: {name}\n'))
            self.assertEqual(sala.problems(cfg), [])
            self.assertEqual(sala.sim_position(cfg), 'vision')
            self.assertEqual(sala.mapper_profile(cfg, 'sim')[0], 'mapper_gazebo_stereo.yaml')
            self.assertIn(name, sala.SIM_STEREO)
        self.assertIn('mapper_gazebo_tfluna.yaml', sala.SIM_OVERLAYS['actual_tfluna'])
        self.assertNotIn('actual', sala.SIM_OVERLAYS)
        # Nombre viejo de la clave: sigue andando.
        cfg = sala.load(_write('simulacion:\n  sensor: camara\n'))
        self.assertEqual(sala.problems(cfg), [])
        self.assertEqual(cfg['simulacion']['dron'], 'camara')

    def test_valores_con_forma_equivocada_no_rompen(self):
        for text in ('simulacion:\n  dron: [ideal]\n', 'simulacion:\n',
                     'simulacion: ideal\n', 'dron:\n  sensor: {a: 1}\n'):
            probs = sala.problems(sala.load(_write(text)))
            self.assertTrue(probs, text)

    def test_otro_tamanio_de_dron_sigue_siendo_valido(self):
        for radius, margin in ((0.25, 0.2), (0.45, 0.1), (0.8, 0.5)):
            cfg = sala.load(_write(f'seguridad:\n  radio_dron: {radius}\n  margen: {margin}\n'))
            self.assertEqual(sala.problems(cfg), [])
            self.assertEqual(_mission_ok(sala.mission_params(cfg)), [], (radius, margin))

    def test_los_defaults_no_tocan_los_parametros_probados_de_esquive(self):
        params = sala.mission_params(sala.load(None))
        self.assertFalse(any(k.startswith(('avoid.', 'plan.')) for k in params))

    def test_la_ruta_vuela_a_la_altura_del_mapeo(self):
        params = sala.mission_params(sala.load(_write('sala:\n  altura: 1.6\n')))
        self.assertEqual(params['route.altitude'], params['map_mission.altitude'])
        self.assertEqual(params['route.altitude'], 1.6)

    def test_area_del_escenario_tiene_prioridad(self):
        params = sala.mission_params(sala.load(None), area=[0, 0, 3, 3])
        self.assertEqual(params['map_mission.area'], [0.0, 0.0, 3.0, 3.0])

    def test_perfiles_de_mapper_existen(self):
        config_dir = os.path.join(REPO, 'src', 'uav_wall_mapping', 'config')
        for name, _ in list(sala.SIM_SENSORS.values()) + list(sala.DRONE_SENSORS.values()):
            self.assertTrue(os.path.exists(os.path.join(config_dir, name)), name)
        for names in sala.DRONE_RANGEFINDERS.values():
            for name in names:
                self.assertTrue(os.path.exists(os.path.join(config_dir, name)), name)

    def test_estereo_sin_telemetro_no_vuela_sola(self):
        """Pared lisa + estéreo sola = choque (QA 9g): el dron real no despega solo."""
        cfg = sala.load(_write('dron:\n  sensor: estereo\n  telemetro: ninguno\n'))
        self.assertEqual(sala.problems(cfg), [])          # el archivo está bien...
        self.assertTrue(sala.autonomous_flight_problems(cfg))   # ...pero no vuela solo
        self.assertEqual(sala.main([_write('dron:\n  telemetro: ninguno\n'),
                                    '--vuelo-autonomo']), 1)
        ok = sala.load(_write('dron:\n  sensor: estereo\n  telemetro: tfluna\n'))
        self.assertEqual(sala.autonomous_flight_problems(ok), [])
        self.assertIn('mapper_tfluna.yaml', sala.drone_mapper_configs(ok))
        active = sala.load(_write('dron:\n  sensor: realsense\n  telemetro: ninguno\n'))
        self.assertEqual(sala.autonomous_flight_problems(active), [])

    def test_techo(self):
        cfg = sala.load(_write('sala:\n  altura: 1.5\n  techo: 2.4\n'))
        self.assertEqual(sala.problems(cfg), [])
        params = sala.mission_params(cfg)
        self.assertAlmostEqual(params['safety.max_altitude'], 1.8)
        self.assertEqual(_mission_ok(params), [])
        low = sala.load(_write('sala:\n  altura: 2.0\n  techo: 2.4\n'))
        self.assertTrue(any('sala.altura' in p for p in sala.problems(low)))
        self.assertNotIn('safety.max_altitude', sala.mission_params(sala.load(None)))

    def test_cli_valor(self):
        self.assertEqual(sala.main([SALA_YAML, '--valor', 'panel.puerto']), 0)
        self.assertEqual(sala.main([_write('panel:\n  puerto: -3\n'), '--revisar']), 1)


if __name__ == '__main__':
    unittest.main()
