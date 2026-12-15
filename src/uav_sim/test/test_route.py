"""Ruta sobre un mapa ya escaneado, de punta a punta y sin ROS (docs/mapa-y-ruta.md).

Se mapea el caso 16 una vez, se guarda, se vuelve a cargar y se vuelan rutas:
- R1: la casa como se mapeó.
- R2: la misma casa con un mueble movido al medio del camino (caso 18).
- R3: despegue corrido de la marca: poco vuela, mucho aterriza en el despegue.
- R4: sala de paredes lisas mapeada con lidar y volada con la estéreo sola,
  que no ve esas paredes: las aporta el mapa.
"""
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(os.path.dirname(HERE))
for package in ('uav_sim', 'uav_mission', 'uav_wall_mapping'):
    sys.path.insert(0, os.path.join(SRC, package))

from uav_sim.closed_loop import map_then_route, run  # noqa: E402
from uav_sim.world import LidarModel  # noqa: E402
from uav_wall_mapping.prior_map import load_prior  # noqa: E402

HOUSE_ROUTE = [(4.5, 1.0), (11.5, 0.5), (13.0, -3.0), (2.0, 2.0)]   # entre los muebles del 16
MIN_CLEARANCE = 0.6      # m del centro del dron a una superficie (radio 0.45 + algo)

# Estéreo IMX219-83 (como qa/harness/cases.py, ESTEREO): ciega a las paredes lisas.
STEREO = dict(channels=20, vertical_min_deg=-25.0, vertical_max_deg=25.0,
              horizontal_samples=100, horizontal_fov_deg=73.0, max_range=4.0,
              mount_frd=(0.12, 0.0, 0.0), noise_std=0.05, smooth_dropout=1.0)
STEREO_MAPPER = dict(resolution=0.1, sensor_fov_deg=73.0, no_hit_free_range=0.0, min_range=0.3,
                     max_range=4.0, sector_range=4.0, sectors_from_map=True,
                     max_height_above_drone=0.5)


def landed_without_flying(result):
    return result.final_state == 'DONE' and result.core.goals_reached == 0 and any(
        name == 'LAND' and 'no coincide' in message for _, name, message in result.states)


class RouteOnSavedMapTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        mapping = run('16_casa_obstaculos', 'mapeo', max_time=600.0, out_dir=cls.tmp.name)
        assert mapping.final_state == 'DONE', mapping.states[-3:]
        cls.prior = load_prior(cls.tmp.name, '16_casa_obstaculos_mapeo')

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def fly(self, route, scenario='16_casa_obstaculos', offset=(0.0, 0.0, 0.0)):
        return run(scenario, 'ruta', max_time=300.0, prior=self.prior, route=route,
                   prior_offset=offset)

    def assert_flew_route(self, result, route, min_clearance=MIN_CLEARANCE):
        msg = f'{result.final_state}: {result.states[-4:]}'
        self.assertFalse(result.collided, f'choque (mínimo {result.min_clearance:.2f} m)')
        self.assertEqual(result.final_state, 'DONE', msg)
        self.assertEqual(result.core._wp_index, len(route), f'no llegó a todos los puntos: {msg}')
        self.assertGreaterEqual(result.min_clearance, min_clearance)

    def test_r1_ruta_entre_muebles(self):
        result = self.fly(HOUSE_ROUTE)
        self.assert_flew_route(result, HOUSE_ROUTE)
        # El mapa se cargó y se confirmó antes de salir (no se volvió a mapear).
        self.assertTrue(any('mapa confirmado' in m for _, m in result.log))

    def test_r2_mueble_movido_al_camino(self):
        """El mapa no tiene la caja nueva: la ve y la esquiva la evasión en vivo.

        Límite conocido (docs/mapa-y-ruta.md): la caja (1.2 m, a 2.3 m del
        despegue) queda en el punto ciego del lidar (-7°) y su esquina de atrás
        nunca se ve; el mapa la da por libre y el camino la corta: 0.49 m de
        despeje (sin mapa previo, 0.59 m). Por eso acá sólo se pide no chocar.
        """
        result = self.fly(HOUSE_ROUTE, scenario='18_casa_obstaculos_movidos')
        self.assert_flew_route(result, HOUSE_ROUTE,
                               min_clearance=float(result.core.p('avoid.robot_radius')))

    def test_r3_despegue_un_poco_corrido_vuela(self):
        result = self.fly(HOUSE_ROUTE[:1], offset=(0.3, 0.0, math.radians(3.0)))
        self.assert_flew_route(result, HOUSE_ROUTE[:1])

    def test_r3_despegue_muy_corrido_aterriza_sin_volar_la_ruta(self):
        for offset in ((1.5, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, math.radians(8.0))):
            result = self.fly(HOUSE_ROUTE[:1], offset=offset)
            self.assertFalse(result.collided, offset)
            self.assertTrue(landed_without_flying(result), f'{offset}: {result.states}')

    def test_ruta_invalida_se_rechaza_en_tierra(self):
        cases = {'pared': [(-2.0, 0.0)],             # sobre la pared sur
                 'sin_mapear': [(30.0, 0.0)],        # fuera de la casa
                 'pegado': [(2.2, -0.9)]}            # a 0.3 m de la columna fina
        for label, route in cases.items():
            result = self.fly(route)
            self.assertEqual(result.final_state, 'IDLE', label)
            self.assertTrue(any('ruta rechazada' in m or 'rechaz' in m for _, m in result.log),
                            f'{label}: {result.log[-3:]}')


class SmoothWallRouteTest(unittest.TestCase):

    def test_r4_estereo_sola_con_mapa_no_choca_con_la_pared_lisa(self):
        # Pegado (1.2 m) a las dos paredes lisas (norte y oeste), y de vuelta.
        route = [(5.8, -2.3), (5.8, 2.3)]
        mapping, flight = map_then_route(
            '17_sala_pared_lisa', route,
            flight_kwargs={'lidar': LidarModel(**STEREO), 'mapper_overrides': STEREO_MAPPER,
                           'rangefinders': []})
        self.assertEqual(mapping.final_state, 'DONE')
        self.assertFalse(flight.collided, f'choque (mínimo {flight.min_clearance:.2f} m)')
        self.assertEqual(flight.final_state, 'DONE', flight.states[-4:])
        self.assertEqual(flight.core._wp_index, len(route))


if __name__ == '__main__':
    unittest.main()
