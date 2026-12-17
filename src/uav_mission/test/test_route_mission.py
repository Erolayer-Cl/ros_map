"""Misión de ruta sobre un mapa guardado (sin ROS): validación y chequeo del ancla."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), 'uav_wall_mapping'))

from uav_mission.mission_core import (DEFAULTS, MissionCore, MissionType, State,  # noqa: E402
                                      validate_params)
from uav_mission.planner import GridPlanner, validate_route  # noqa: E402
from uav_wall_mapping.occupancy import GridSnapshot  # noqa: E402

FREE, WALL = 27, 100
ALIGNED = {'name': 'sala', 'loaded': True, 'agreement': 0.95, 'hits': 500,
           'anchor_n': 0.0, 'anchor_e': 0.0, 'offset_m': 0.05, 'offset_yaw_deg': 0.5}


def room_snapshot():
    """Sala de 10 x 10 m (de -5 a 5) libre y conocida, con un tabique en n = 2
    que deja una puerta en e = 3..4, y desconocido afuera."""
    res = 0.1
    values = np.full((140, 140), -1, dtype=np.int8)   # de -7 a 7 m
    values[20:120, 20:120] = FREE
    values[20:120, [20, 119]] = WALL
    values[[20, 119], 20:120] = WALL
    values[90, 20:120] = WALL                        # tabique en n = 2.0
    values[90, 100:110] = FREE                       # puerta en e = 3..4
    return GridSnapshot(values=values, resolution=res, origin_n=-7.0, origin_e=-7.0)


def planner():
    return GridPlanner(resolution=0.2, inflation_radius=0.45, cost_radius=1.0)


class ValidateRouteTest(unittest.TestCase):

    def check(self, points, **kwargs):
        return validate_route(planner(), room_snapshot(), (0.0, 0.0), points, **kwargs)

    def test_ruta_valida_cruza_la_puerta(self):
        result = self.check([(-3.0, -3.0), (4.0, 3.5)])
        self.assertTrue(result.ok, result.message)
        self.assertEqual(len(result.legs), 2)
        self.assertGreater(result.length, 10.0)            # rodea el tabique por la puerta
        path = result.path()
        self.assertEqual(path[0], (0.0, 0.0))
        self.assertEqual(path[-1], (4.0, 3.5))

    def test_motivos_de_rechazo(self):
        cases = {
            'sobre una pared': [(2.0, 0.0)],
            'sin mapear': [(6.5, 0.0)],
            'menos de': [(-4.8, 0.0)],                       # a 0.2 m de la pared sur
            'geocerca': [(3.0, 3.0)],
            'no es un número': [(float('nan'), 0.0)],
            'no tiene puntos': [],
        }
        for expected, points in cases.items():
            fence = (-4.0, -4.0, 2.5, 2.5) if expected == 'geocerca' else None
            result = self.check(points, fence=fence)
            self.assertFalse(result.ok, expected)
            self.assertIn(expected, result.message)

    def test_sin_mapa(self):
        result = validate_route(planner(), None, (0.0, 0.0), [(1.0, 1.0)])
        self.assertFalse(result.ok)
        self.assertIn('mapa', result.message)

    def test_camino_por_zona_sin_mapear(self):
        snap = room_snapshot()
        snap.values[60:80, 20:120] = -1                    # franja sin mapear de 2 m
        result = validate_route(planner(), snap, (-3.0, 0.0), [(1.0, 0.0)],
                                max_unknown_fraction=0.25)
        self.assertFalse(result.ok)
        self.assertIn('sin mapear', result.message)


class FakeVehicle:
    def __init__(self, core):
        self.core, self.armed, self.offboard, self.pos = core, False, False, np.zeros(3)

    def tick(self, t):
        if self.core.stream_offboard and self.core.setpoint and self.armed:
            self.pos = self.pos + np.clip(np.array(self.core.setpoint[:3]) - self.pos, -0.1, 0.1)
        self.core.update_vehicle(self.pos, (0.0, 0.0, 0.0), 0.0, stamp=t)
        self.core.update_status(self.armed, self.offboard)
        self.core.update_sectors(np.full(72, float('inf')), t)
        self.core.step(t)
        for cmd in self.core.pop_commands():
            if cmd == 'arm':
                self.armed = True
            elif cmd == 'mode_offboard':
                self.offboard = True
            elif cmd == 'land':
                self.offboard = False


def make_core(**overrides):
    params = dict(DEFAULTS)
    params.update(overrides)
    core = MissionCore(param=lambda name: params[name])
    core.update_map(room_snapshot())
    return core


class RouteMissionTest(unittest.TestCase):

    def ready(self, prior=ALIGNED, **overrides):
        core = make_core(**overrides)
        vehicle = FakeVehicle(core)
        vehicle.tick(0.0)
        core.update_prior(prior)
        return core, vehicle

    def test_sin_mapa_cargado_no_arranca(self):
        core, _ = self.ready(prior={'loaded': False})
        ok, msg = core.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertFalse(ok)
        self.assertIn('no hay un mapa cargado', msg)

    def test_dron_lejos_de_donde_se_cargo_el_mapa(self):
        core, _ = self.ready(prior=dict(ALIGNED, anchor_n=2.0))
        ok, msg = core.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertFalse(ok)
        self.assertIn('donde se cargó el mapa', msg)

    def test_mapa_de_esta_sesion_vale_aunque_el_dron_no_este_en_el_ancla(self):
        """Ancla = despegue del mapeo (0, 0); el dron aterrizó en (0.6, 0) y
        el mapa se cargó ahí: lo que cuenta es dónde estaba al cargarlo."""
        core, vehicle = self.ready(prior=dict(ALIGNED, loaded_n=0.0, loaded_e=0.0))
        ok, msg = core.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertTrue(ok, msg)
        core2, _ = self.ready(prior=dict(ALIGNED, anchor_n=-0.6, loaded_n=0.0, loaded_e=0.0))
        ok, msg = core2.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertTrue(ok, msg)
        core3, _ = self.ready(prior=dict(ALIGNED, loaded_n=2.0, loaded_e=0.0))
        ok, msg = core3.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertFalse(ok)
        self.assertIn('donde se cargó el mapa', msg)

    def test_mapa_confirmado_en_vuelo_no_pide_recargarlo(self):
        """Tras una ruta el dron aterriza a 0.5 m de donde se cargó el mapa:
        si ese mapa ya se confirmó en vuelo, la ruta siguiente arranca igual."""
        core, _ = self.ready(prior=dict(ALIGNED, loaded_n=2.0, loaded_e=0.0))
        core._confirmed_prior = core._prior_key()
        ok, msg = core.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertTrue(ok, msg)
        # Otra carga (otra ancla): vuelve a pedir el dron en la marca.
        core.update_prior(dict(ALIGNED, anchor_n=0.3, loaded_n=2.0, loaded_e=0.0))
        ok, msg = core.request_route([(-3.0, -3.0)], 0.2, planner())
        self.assertFalse(ok)

    def test_puntos_basura_o_demasiados(self):
        core, _ = self.ready()
        for points in ([('a', 1)], [(1.0,)], [(math.inf, 0.0)], [(0.0, 0.0)] * 21, None):
            ok, _ = core.request_route(points, 0.1, planner())
            self.assertFalse(ok, points)
        self.assertEqual(core.state, State.IDLE)

    def test_ruta_rechazada_dice_que_punto(self):
        core, _ = self.ready()
        ok, msg = core.request_route([(-3.0, -3.0), (2.0, 0.0)], 0.1, planner())
        self.assertFalse(ok)
        self.assertIn('punto 1', msg)
        self.assertEqual(core.state, State.IDLE)

    def test_no_permitida_en_la_etapa(self):
        core, _ = self.ready(**{'allowed_missions': 'mapeo'})
        ok, msg = core.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertFalse(ok)
        self.assertIn('no se permite', msg)
        core, _ = self.ready(**{'allowed_missions': 'mapeo,ruta'})
        self.assertTrue(core.request_route([(-3.0, -3.0)], 0.1, planner())[0])

    def fly_to_check(self, prior_in_air):
        """Arranca la ruta, despega, gira 360° y deja la concordancia en `prior_in_air`."""
        core, vehicle = self.ready(**{'route.check_timeout': 5.0})
        ok, msg = core.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertTrue(ok, msg)
        self.assertEqual(core.mission, MissionType.ROUTE)
        t = 0.1
        while t < 60.0 and core.state not in (State.NAVIGATE, State.LAND, State.DONE):
            t += 0.05
            if core.state == State.SCAN:
                core.update_prior(prior_in_air)
            vehicle.tick(t)
        return core

    def test_mapa_confirmado_sigue_la_ruta(self):
        core = self.fly_to_check(ALIGNED)
        self.assertEqual(core.state, State.NAVIGATE)
        self.assertEqual(core._goal_kind, 'punto 0')
        self.assertAlmostEqual(core._goal[0], -3.0)          # marco del mapa, no relativo

    def test_mapa_ya_confirmado_no_vuelve_a_girar(self):
        core, vehicle = self.ready()
        core._confirmed_prior = core._prior_key()
        ok, msg = core.request_route([(-3.0, -3.0)], 0.1, planner())
        self.assertTrue(ok, msg)
        states, t = set(), 0.1
        while t < 30.0 and core.state != State.NAVIGATE:
            t += 0.05
            vehicle.tick(t)
            states.add(core.state)
        self.assertEqual(core.state, State.NAVIGATE)
        self.assertNotIn(State.SCAN, states)
        self.assertEqual(core._goal_kind, 'punto 0')

    def test_mapa_que_no_coincide_aterriza(self):
        cases = {'corrido': dict(ALIGNED, offset_m=1.2),
                 'girado': dict(ALIGNED, offset_yaw_deg=-9.0),
                 'cae sobre una pared': dict(ALIGNED, agreement=0.3),
                 'sin datos': dict(ALIGNED, agreement=float('nan'))}
        for label, prior in cases.items():
            core = self.fly_to_check(prior)
            self.assertEqual(core.state, State.LAND, label)
            self.assertEqual(core.goals_reached, 0, label)

    def test_estado_del_previo_basura_es_no_se(self):
        core, _ = self.ready()
        core.update_prior({'loaded': True, 'agreement': 'mucho', 'offset_m': None})
        self.assertEqual(core.prior['agreement'], 0.95)      # se ignoró entero
        core.update_prior({'loaded': True, 'agreement': float('inf')})
        self.assertTrue(math.isnan(core.prior['agreement']))
        core.update_prior(None)                             # no rompe


class RouteParamsTest(unittest.TestCase):

    def errors(self, **overrides):
        params = dict(DEFAULTS)
        params.update(overrides)
        return validate_params(lambda name: params[name])[0]

    def test_allowed_missions_con_comas(self):
        self.assertEqual(self.errors(**{'allowed_missions': 'mapeo, ruta'}), [])
        self.assertTrue(self.errors(**{'allowed_missions': 'mapeo,volar'}))
        self.assertTrue(self.errors(**{'allowed_missions': ''}))

    def test_chequeo_del_ancla_no_se_puede_apagar(self):
        for name, value in (('route.min_agreement', 0.0), ('route.max_offset', 5.0),
                            ('route.max_offset_yaw_deg', 45.0), ('route.max_points', 0)):
            self.assertTrue(self.errors(**{name: value}), name)


if __name__ == '__main__':
    unittest.main()
