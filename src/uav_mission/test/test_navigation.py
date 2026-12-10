"""Pruebas de la evasión VFH+, el planificador A* y la exploración (sin ROS)."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), 'uav_wall_mapping'))

from uav_mission.avoidance import (AvoidConfig, VfhAvoider, angle_diff, braking_distance,  # noqa: E402
                                   max_safe_speed)
from uav_mission.exploration import find_frontiers, lawnmower_waypoints  # noqa: E402
from uav_mission.planner import GridPlanner, path_lookahead, path_remaining_length  # noqa: E402
from uav_wall_mapping.occupancy import GridSnapshot  # noqa: E402

INF = float('inf')


def free_sectors():
    return np.full(72, INF)


class AvoidanceTest(unittest.TestCase):

    def setUp(self):
        self.avoider = VfhAvoider(AvoidConfig())

    def test_clear_path_goes_straight(self):
        cmd = self.avoider.update(free_sectors(), 0.3, 10.0, 0.0)
        self.assertFalse(cmd.deviated)
        self.assertAlmostEqual(cmd.direction, 0.3)
        self.assertAlmostEqual(cmd.speed_scale, 1.0)

    def test_wall_ahead_deviates(self):
        ranges = free_sectors()
        ranges[66:72] = 2.5        # pared al frente, un poco hacia el oeste
        ranges[0:7] = 2.5
        cmd = self.avoider.update(ranges, 0.0, 10.0, 0.0)
        self.assertTrue(cmd.deviated)
        self.assertGreater(abs(cmd.direction), math.radians(35))

    def _inside_box_margin(self):
        """Sectores medidos en Gazebo (casa 15, estéreo): la caja a 0.61 m al
        sur, la pared este a 1.5 m y el tabique a 2.4 m al norte."""
        ranges = free_sectors()
        ranges[37] = 0.61                       # 185°: la caja
        ranges[40:49] = 0.8                     # 200-240°: su esquina
        ranges[14:22] = 1.5                     # 70-105°: pared este
        ranges[66:72] = 2.4
        ranges[0:7] = 2.4                       # norte: tabique
        return ranges

    def test_inside_margin_without_seeing_an_exit_turns_to_look(self):
        """Dentro del margen de la caja el VFH ve todo tapado. Si la cámara
        sólo mira la caja, girar a buscar la salida (antes: quieto para
        siempre, "rodeado", y el dron no volvía al despegue)."""
        live = free_sectors()
        seen = np.zeros(72, dtype=bool)
        seen[36:50] = True                      # 180-245°: mirando la caja
        cmd = self.avoider.update(self._inside_box_margin(), math.radians(282), 4.6, 3.6,
                                  live_ranges=live, seen=seen)
        self.assertTrue(cmd.blocked)
        self.assertTrue(cmd.unseen)

    def test_obstacle_beyond_goal_does_not_block(self):
        ranges = free_sectors()
        ranges[0] = 3.0
        cmd = self.avoider.update(ranges, 0.0, 1.0, 0.0)   # objetivo a 1 m, pared a 3 m
        self.assertFalse(cmd.deviated)

    def test_emergency_moves_away(self):
        ranges = free_sectors()
        ranges[18] = 0.6          # algo pegado al Este
        cmd = self.avoider.update(ranges, 0.0, 10.0, 0.0)
        self.assertTrue(cmd.emergency)
        self.assertAlmostEqual(abs(cmd.direction), math.pi / 2, delta=0.1)   # hacia el Oeste

    def test_map_memory_alone_does_not_trigger_emergency(self):
        """Un punto que sólo está en la memoria del mapa frena/desvía pero no
        hace huir: la emergencia la decide el sensor en vivo."""
        ranges = free_sectors()
        ranges[18] = 0.6
        cmd = self.avoider.update(ranges, 0.0, 10.0, 0.0, live_ranges=free_sectors())
        self.assertFalse(cmd.emergency)
        live = free_sectors()
        live[18] = 0.6
        cmd = self.avoider.update(ranges, 0.0, 10.0, 0.0, live_ranges=live)
        self.assertTrue(cmd.emergency)

    def test_escape_speed_is_absolute(self):
        ranges = free_sectors()
        ranges[18] = 0.6
        cmd = VfhAvoider(AvoidConfig(escape_speed=0.75)).update(ranges, 0.0, 10.0, 0.0)
        self.assertAlmostEqual(cmd.max_speed, 0.75)

    def test_escape_only_towards_seen_sectors(self):
        """Cámara mirando al norte, algo pegado al norte: atrás nunca se vio,
        así que no se retrocede a ciegas: se frena en el lugar."""
        ranges = free_sectors()
        ranges[0] = 0.6
        seen = np.zeros(72, dtype=bool)
        seen[63:72] = True
        seen[0:10] = True
        cmd = self.avoider.update(ranges, 0.0, 10.0, 0.0, seen=seen)
        self.assertTrue(cmd.emergency)
        self.assertIsNone(cmd.direction)
        self.assertEqual(cmd.max_speed, 0.0)
        # Con lidar 360° (todo visto) sí se aleja hacia el sur.
        cmd = VfhAvoider(AvoidConfig()).update(ranges, 0.0, 10.0, 0.0)
        self.assertAlmostEqual(abs(cmd.direction), math.pi, delta=0.1)

    def test_escape_avoids_wall_behind(self):
        ranges = free_sectors()
        ranges[0] = 0.6               # algo al norte
        ranges[33:40] = 1.0           # y una pared al sur
        cmd = self.avoider.update(ranges, 0.0, 10.0, 0.0)
        self.assertTrue(cmd.emergency)
        self.assertIsNotNone(cmd.direction)
        self.assertGreater(abs(math.degrees(cmd.direction)), 30)
        self.assertLess(abs(math.degrees(cmd.direction)), 150)

    def test_deviation_only_towards_seen(self):
        ranges = free_sectors()
        ranges[66:72] = 2.5
        ranges[0:7] = 2.5
        seen = np.zeros(72, dtype=bool)
        seen[60:72] = True
        seen[0:12] = True             # la cámara ve ±60°, la pared tapa ±35°
        cmd = self.avoider.update(ranges, 0.0, 10.0, 0.0, seen=seen)
        self.assertTrue(cmd.deviated)
        self.assertLessEqual(abs(math.degrees(cmd.direction)), 60)

    def test_surrounded_is_blocked(self):
        # Anillo a 1.2 m: no hay hacia dónde avanzar ni despacio (radio + margen
        # = 0.95 m deja 0.25 m, menos que creep_min_travel).
        cmd = self.avoider.update(np.full(72, 1.2), 0.0, 10.0, 0.0)
        self.assertTrue(cmd.blocked)
        self.assertIsNone(cmd.direction)

    def test_creeps_through_gap_the_vfh_sees_closed(self):
        # Todo a 1.5 m salvo un hueco de 25° al frente: el agrandado angular
        # (±39° a 1.5 m) lo tapa, pero el dron entra por el corredor: tiene que
        # avanzar despacio por ahí en vez de quedar "rodeado" (caso 16).
        ranges = np.full(72, 1.5)
        ranges[[70, 71, 0, 1, 2]] = np.inf
        cmd = self.avoider.update(ranges, 0.0, 10.0, 0.0)
        self.assertFalse(cmd.blocked)
        self.assertTrue(cmd.creep)
        self.assertAlmostEqual(cmd.direction, 0.0, delta=math.radians(6))
        self.assertLessEqual(cmd.max_speed, self.avoider.cfg.creep_speed)
        # Desactivado: vuelve a ser "rodeado".
        self.avoider.cfg.creep_min_travel = 0.0
        self.assertTrue(self.avoider.update(ranges, 0.0, 10.0, 0.0).blocked)


class BrakingTest(unittest.TestCase):
    """Frenado físico: v_max(d) = −a·t + √((a·t)² + 2·a·d)."""

    def test_max_speed_inverts_braking_distance(self):
        for v in (0.5, 1.5, 3.0, 8.0):
            for a, t in ((1.0, 0.4), (3.0, 0.1), (2.0, 0.9)):
                d = braking_distance(v, a, t)
                self.assertAlmostEqual(max_safe_speed(d, a, t), v, places=6)
        self.assertEqual(max_safe_speed(-0.5, 1.0, 0.4), 0.0)

    def test_px4_cp_example(self):
        # Ejemplo de la doc de investigación (PX4 CP sin jerk): 2 m libres,
        # a = 3 m/s², sin retardo -> sqrt(2·3·2) = 3.46 m/s.
        self.assertAlmostEqual(max_safe_speed(2.0, 3.0, 0.0), math.sqrt(12.0), places=6)

    def test_speed_limit_falls_with_distance_and_latency(self):
        avoider = VfhAvoider(AvoidConfig(max_decel=1.0, latency=0.4))
        ranges = free_sectors()
        ranges[0] = 4.0                      # pared al frente a 4 m
        near = avoider.update(ranges, 0.0, 20.0, 0.0)
        ranges[0] = 8.0
        far = avoider.update(ranges, 0.0, 20.0, 0.0)
        old = avoider.update(ranges, 0.0, 20.0, 0.0, data_age=0.6)
        self.assertLess(near.max_speed, far.max_speed)
        self.assertLess(old.max_speed, far.max_speed)
        # Con lo libre exactamente igual a la distancia a mantener, no se avanza.
        ranges[0] = avoider.keep_distance()
        self.assertAlmostEqual(avoider.limit_for(ranges, 0.0)[1], 0.0, places=6)

    def test_side_wall_does_not_brake(self):
        avoider = VfhAvoider(AvoidConfig())
        ranges = free_sectors()
        ranges[15:22] = 1.6                  # pared paralela 1.6 m al este, yendo al norte
        cmd = avoider.update(ranges, 0.0, 20.0, 0.0)
        self.assertFalse(cmd.deviated)
        self.assertEqual(cmd.max_speed, INF)

    def test_lookahead_grows_with_speed(self):
        avoider = VfhAvoider(AvoidConfig(lookahead=4.0, max_decel=1.0, latency=0.4))
        ranges = free_sectors()
        ranges[0] = 7.0                      # obstáculo a 7 m: a 1 m/s no importa
        slow = avoider.update(ranges, 0.0, 30.0, 0.0, speed=1.0)
        fast = avoider.update(ranges, 0.0, 30.0, 0.0, speed=4.0)
        self.assertFalse(slow.deviated)
        self.assertTrue(fast.deviated)
        self.assertGreater(fast.block_range, 7.0)

    def test_sensor_range_caps_speed(self):
        avoider = VfhAvoider(AvoidConfig(max_decel=1.0, latency=0.4))
        cmd = avoider.update(free_sectors(), 0.0, 30.0, 0.0, sensor_range=6.0)
        self.assertAlmostEqual(cmd.max_speed, max_safe_speed(6.0 - avoider.keep_distance(),
                                                             1.0, 0.4), places=6)

    def test_obstacle_beside_corridor_does_not_stop(self):
        # Esquina a 1 m, 75° del rumbo: el VFH deja pasar (queda a 0.97 m del
        # eje, fuera del corredor de 0.95 m) y el frenado no tiene que trabar.
        avoider = VfhAvoider(AvoidConfig())
        ranges = free_sectors()
        ranges[15] = 1.0
        cmd = avoider.update(ranges, 0.0, 20.0, 0.0)
        self.assertFalse(cmd.deviated)
        self.assertEqual(cmd.max_speed, INF)


def u_trap_snapshot():
    """Mapa 30x30 m a 0.15 m con una U abierta hacia el sur entre el dron y el objetivo."""
    res = 0.15
    size = 200
    values = np.zeros((size, size), dtype=np.int8)
    origin = -15.0

    def cell(n, e):
        return int((n - origin) / res), int((e - origin) / res)

    r0, c0 = cell(8.0, -4.0)
    r1, c1 = cell(8.3, 4.0)
    values[r0:r1, c0:c1] = 100                  # fondo de la U
    r0, c0 = cell(3.0, -4.0)
    values[r0:r1, c0:c0 + 2] = 100              # brazo oeste
    r0, c1 = cell(3.0, 4.0)
    values[r0:r1, c1 - 2:c1] = 100              # brazo este
    return GridSnapshot(values=values, resolution=res, origin_n=origin, origin_e=origin)


class PlannerTest(unittest.TestCase):

    def test_path_leaves_u_trap(self):
        snap = u_trap_snapshot()
        planner = GridPlanner()
        result = planner.plan(snap, (5.0, 0.0), (12.0, 0.0))
        self.assertTrue(result.ok, result.reason)
        path = np.asarray(result.path)
        # El camino tiene que salir por un costado de la U (|este| > 4 m)...
        self.assertGreater(np.max(np.abs(path[:, 1])), 4.0)
        # ...y ningún punto del camino puede caer en una celda ocupada.
        for n, e in path:
            self.assertLess(snap.value_at(n, e), 65)

    def test_two_meter_door_is_passable(self):
        """Pared con una puerta de 2 m: el A* (inflado 0.65 m medido en la
        grilla fina) tiene que cruzarla y no rodear."""
        res = 0.15
        values = np.zeros((200, 200), dtype=np.int8)
        origin = -15.0
        row = int((8.0 - origin) / res)
        values[row:row + 2, :] = 100
        c0, c1 = int((0.0 - origin) / res), int((2.0 - origin) / res)
        values[row:row + 2, c0:c1] = 0
        snap = GridSnapshot(values=values, resolution=res, origin_n=origin, origin_e=origin)
        result = GridPlanner(inflation_radius=0.65).plan(snap, (2.0, 1.0), (14.0, 1.0))
        self.assertTrue(result.ok, result.reason)
        path = np.asarray(result.path)
        self.assertLess(np.max(np.abs(path[:, 1] - 1.0)), 1.0)

    def test_unknown_space_is_traversable(self):
        snap = GridSnapshot(values=np.full((100, 100), -1, dtype=np.int8), resolution=0.2,
                            origin_n=-10.0, origin_e=-10.0)
        result = GridPlanner().plan(snap, (0.0, 0.0), (25.0, 3.0))
        self.assertTrue(result.ok)

    def test_lookahead(self):
        point = path_lookahead([(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)], (9.0, 0.5), 3.0)
        self.assertAlmostEqual(point[0], 10.0, delta=0.05)
        self.assertAlmostEqual(point[1], 2.0, delta=0.05)

    def test_remaining_length_grows_less_than_straight_line(self):
        """Rodear para entrar por una puerta: la línea recta al objetivo crece,
        lo que falta por el camino baja. El progreso se mide con lo segundo."""
        path = [(0.0, 0.0), (0.0, 8.0), (-6.0, 8.0), (-6.0, 0.0)]
        before, after = (0.0, 1.0), (0.0, 5.0)
        goal = np.array(path[-1])
        self.assertGreater(np.hypot(*(goal - after)), np.hypot(*(goal - before)))
        self.assertAlmostEqual(path_remaining_length(path, before), 21.0, delta=0.01)
        self.assertAlmostEqual(path_remaining_length(path, after), 17.0, delta=0.01)
        # Corrido 1 m del camino: se suma lo que falta para volver a él.
        self.assertAlmostEqual(path_remaining_length(path, (1.0, 5.0)), 18.0, delta=0.01)


def door_snapshot(width):
    """Pared en n=10 de este a oeste con una puerta de `width` m centrada en e=0."""
    res = 0.15
    origin = -15.0
    values = np.zeros((200, 200), dtype=np.int8)
    row = int((10.0 - origin) / res)
    east = origin + (np.arange(200) + 0.5) * res
    values[row:row + 2, np.abs(east) > width / 2.0] = 100
    return GridSnapshot(values=values, resolution=res, origin_n=origin, origin_e=origin)


class NarrowPassageTest(unittest.TestCase):

    def planner(self):
        return GridPlanner(inflation_radius=0.65, narrow_inflation_radius=0.55,
                           narrow_clearance=0.8)

    def test_door_is_flagged_narrow(self):
        result = self.planner().plan(door_snapshot(1.5), (5.0, 0.0), (15.0, 0.0))
        self.assertTrue(result.ok, result.reason)
        self.assertTrue(result.narrow)
        self.assertLess(abs(max(abs(p[1]) for p in result.path)), 0.5)   # derecho por la puerta

    def test_wide_door_is_not_narrow(self):
        result = self.planner().plan(door_snapshot(3.0), (5.0, 0.0), (15.0, 0.0))
        self.assertTrue(result.ok)
        self.assertFalse(result.narrow)

    def test_skirting_one_wall_is_not_narrow(self):
        snap = u_trap_snapshot()
        result = self.planner().plan(snap, (5.0, 0.0), (12.0, 0.0))
        self.assertTrue(result.ok)
        self.assertFalse(result.narrow)

    def test_corridor_mode_goes_through_door(self):
        """Puerta de 1.5 m a ~2.8 m: con el margen normal la evasión ve el hueco
        tapado; en modo angosto (margen chico + prueba de corredor) va derecho."""
        ranges = np.full(72, INF)
        for deg in (15, 20, 25, 30, -15, -20, -25, -30):
            ranges[(deg // 5) % 72] = 0.75 / math.sin(math.radians(abs(deg)))
        normal = VfhAvoider(AvoidConfig(safety_margin=0.35))
        self.assertTrue(normal.update(ranges, 0.0, 10.0, 0.0).deviated)
        narrow = VfhAvoider(AvoidConfig(safety_margin=0.1, corridor_mode=True))
        cmd = narrow.update(ranges, 0.0, 10.0, 0.0)
        self.assertFalse(cmd.deviated)
        self.assertAlmostEqual(cmd.direction, 0.0)


class ExplorationTest(unittest.TestCase):

    def test_frontier_between_free_and_unknown(self):
        values = np.full((100, 100), -1, dtype=np.int8)
        values[:, :50] = 0                       # mitad oeste libre, este desconocida
        snap = GridSnapshot(values=values, resolution=0.2, origin_n=0.0, origin_e=0.0)
        frontiers = find_frontiers(snap, area=(0.0, 0.0, 20.0, 20.0))
        self.assertTrue(frontiers)
        biggest = max(frontiers, key=lambda f: f.size)
        self.assertAlmostEqual(biggest.target[1], 9.9, delta=0.3)

    def test_ring_frontier_is_split_around_the_drone(self):
        """Lo visto rodeado por UNA frontera en anillo (cámara de poco
        alcance): tiene que dar varios objetivos lejos del centro, no uno al
        lado del dron (el mapeo terminaba como completo con 30 %, QA 9i)."""
        values = np.full((150, 150), -1, dtype=np.int8)
        rr, cc = np.mgrid[:150, :150]
        values[np.hypot(rr - 75, cc - 75) < 30] = 0          # disco libre de 6 m de radio
        snap = GridSnapshot(values=values, resolution=0.2, origin_n=-15.0, origin_e=-15.0)
        frontiers = find_frontiers(snap, area=(-15.0, -15.0, 15.0, 15.0), min_size=5)
        self.assertGreaterEqual(len(frontiers), 6)
        for f in frontiers:
            self.assertGreater(math.hypot(*f.target), 4.5, f)
        self.assertEqual(sum(f.size for f in frontiers),
                         sum(f.size for f in find_frontiers(snap, area=(-15.0, -15.0, 15.0, 15.0),
                                                            min_size=5, max_extent=1e9)))

    def test_no_frontier_when_area_known(self):
        values = np.zeros((100, 100), dtype=np.int8)
        snap = GridSnapshot(values=values, resolution=0.2, origin_n=0.0, origin_e=0.0)
        self.assertEqual(find_frontiers(snap, area=(2.0, 2.0, 18.0, 18.0)), [])

    def test_lawnmower_covers_area(self):
        wps = lawnmower_waypoints((0.0, 0.0, 30.0, 12.0), spacing=4.0)
        easts = sorted({round(p[1], 2) for p in wps})
        self.assertEqual(easts[0], 1.0)
        self.assertEqual(easts[-1], 11.0)
        self.assertTrue(all(abs(b[0] - a[0]) > 1.0 or abs(b[1] - a[1]) <= 4.01
                            for a, b in zip(wps[:-1], wps[1:])))


if __name__ == '__main__':
    unittest.main()
