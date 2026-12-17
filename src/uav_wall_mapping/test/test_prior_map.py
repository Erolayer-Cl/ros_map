"""Pruebas del mapa previo: guardar, volver a cargar, anclar y medir la concordancia."""
import math
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from uav_wall_mapping.export import save_map_bundle  # noqa: E402
from uav_wall_mapping.mapper_core import MapperConfig, WallMapper  # noqa: E402
from uav_wall_mapping.prior_map import (Anchor, PriorMapError, check_name,  # noqa: E402
                                        list_maps, load_prior)

FLIGHT_HEIGHT = 2.0
ROOM_HALF = 4.0          # sala de 8 x 8 m centrada en el despegue
BOX = (2.0, -2.0)        # caja baja de 1 m de alto, adentro de la sala


def room_points(center=(0.0, 0.0), yaw=0.0, step=0.1):
    """Paredes de la sala (de 0.5 a 3 m de alto) y la caja, en NED."""
    s = np.arange(-ROOM_HALF, ROOM_HALF + 1e-9, step)
    edge = np.full_like(s, ROOM_HALF)
    ne = np.vstack([np.column_stack((edge, s)), np.column_stack((-edge, s)),
                    np.column_stack((s, edge)), np.column_stack((s, -edge))])
    box = np.array([[BOX[0] + dn, BOX[1] + de] for dn in (-0.3, 0.0, 0.3) for de in (-0.3, 0.0, 0.3)])
    c, si = math.cos(yaw), math.sin(yaw)
    out = []
    for pts, heights in ((ne, np.linspace(0.5, 3.0, 6)), (box, np.linspace(0.4, 1.0, 4))):
        rot = np.column_stack((c * pts[:, 0] - si * pts[:, 1], si * pts[:, 0] + c * pts[:, 1]))
        rot += np.asarray(center)
        for h in heights:
            out.append(np.column_stack((rot, np.full(len(rot), -h))))
    return np.vstack(out)


def near_max(snap, north, east, cells=1):
    """Valor máximo en la vecindad de un punto (el anclaje puede correr media celda)."""
    r, c = snap.world_to_cell(north, east)
    window = snap.values[max(0, r - cells):r + cells + 1, max(0, c - cells):c + cells + 1]
    return int(window.max()) if window.size else -1


def mapped_room(home=(0.0, 0.0)):
    """Un mapper que "voló" la sala desde `home` y la vio entera."""
    mapper = WallMapper(MapperConfig())
    mapper.set_home(0.0)
    mapper.update_trajectory((home[0], home[1], 0.0))
    drone = (home[0], home[1], -FLIGHT_HEIGHT)
    pts = room_points(home)
    for k in range(6):
        mapper.integrate(pts, drone, drone, stamp=0.1 * k)
    mapper.extract_walls()
    return mapper


class SaveAndLoadTest(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = self.tmp.name
        self.original = mapped_room(home=(1.0, -2.0))
        save_map_bundle(self.dir, 'sala', self.original, {'fecha': '20261215'})

    def tearDown(self):
        self.tmp.cleanup()

    def test_ida_y_vuelta_conserva_grilla_alturas_y_despegue(self):
        prior = load_prior(self.dir, 'sala')
        snap = self.original.snapshot()
        np.testing.assert_array_equal(prior.values, snap.values)
        self.assertEqual(prior.home_ne, (1.0, -2.0))
        self.assertAlmostEqual(prior.origin_n, snap.origin_n)
        # La altura de lo visto sobrevive (el .pgm la perdía): la caja mide ~1 m.
        r, c = snap.world_to_cell(1.0 + BOX[0], -2.0 + BOX[1])
        self.assertAlmostEqual(float(prior.top[r, c]), 1.0, delta=0.05)
        self.assertGreater(len(prior.walls), 0)
        self.assertEqual(prior.meta['fecha'], '20261215')

    def test_lista_de_mapas(self):
        names = [m['name'] for m in list_maps(self.dir)]
        self.assertEqual(names, ['sala'])
        self.assertEqual(list_maps(os.path.join(self.dir, 'no_existe')), [])

    def test_nombres_que_salen_de_la_carpeta_se_rechazan(self):
        for bad in ('../sala', '/etc/passwd', '', '.oculto', 'a b', 'x' * 200):
            with self.assertRaises(PriorMapError, msg=bad):
                check_name(bad)
        self.assertEqual(check_name('sala_grid.npz'), 'sala')

    def test_mapa_viejo_o_inexistente_da_motivo_claro(self):
        os.remove(os.path.join(self.dir, 'sala_grid.npz'))
        with self.assertRaisesRegex(PriorMapError, 'versión anterior'):
            load_prior(self.dir, 'sala')
        with self.assertRaisesRegex(PriorMapError, 'no existe'):
            load_prior(self.dir, 'otra')

    def test_archivo_roto(self):
        with open(os.path.join(self.dir, 'sala_grid.npz'), 'wb') as fh:
            fh.write(b'basura')
        with self.assertRaises(PriorMapError):
            load_prior(self.dir, 'sala')


class AnchorTest(unittest.TestCase):

    def test_ida_y_vuelta_con_giro(self):
        anchor = Anchor(old_home=(1.0, 2.0), new_home=(10.0, -3.0), offset_n=0.5, yaw=0.3)
        pts = np.array([[4.0, 2.0], [1.0, 7.0]])
        np.testing.assert_allclose(anchor.to_old(anchor.to_new(pts)), pts, atol=1e-9)
        np.testing.assert_allclose(anchor.to_new([[1.0, 2.0]]), [[10.5, -3.0]], atol=1e-9)

    def test_rumbo_90_lleva_el_norte_al_este(self):
        anchor = Anchor(old_home=(0.0, 0.0), new_home=(0.0, 0.0), yaw=math.pi / 2)
        np.testing.assert_allclose(anchor.to_new([[3.0, 0.0]]), [[0.0, 3.0]], atol=1e-9)


class SeedTest(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        save_map_bundle(self.tmp.name, 'sala', mapped_room(home=(0.0, 0.0)))
        self.prior = load_prior(self.tmp.name, 'sala')

    def tearDown(self):
        self.tmp.cleanup()

    def fresh(self, here=(20.0, 5.0), offset=(0.0, 0.0, 0.0)):
        mapper = WallMapper(MapperConfig())
        mapper.set_home(0.0)
        mapper.load_prior(self.prior, (here[0], here[1], 0.0), offset)
        return mapper

    def test_el_mapa_sigue_al_despegue_de_hoy(self):
        """Mismo despegue físico, otro origen del EKF: la pared queda a 4 m del dron."""
        mapper = self.fresh(here=(20.0, 5.0))
        snap = mapper.snapshot()
        # 20 m no es múltiplo de la celda: la pared puede caer en la celda vecina.
        self.assertGreaterEqual(near_max(snap, 20.0 + ROOM_HALF, 5.0), 65)
        self.assertLess(snap.value_at(20.0 + 1.0, 5.0 + 1.0), 50)
        self.assertEqual(snap.value_at(ROOM_HALF, 0.0), -1)     # no quedó en el marco viejo
        status = mapper.prior_status()
        self.assertTrue(status['loaded'])
        self.assertEqual((status['anchor_n'], status['anchor_e']), (20.0, 5.0))

    def test_giro_del_ancla(self):
        mapper = self.fresh(here=(0.0, 0.0), offset=(0.0, 0.0, math.pi / 2))
        snap = mapper.snapshot()
        # La caja estaba en (2, -2): girada 90° queda en (2, 2).
        self.assertGreaterEqual(snap.value_at(2.0, 2.0), 65)
        self.assertLess(snap.value_at(2.0, -2.0), 50)

    def test_lo_vivo_manda_sobre_el_previo(self):
        mapper = self.fresh(here=(0.0, 0.0))
        # La caja ya no está: con el dron bajo (los haces pasan por donde
        # estaba la caja, no por encima) se ve la pared de atrás.
        drone = (0.0, 0.0, -0.8)
        behind = np.array([[ROOM_HALF, -ROOM_HALF + 0.1 * k, -0.6] for k in range(80)]
                          + [[-ROOM_HALF + 0.1 * k, -ROOM_HALF, -0.6] for k in range(80)])
        before = mapper.snapshot().value_at(*BOX)
        for k in range(30):
            mapper.integrate(behind, drone, drone, stamp=1.0 + 0.1 * k)
        self.assertGreaterEqual(before, 65)
        self.assertLess(mapper.snapshot().value_at(*BOX), 65)

    def test_la_caja_baja_no_la_borra_un_rayo_que_pasa_por_encima(self):
        """La altura de lo visto viene en el previo: igual que en el vuelo de mapeo."""
        mapper = self.fresh(here=(0.0, 0.0))
        drone = (0.0, 0.0, -FLIGHT_HEIGHT)
        # Haces a la altura del dron hacia la pared detrás de la caja (pasan a 2 m sobre ella).
        wall = np.array([[ROOM_HALF * 0.9, -ROOM_HALF * 0.9 + 0.02 * k, -FLIGHT_HEIGHT]
                         for k in range(10)])
        for k in range(40):
            mapper.integrate(wall, drone, drone, stamp=1.0 + 0.1 * k)
        self.assertGreaterEqual(mapper.snapshot().value_at(*BOX), 65)

    def test_cargar_en_el_aire_se_rechaza(self):
        mapper = WallMapper(MapperConfig())
        mapper.set_home(0.0)
        with self.assertRaisesRegex(PriorMapError, 'aire'):
            mapper.load_prior(self.prior, (0.0, 0.0, -2.0))

    def test_descargar_en_el_aire_se_rechaza_y_en_tierra_no(self):
        mapper = self.fresh()
        with self.assertRaisesRegex(PriorMapError, 'aire'):
            mapper.unload_prior((0.0, 0.0, -2.0))
        self.assertTrue(mapper.prior_status()['loaded'])
        mapper.unload_prior((0.0, 0.0, 0.0))
        self.assertFalse(mapper.prior_status()['loaded'])

    def test_sin_pose_queda_pendiente_y_se_ancla_con_la_primera(self):
        mapper = WallMapper(MapperConfig())
        mapper.load_prior(self.prior)
        self.assertFalse(mapper.prior_status()['loaded'])
        mapper.update_trajectory((3.0, 4.0, 0.0))
        self.assertTrue(mapper.prior_status()['loaded'])
        self.assertGreaterEqual(near_max(mapper.snapshot(), 3.0 + ROOM_HALF, 4.0), 65)

    def test_mapa_de_esta_sesion_se_ancla_en_su_despegue(self):
        """Mapear, aterrizar a 0.6 m de la marca y cargar ese mapa: mismo
        marco, no se corre (en Gazebo corrido daba "el mapa no coincide")."""
        mapper = WallMapper(MapperConfig())
        mapper.update_trajectory((0.0, 0.0, 0.0))
        mapper.remember_saved('sala', mapper.home_ne)
        for _ in range(2):          # recargarlo da lo mismo
            text = mapper.load_prior(self.prior, (0.6, 0.0, 0.0))
            self.assertIn('mismo despegue', text)
            status = mapper.prior_status()
            self.assertEqual((status['anchor_n'], status['anchor_e']), (0.0, 0.0))
            self.assertEqual((status['loaded_n'], status['loaded_e']), (0.6, 0.0))

    def test_mapa_de_otra_sesion_se_ancla_donde_esta_el_dron(self):
        mapper = WallMapper(MapperConfig())
        mapper.update_trajectory((0.0, 0.0, 0.0))
        mapper.remember_saved('otro', mapper.home_ne)
        mapper.load_prior(self.prior, (0.6, 0.0, 0.0))
        self.assertEqual(mapper.prior_status()['anchor_n'], 0.6)

    def test_reset_olvida_el_previo(self):
        mapper = self.fresh()
        mapper.reset()
        self.assertFalse(mapper.prior_status()['loaded'])
        self.assertEqual(mapper.prior_status()['name'], '')

    def test_concordancia_y_corrimiento_estimado(self):
        """(dn, de, rumbo) del despegue de hoy -> concordancia mínima, corrimiento
        estimado (m) y giro estimado (°), cada uno con su tolerancia."""
        cases = {(0.0, 0.0, 0.0): (0.9, 0.0, 0.0),             # mismo despegue y rumbo
                 (0.1, 0.0, math.radians(2.0)): (0.7, 0.1, 2.0),
                 (1.5, 0.0, 0.0): (0.0, 1.5, 0.0),             # corrido a lo largo de 2 paredes
                 (0.0, 1.0, 0.0): (0.0, 1.0, 0.0),
                 (0.0, 0.0, math.radians(12.0)): (0.0, 0.0, 12.0)}
        for (dn, de, yaw), (min_agreement, shift, turn) in cases.items():
            mapper = self.fresh(here=(0.0, 0.0))
            # La sala real, vista desde un despegue corrido respecto del mapa.
            pts = room_points(center=(-dn, -de), yaw=-yaw)
            drone = (0.0, 0.0, -FLIGHT_HEIGHT)
            self.assertTrue(math.isnan(mapper.prior_status()['agreement']))
            for k in range(5):
                mapper.integrate(pts, drone, drone, stamp=1.0 + 0.1 * k)
            status = mapper.prior_status(with_offset=True)
            label = f'{(dn, de, round(math.degrees(yaw)))}: {status}'
            self.assertGreaterEqual(status['agreement'], min_agreement, label)
            self.assertAlmostEqual(status['offset_m'], shift, delta=0.35, msg=label)
            self.assertAlmostEqual(abs(status['offset_yaw_deg']), turn, delta=2.5, msg=label)


if __name__ == '__main__':
    unittest.main()
