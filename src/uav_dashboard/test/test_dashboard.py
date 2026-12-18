"""Panel HTTP sin ROS: estado, PNG del mapa, órdenes y sus protecciones."""
import json
import shutil
import math
import os
import sys
import threading
import unittest
import urllib.error
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(os.path.dirname(HERE))
for package in ('uav_dashboard', 'uav_wall_mapping'):
    sys.path.insert(0, os.path.join(SRC, package))

from uav_dashboard.dashboard_core import (DashboardServer, DashboardState,  # noqa: E402
                                          occupancy_rgb, position_source)


def _request(url, method='GET', headers=None):
    req = urllib.request.Request(url, method=method, headers=headers or {},
                                 data=b'{}' if method == 'POST' else None)
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, resp.headers, resp.read()
    except urllib.error.HTTPError as err:
        return err.code, err.headers, err.read()


def _png_size(data):
    assert data[:8] == b'\x89PNG\r\n\x1a\n'
    return int.from_bytes(data[16:20], 'big'), int.from_bytes(data[20:24], 'big')


class DashboardTest(unittest.TestCase):

    def setUp(self):
        self.calls = []
        self.state = DashboardState()

        def handler(name):
            self.calls.append(name)
            if name == 'abort':
                raise RuntimeError('servicio caído')
            return True, f'hecho {name}'
        self.server = DashboardServer(self.state, handler, host='127.0.0.1', port=0).start()
        self.base = self.server.url.rstrip('/')

    def tearDown(self):
        self.server.stop()

    def test_pagina_y_estado_vacio(self):
        code, headers, body = _request(self.base + '/')
        self.assertEqual(code, 200)
        self.assertIn(b'<canvas id="map">', body)
        code, _, body = _request(self.base + '/api/state')
        self.assertEqual(code, 200)
        state = json.loads(body)
        self.assertIsNone(state['map'])
        self.assertEqual(state['walls'], [])
        self.assertTrue(state['commands_enabled'])
        code, _, _ = _request(self.base + '/api/map.png')
        self.assertEqual(code, 404)

    def test_mapa_paredes_y_pose(self):
        values = np.full((40, 60), -1, dtype=np.int8)
        values[10:30, 5:55] = 0
        values[10, 5:55] = 100
        self.state.update_map(values, 0.1, origin_n=-2.0, origin_e=-3.0)
        self.state.update_walls([{'id': 3, 'kind': 0, 'points': [(-1.0, -2.5), (-1.0, 2.0)],
                                  'length': 4.5, 'rms': 0.02, 'height_min': 0.3,
                                  'height_max': float('nan')}])
        self.state.update_status({'state_name': 'NAVIGATE', 'message': 'rumbo a frontera',
                                  'coverage': 0.42, 'distance_to_goal': float('nan')})
        self.state.update_pose(1.0, 2.0, -1.5, 0.3)
        self.state.update_pose(1.0, 2.05, -1.5, 0.3)      # < 0.2 m: no suma al rastro
        self.state.update_pose(1.5, 2.0, -1.5, 0.3)
        self.state.update_sectors([1.0, float('inf'), float('nan')], 0.0, 2 * math.pi / 3, 15.0)
        code, _, body = _request(self.base + '/api/state')
        s = json.loads(body)                     # JSON estricto: sin NaN
        self.assertEqual(s['map']['width'], 60)
        self.assertEqual(s['map']['height'], 40)
        self.assertEqual(s['walls'][0]['kind'], 'plana')
        self.assertIsNone(s['walls'][0]['height_max'])
        self.assertEqual(s['wall_counts']['plana'], 1)
        self.assertEqual(s['status']['state_name'], 'NAVIGATE')
        self.assertIsNone(s['status']['distance_to_goal'])
        self.assertAlmostEqual(s['pose']['alt'], 1.5)
        self.assertEqual(len(s['trail']), 2)
        self.assertEqual(s['sectors']['ranges'], [1.0, None, None])
        self.assertIn('NAVIGATE', s['events'][-1]['text'])
        code, headers, png = _request(self.base + '/api/map.png')
        self.assertEqual(code, 200)
        self.assertEqual(headers['Content-Type'], 'image/png')
        self.assertEqual(_png_size(png), (60, 40))

    def test_png_norte_arriba(self):
        values = np.full((3, 2), 0, dtype=np.int8)
        values[2, :] = 100                   # fila 2 = la más al norte
        rgb = occupancy_rgb(values)
        self.assertLess(int(rgb[0, 0, 0]), 40)        # arriba de la imagen: ocupado (oscuro)
        self.assertGreater(int(rgb[2, 0, 0]), 200)    # abajo: libre
        self.assertEqual(tuple(occupancy_rgb(np.full((1, 1), -1, np.int8))[0, 0]), (120, 124, 130))

    def test_fuera_del_area_no_se_dibuja(self):
        from uav_dashboard.dashboard_core import area_mask
        values = np.zeros((40, 40), dtype=np.int8)        # todo libre, 4 x 4 m con origen en (-2, -2)
        mask = area_mask(values.shape, 0.1, -2.0, -2.0, [-1.0, -1.0, 1.0, 1.0], margin=0.0)
        rgb = occupancy_rgb(values, mask)
        self.assertEqual(tuple(rgb[20, 20]), tuple(occupancy_rgb(values)[20, 20]))   # adentro: igual
        self.assertEqual(tuple(rgb[0, 0]), (120, 124, 130))                             # afuera: desconocido
        self.assertIsNone(area_mask(values.shape, 0.1, 0, 0, None))

    def test_ordenes(self):
        code, _, body = _request(self.base + '/api/cmd/pause', 'POST')
        self.assertEqual(code, 403)                       # sin X-Panel
        self.assertEqual(self.calls, [])
        code, _, body = _request(self.base + '/api/cmd/pause', 'POST', {'X-Panel': '1'})
        self.assertEqual((code, json.loads(body)['ok']), (200, True))
        code, _, body = _request(self.base + '/api/cmd/borrar_todo', 'POST', {'X-Panel': '1'})
        self.assertEqual(code, 404)
        code, _, body = _request(self.base + '/api/cmd/abort', 'POST', {'X-Panel': '1'})
        reply = json.loads(body)
        self.assertEqual(code, 200)
        self.assertFalse(reply['ok'])
        self.assertIn('servicio caído', reply['message'])
        code, _, _ = _request(self.base + '/api/cmd/pause', 'GET')
        self.assertEqual(code, 404)                       # GET nunca ejecuta órdenes
        self.assertEqual(self.calls, ['pause', 'abort'])

    def _post_json(self, name, body):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        req = urllib.request.Request(f'{self.base}/api/cmd/{name}', method='POST', data=data,
                                     headers={'X-Panel': '1', 'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, json.loads(resp.read())
        except urllib.error.HTTPError as err:
            return err.code, json.loads(err.read())

    def test_ruta_y_mapa_guardado(self):
        received = []
        server = DashboardServer(self.state, lambda name, args=None: (received.append((name, args))
                                                                      or (True, 'ok')),
                                 host='127.0.0.1', port=0,
                                 maps_lister=lambda: [{'name': 'mapa_1', 'fecha': 'hoy'}]).start()
        base, self.base = self.base, server.url.rstrip('/')
        try:
            code, _, body = _request(self.base + '/api/maps')
            self.assertEqual(json.loads(body)['maps'][0]['name'], 'mapa_1')
            self.assertEqual(self._post_json('route', {'points': [[1, 2], [3.5, -4]]}), (200, {'ok': True, 'message': 'ok'}))
            self.assertEqual(received[-1], ('route', {'points': [(1.0, 2.0), (3.5, -4.0)]}))
            self.assertEqual(self._post_json('map_load', {'name': 'mapa_1'})[0], 200)
            self.assertEqual(received[-1], ('map_load', {'name': 'mapa_1'}))
            bad = {'route': [{'points': []}, {'points': [[1]]}, {'points': [['a', 2]]},
                             {'points': [[1e9, 0]]}, {'points': [[True, 1]]},
                             {'points': [[0, 0]] * 21}, [], b'{roto', b'\xff\xfe'],
                   'map_load': [{'name': '../../etc/passwd'}, {'name': ''}, {'name': '.x'},
                                {'name': 7}, {}]}
            for name, bodies in bad.items():
                for body in bodies:
                    code, reply = self._post_json(name, body)
                    self.assertEqual((code, reply['ok']), (400, False), f'{name} {body!r}')
            self.assertEqual(len(received), 2)            # nada inválido llegó al handler
            # Sin cuerpo en una orden que no lleva: sigue llamando como antes.
            self.assertEqual(self._post_json('pause', b'')[0], 200)
            self.assertEqual(received[-1], ('pause', None))
        finally:
            server.stop()
            self.base = base

    def test_estado_del_mapa_previo_y_camino(self):
        self.state.update_prior({'name': 'sala', 'loaded': True, 'agreement': float('nan'),
                                 'hits': 3, 'offset_m': 0.12, 'offset_yaw_deg': float('inf')})
        self.state.update_route_plan([(0.0, 0.0), (1.0, float('nan')), (2.0, 1.0)])
        s = json.loads(_request(self.base + '/api/state')[2])
        self.assertEqual(s['prior']['name'], 'sala')
        self.assertIsNone(s['prior']['agreement'])
        self.assertIsNone(s['prior']['offset_yaw_deg'])
        self.assertEqual(s['route_plan'], [[0.0, 0.0], [2.0, 1.0]])
        self.assertIn('mapa cargado: sala', s['events'][-1]['text'])

    def test_sin_cabecera_y_solo_lectura(self):
        code, _, _ = _request(self.base + '/api/cmd/map', 'POST')        # sin X-Panel
        self.assertEqual(code, 403)
        server = DashboardServer(self.state, lambda n: (True, ''), host='127.0.0.1', port=0,
                                 allow_commands=False).start()
        try:
            code, _, _ = _request(server.url + 'api/cmd/map', 'POST', {'X-Panel': '1'})
            self.assertEqual(code, 403)
        finally:
            server.stop()

    def test_desde_la_red_las_ordenes_no_piden_token(self):
        """El token se quitó (entorpecía las pruebas): basta la cabecera X-Panel."""
        server = DashboardServer(self.state, lambda n: (True, 'ok'), host='0.0.0.0', port=0).start()
        try:
            code, _, body = _request(server.url + 'api/cmd/map', 'POST', {'X-Panel': '1'})
            self.assertEqual(code, 200)
            self.assertTrue(json.loads(body)['ok'])
            self.assertNotIn('token_required', json.loads(_request(server.url + 'api/state')[2]))
        finally:
            server.stop()

    def test_ordenes_desde_la_terminal(self):
        """`rmap panel`: estado, una orden OK, una que falla y una que no existe."""
        import contextlib
        import io
        from uav_dashboard import panel_cli
        port = ['--host', '127.0.0.1', '--port', str(self.server.server_address[1]), '--http']

        def run(*words):
            out = io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
                code = panel_cli.main(port + list(words))
            return code, out.getvalue()
        code, text = run()
        self.assertEqual(code, 0)
        self.assertIn('Misión:', text)
        self.assertEqual(run('map'), (0, '✅ Mapear sala: hecho map\n'))
        self.assertEqual(self.calls, ['map'])
        self.assertEqual(run('abort')[0], 1)            # el servicio "se cayó"
        self.assertEqual(run('volar')[0], 1)            # no existe
        self.assertEqual(run('map_load')[0], 1)         # falta el nombre
        self.assertEqual(run(panel_cli.LIST_ORDERS)[0], 0)
        import socket
        with socket.socket() as s:      # un puerto libre: nadie escucha ahí
            s.bind(('127.0.0.1', 0))
            free = s.getsockname()[1]
        port[3] = str(free)
        self.assertEqual(run()[0], 2)

    @unittest.skipUnless(shutil.which('openssl'), 'sin openssl')
    def test_https_autofirmado(self):
        import ssl
        import tempfile
        from uav_dashboard.certs import ensure_certificate
        with tempfile.TemporaryDirectory() as tmp:
            cert, key = ensure_certificate(tmp, log=lambda m: None)
            self.assertEqual(ensure_certificate(tmp, log=lambda m: None), (cert, key))  # no lo rehace
            server = DashboardServer(self.state, lambda n: (True, ''), host='127.0.0.1', port=0,
                                     certfile=cert, keyfile=key).start()
            try:
                self.assertTrue(server.url.startswith('https://'))
                ctx = ssl.create_default_context(cafile=cert)    # confiar en el autofirmado
                with urllib.request.urlopen(server.url + 'healthz', timeout=5, context=ctx) as resp:
                    self.assertEqual(resp.status, 200)
                # Entrar con http:// a un puerto https no rompe el servidor.
                try:
                    code = _request(server.url.replace('https', 'http') + 'healthz')[0]
                except (OSError, ValueError):
                    code = None
                self.assertNotEqual(code, 200)
                with urllib.request.urlopen(server.url + 'healthz', timeout=5, context=ctx) as resp:
                    self.assertEqual(resp.status, 200)
            finally:
                server.stop()

    def test_fuente_de_posicion(self):
        self.assertEqual(position_source({}), ('posición: NINGUNA (a ciegas)', 'bad'))
        self.assertEqual(position_source({'cs_in_air': False})[1], 'warn')
        self.assertEqual(position_source({'cs_in_air': True})[1], 'bad')
        self.assertEqual(position_source({'cs_opt_flow': True}),
                         ('posición: flujo óptico', 'ok'))
        self.assertEqual(position_source({'cs_ev_pos': True, 'cs_ev_vel': True})[1], 'ok')
        text, level = position_source({'cs_gnss_pos': True})
        self.assertEqual(level, 'warn')
        self.assertIn('deriva', text)
        # Sitio cerrado: GPS mezclado con flujo también es aviso (la misión no despega).
        self.assertEqual(position_source({'cs_gnss_pos': True, 'cs_opt_flow': True})[1], 'warn')
        # Inercia pura: aunque quede una bandera vieja, es "a ciegas".
        self.assertEqual(position_source({'cs_opt_flow': True,
                                          'cs_inertial_dead_reckoning': True})[1], 'bad')
        self.state.update_position_source({'cs_opt_flow': True})
        self.state.update_position_source({'cs_opt_flow': True})
        snap = self.state.snapshot()
        self.assertEqual(snap['position']['text'], 'posición: flujo óptico')
        self.assertLess(snap['position_age'], 1.0)
        self.assertEqual(sum('flujo' in str(e) for e in snap.get('events', [])), 1)

    def test_entradas_basura_no_rompen(self):
        with self.assertRaises(ValueError):
            self.state.update_map(np.zeros((0, 3)), 0.1, 0, 0)
        with self.assertRaises(ValueError):
            self.state.update_map(np.zeros((3, 3)), float('nan'), 0, 0)
        self.state.update_pose(float('nan'), 0.0, 0.0)       # se ignora
        self.state.update_walls([{'points': [(float('nan'), 1.0)]}, {'points': []}])
        self.state.update_path([(float('inf'), 0.0), (1.0, 2.0)])
        s = json.loads(_request(self.base + '/api/state')[2])
        self.assertIsNone(s['pose'])
        self.assertEqual(s['walls'], [])
        self.assertEqual(s['path'], [[1.0, 2.0]])

    def test_concurrencia(self):
        values = np.zeros((50, 50), dtype=np.int8)
        stop = threading.Event()

        def writer():
            k = 0
            while not stop.is_set():
                values[k % 50, :] = (k * 7) % 100
                self.state.update_map(values, 0.1, 0.0, 0.0)
                self.state.update_pose(k * 0.01, 0.0, -1.0, 0.0)
                k += 1
        thread = threading.Thread(target=writer)
        thread.start()
        try:
            for _ in range(30):
                self.assertEqual(_request(self.base + '/api/state')[0], 200)
                code, _, png = _request(self.base + '/api/map.png')
                self.assertEqual(code, 200)
                self.assertEqual(_png_size(png), (50, 50))
        finally:
            stop.set()
            thread.join()


if __name__ == '__main__':
    unittest.main()
