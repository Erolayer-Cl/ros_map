#!/usr/bin/env python3
"""Panel de control por HTTP: estado del dron, mapa 2D con las paredes y botones.

Python puro (stdlib + numpy), sin rclpy: lo usan `dashboard_node` (con ROS) y
`closed_loop --panel` (simulación offline), y lo prueba `test_dashboard.py`.

- `DashboardState`: lo último que se sabe (mapa, paredes, estado de la misión,
  pose, camino), protegido con un lock. Todo en NED relativo al despegue
  (norte, este), como el resto del stack.
- `DashboardServer`: `ThreadingHTTPServer` con
    GET  /                  la página (web/index.html)
    GET  /api/state         JSON con todo menos la imagen del mapa
    GET  /api/map.png       la grilla como PNG (norte arriba, 1 px = 1 celda)
    GET  /api/maps          mapas guardados que se pueden cargar (para la ruta)
    POST /api/cmd/<nombre>  orden (mapear, pausar, volver...) -> {"ok", "message"}
                            `map_load`, `route` y `route_check` llevan un cuerpo
                            JSON ({"name"} / {"points": [[n, e], ...]})

Seguridad: el panel puede mandar a despegar o aterrizar al dron. Las órdenes
sólo se aceptan por POST con la cabecera `X-Panel: 1` (un formulario de otra
página no puede ponerla sin un preflight CORS, que este servidor no contesta)
y, si se configuró `token`, con `X-Token: <token>`. `allow_commands=False`
deja el panel en sólo lectura. Por defecto escucha en todas las interfaces
para verlo desde la estación en tierra: en una red que no es de confianza,
usar `token` o `host: 127.0.0.1` + túnel SSH.
"""

import json
import math
import os
import secrets
import ssl
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import numpy as np

from uav_wall_mapping.export import png_bytes

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web')

# Órdenes que entiende el panel: nombre -> (etiqueta, servicio ROS que llama el nodo).
# "start" es la misión por waypoints: el botón sólo se ve en las etapas de
# `rmap hitl` que la usan (hover, obstaculo). Fuera de una etapa la misión
# del dron real sólo permite mapear y volar rutas (allowed_missions), así que
# no hace nada.
COMMANDS = {
    'map': ('Mapear sala', '/mission/map'),
    'start': ('Empezar prueba', '/mission/start'),
    'pause': ('Pausar', '/mission/pause'),
    'resume': ('Seguir', '/mission/resume'),
    'cancel': ('Volver a casa', '/mission/cancel'),
    'abort': ('Aterrizar YA', '/mission/abort'),
    'map_save': ('Guardar mapa', '/map/save'),
    'map_reset': ('Borrar mapa', '/map/reset'),
    # Con argumentos (ARG_PARSERS): mapa guardado + ruta (docs/mapa-y-ruta.md).
    'map_load': ('Cargar mapa', '/map/load'),
    'route_check': ('Revisar ruta', '/mission/route'),
    'route': ('Volar ruta', '/mission/route'),
}
MAX_ROUTE_POINTS = 20
MAX_COORDINATE = 1000.0   # m: un clic más lejos que esto es basura
MAP_NAME_CHARS = set('abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-')


class BadArguments(ValueError):
    """Cuerpo de una orden que no se acepta. El mensaje va al usuario."""


def parse_map_load(body):
    """{"name": "mapa_2026..."} -> {"name"}; sólo letras, números y _ . -"""
    name = body.get('name') if isinstance(body, dict) else None
    if not isinstance(name, str) or not 0 < len(name) <= 80 or name.startswith('.') \
            or not set(name) <= MAP_NAME_CHARS:
        raise BadArguments('nombre de mapa inválido')
    return {'name': name}


def parse_route(body):
    """{"points": [[n, e], ...]} (marco del mapa) -> {"points": [(n, e), ...]}."""
    points = body.get('points') if isinstance(body, dict) else None
    if not isinstance(points, list) or not points:
        raise BadArguments('la ruta no tiene puntos')
    if len(points) > MAX_ROUTE_POINTS:
        raise BadArguments(f'demasiados puntos ({len(points)}; máximo {MAX_ROUTE_POINTS})')
    out = []
    for i, p in enumerate(points):
        if not isinstance(p, (list, tuple)) or len(p) != 2:
            raise BadArguments(f'punto {i}: hace falta [norte, este]')
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in p):
            raise BadArguments(f'punto {i}: no son números')
        n, e = float(p[0]), float(p[1])
        if not (math.isfinite(n) and math.isfinite(e)) or max(abs(n), abs(e)) > MAX_COORDINATE:
            raise BadArguments(f'punto {i}: fuera de rango')
        out.append((n, e))
    return {'points': out}


# Órdenes que llevan cuerpo JSON: nombre -> validador (cuerpo -> argumentos).
ARG_PARSERS = {'map_load': parse_map_load, 'route': parse_route, 'route_check': parse_route}

WALL_KINDS = {0: 'plana', 1: 'irregular', 2: 'obstaculo'}
TRAIL_STEP = 0.2       # m entre puntos del rastro
TRAIL_MAX = 20000      # puntos (4 km a 0.2 m)


def _num(value, digits=3):
    """float JSON-safe: NaN/inf -> None (JSON no los admite)."""
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(value):
        return None
    return round(value, digits)


AREA_MARGIN = 0.6   # m alrededor del área de mapeo que se siguen dibujando (las paredes del borde)


def area_mask(shape, resolution, origin_n, origin_e, area, margin=AREA_MARGIN):
    """Celdas dentro de `area` [n0, e0, n1, e1] (+ margen); None = sin recorte."""
    if not area or len(area) != 4:
        return None
    n0, e0, n1, e1 = (float(v) for v in area)
    n0, n1 = sorted((n0, n1))
    e0, e1 = sorted((e0, e1))
    rows = origin_n + (np.arange(shape[0]) + 0.5) * resolution
    cols = origin_e + (np.arange(shape[1]) + 0.5) * resolution
    inside_r = (rows >= n0 - margin) & (rows <= n1 + margin)
    inside_c = (cols >= e0 - margin) & (cols <= e1 + margin)
    return inside_r[:, None] & inside_c[None, :]


def occupancy_rgb(values, mask=None):
    """Valores de OccupancyGrid (-1, 0..100) -> RGB con la fila 0 = norte máximo.

    Desconocido gris medio, libre casi blanco, ocupado de gris a negro según la
    probabilidad (así se ve también lo "dudoso"). Con `mask`, lo de afuera se
    dibuja como desconocido: los haces que pasan por encima de una pared
    "ven" espacio fuera de la sala y ensuciaban el plano.
    """
    values = np.asarray(values)
    out = np.empty(values.shape + (3,), dtype=np.uint8)
    out[...] = (120, 124, 130)
    known = values >= 0
    if mask is not None:
        known &= mask
    prob = np.clip(values.astype(np.float32), 0.0, 100.0) / 100.0
    shade = (236.0 - prob * 226.0).astype(np.uint8)
    for channel, tint in enumerate((0, 2, 6)):
        layer = out[..., channel]
        layer[known] = np.clip(shade[known].astype(np.int32) + tint, 0, 255).astype(np.uint8)
    return out[::-1]


def walls_from_mapper(walls):
    """`walls.Wall` del mapper (Python puro) -> dicts para `update_walls`."""
    out = []
    for w in walls or []:
        out.append({'id': int(w.id), 'kind': int(w.kind),
                    'points': [(float(v[0]), float(v[1])) for v in np.asarray(w.vertices)],
                    'length': w.length, 'rms': w.rms,
                    'height_min': getattr(w, 'height_min', float('nan')),
                    'height_max': getattr(w, 'height_max', float('nan'))})
    return out


def position_source(flags):
    """(texto, nivel) de la fuente de posición horizontal del EKF de PX4.

    `flags`: dict con los campos de `estimator_status_flags` (cs_*). Nivel:
    'ok' (visión o flujo óptico: lo que sirve en interiores), 'warn' (usa GPS,
    solo o mezclado: adentro salta y tuerce el plano, y con nav.indoor la
    misión no despega) o 'bad' (sin fuente: navegación a ciegas por inercia).
    """
    used = []
    if flags.get('cs_ev_pos') or flags.get('cs_ev_vel'):
        used.append('visión')
    if flags.get('cs_opt_flow'):
        used.append('flujo óptico')
    if flags.get('cs_gnss_pos') or flags.get('cs_gnss_vel') or flags.get('cs_gps'):
        used.append('GPS')
    if not used and 'cs_in_air' in flags and not flags['cs_in_air']:
        # En tierra PX4 no fusiona el flujo óptico (empieza al despegar).
        return 'posición: todavía ninguna (en tierra)', 'warn'
    if not used or flags.get('cs_inertial_dead_reckoning'):
        return 'posición: NINGUNA (a ciegas)', 'bad'
    level = 'warn' if 'GPS' in used else 'ok'
    text = 'posición: ' + ' + '.join(used)
    if level == 'warn':
        text += ' (adentro deriva: la misión no despega)'
    return text, level


class DashboardState:
    """Lo último que se sabe del dron y del mapa. Thread-safe."""

    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self._map = None            # dict con values, resolution, origin_n, origin_e
        self._map_version = 0
        self._png_cache = (None, b'')
        self._walls = []
        self._walls_stamp = None
        self._status = {}
        self._status_stamp = None
        self._pose = None
        self._pose_stamp = None
        self._path = []
        self._trail = []
        self._sectors = None
        self._events = []
        self._info = {}
        self._position = None
        self._position_stamp = None
        self._prior = None
        self._route_plan = []

    # ---------------- entradas ----------------
    def set_info(self, **info):
        """Datos fijos para mostrar (escenario, sensor, área de mapeo...)."""
        with self._lock:
            self._info.update(info)

    def update_map(self, values, resolution, origin_n, origin_e):
        values = np.asarray(values, dtype=np.int8)
        if values.ndim != 2 or values.size == 0:
            raise ValueError(f'mapa con forma inválida {values.shape}')
        if not (math.isfinite(resolution) and resolution > 0):
            raise ValueError(f'resolución inválida {resolution}')
        with self._lock:
            self._map = {'values': values.copy(), 'resolution': float(resolution),
                         'origin_n': float(origin_n), 'origin_e': float(origin_e),
                         'stamp': self._clock()}
            self._map_version += 1

    def update_walls(self, walls):
        """`walls`: lista de dicts {id, kind (0/1/2 o nombre), points [(n, e), ...],
        length, rms, height_min, height_max}."""
        clean = []
        for w in walls or []:
            kind = w.get('kind', 0)
            kind_name = WALL_KINDS.get(kind, kind) if not isinstance(kind, str) else kind
            pts = [(_num(p[0]), _num(p[1])) for p in w.get('points', [])]
            pts = [p for p in pts if None not in p]
            if not pts:
                continue
            clean.append({'id': int(w.get('id', len(clean))), 'kind': kind_name, 'points': pts,
                          'length': _num(w.get('length'), 2), 'rms': _num(w.get('rms'), 3),
                          'height_min': _num(w.get('height_min'), 2),
                          'height_max': _num(w.get('height_max'), 2)})
        with self._lock:
            self._walls = clean
            self._walls_stamp = self._clock()

    def update_status(self, status):
        with self._lock:
            previous = self._status.get('state_name')
            self._status = {k: (_num(v) if isinstance(v, float) else v) for k, v in status.items()}
            self._status_stamp = self._clock()
            name = self._status.get('state_name')
            if name and name != previous:
                self._event(f'{name}: {self._status.get("message", "")}'.strip(': '))

    def update_pose(self, north, east, down, yaw=None, armed=None):
        if not all(math.isfinite(float(v)) for v in (north, east, down)):
            return
        with self._lock:
            self._pose = {'n': _num(north), 'e': _num(east), 'alt': _num(-down),
                          'yaw': _num(yaw) if yaw is not None else None, 'armed': armed}
            self._pose_stamp = self._clock()
            last = self._trail[-1] if self._trail else None
            if last is None or math.hypot(north - last[0], east - last[1]) >= TRAIL_STEP:
                self._trail.append((_num(north, 2), _num(east, 2)))
                if len(self._trail) > TRAIL_MAX:
                    del self._trail[:len(self._trail) - TRAIL_MAX]

    def update_position_source(self, flags):
        """Banderas del EKF de PX4 (`estimator_status_flags`, como dict)."""
        text, level = position_source(flags)
        with self._lock:
            previous = self._position['text'] if self._position else None
            self._position = {'text': text, 'level': level}
            self._position_stamp = self._clock()
            if text != previous:
                self._event(text)

    def update_path(self, points_ne):
        with self._lock:
            self._path = [(_num(n, 2), _num(e, 2)) for n, e in points_ne
                          if math.isfinite(n) and math.isfinite(e)]

    def update_prior(self, status):
        """Estado del mapa previo (`PriorMapStatus` / `mapper.prior_status()`)."""
        with self._lock:
            previous = self._prior.get('name') if self._prior else None
            self._prior = {'name': str(status.get('name', ''))[:120],
                           'loaded': bool(status.get('loaded', False)),
                           'agreement': _num(status.get('agreement'), 3),
                           'hits': int(status.get('hits', 0) or 0),
                           'offset_m': _num(status.get('offset_m'), 2),
                           'offset_yaw_deg': _num(status.get('offset_yaw_deg'), 1)}
            if self._prior['name'] != previous and self._prior['name']:
                self._event(f'mapa cargado: {self._prior["name"]}')

    def update_route_plan(self, points_ne):
        """Camino A* de la última ruta revisada (para dibujarlo)."""
        with self._lock:
            self._route_plan = [(_num(n, 2), _num(e, 2)) for n, e in points_ne
                                if math.isfinite(n) and math.isfinite(e)]

    def update_sectors(self, ranges, angle_offset, increment, range_max):
        """Histograma polar de obstáculos (rumbo NED del sector 0, incremento, m)."""
        with self._lock:
            self._sectors = {'ranges': [_num(r, 2) if math.isfinite(r) else None for r in ranges],
                             'angle_offset': _num(angle_offset, 4), 'increment': _num(increment, 5),
                             'range_max': _num(range_max, 2), 'stamp': self._clock()}

    def clear_trail(self):
        with self._lock:
            self._trail = []

    def log_event(self, text):
        with self._lock:
            self._event(text)

    def _event(self, text):
        self._events.append({'t': round(self._clock(), 2), 'text': str(text)[:300]})
        del self._events[:-40]

    # ---------------- salidas ----------------
    def _age(self, stamp, now):
        return None if stamp is None else round(now - stamp, 2)

    def snapshot(self):
        """Todo el estado como dict JSON-serializable (sin la imagen del mapa)."""
        now = self._clock()
        with self._lock:
            grid = None
            if self._map is not None:
                h, w = self._map['values'].shape
                values = self._map['values']
                known = int(np.count_nonzero(values >= 0))
                grid = {'version': self._map_version, 'width': int(w), 'height': int(h),
                        'resolution': self._map['resolution'],
                        'origin_n': self._map['origin_n'], 'origin_e': self._map['origin_e'],
                        'known_m2': round(known * self._map['resolution'] ** 2, 1),
                        'occupied_cells': int(np.count_nonzero(values >= 65)),
                        'age': self._age(self._map['stamp'], now)}
            counts = {'plana': 0, 'irregular': 0, 'obstaculo': 0}
            for w in self._walls:
                counts[w['kind']] = counts.get(w['kind'], 0) + 1
            sectors = None
            if self._sectors is not None:
                sectors = dict(self._sectors)
                sectors['age'] = self._age(sectors.pop('stamp'), now)
            return {
                'time': round(now, 2),
                'info': dict(self._info),
                'map': grid,
                'walls': list(self._walls),
                'wall_counts': counts,
                'walls_age': self._age(self._walls_stamp, now),
                'status': dict(self._status),
                'status_age': self._age(self._status_stamp, now),
                'pose': dict(self._pose) if self._pose else None,
                'pose_age': self._age(self._pose_stamp, now),
                'position': dict(self._position) if self._position else None,
                'position_age': self._age(self._position_stamp, now),
                'path': list(self._path),
                'route_plan': list(self._route_plan),
                'prior': dict(self._prior) if self._prior else None,
                'trail': list(self._trail),
                'sectors': sectors,
                'events': list(self._events),
                'commands': {k: v[0] for k, v in COMMANDS.items()},
            }

    def map_png(self):
        """(versión, bytes PNG) del mapa; (0, b'') si todavía no hay mapa."""
        with self._lock:
            if self._map is None:
                return 0, b''
            version = self._map_version
            if self._png_cache[0] == version:
                return version, self._png_cache[1]
            m = self._map
            values = m['values']
            mask = area_mask(values.shape, m['resolution'], m['origin_n'], m['origin_e'],
                             self._info.get('area'))
        data = png_bytes(occupancy_rgb(values, mask), compression=3)
        with self._lock:
            if self._map_version == version:
                self._png_cache = (version, data)
        return version, data


LOOPBACK = ('127.0.0.1', 'localhost', '::1')


class _Handler(BaseHTTPRequestHandler):
    server_version = 'ros_map_panel/1.0'
    protocol_version = 'HTTP/1.1'

    # El servidor (DashboardServer) cuelga acá: state, command_handler, token...
    def log_message(self, fmt, *args):  # noqa: D401 - silencioso (lo usa el nodo en vuelo)
        logger = getattr(self.server, 'access_log', None)
        if logger:
            logger(fmt % args)

    def _send(self, code, body, content_type, extra_headers=None):
        self.send_response(code)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        for key, value in (extra_headers or {}).items():
            self.send_header(key, value)
        self.end_headers()
        if self.command != 'HEAD':
            self.wfile.write(body)

    def _json(self, code, obj):
        body = json.dumps(obj, ensure_ascii=False, allow_nan=False).encode('utf-8')
        self._send(code, body, 'application/json; charset=utf-8')

    def do_HEAD(self):  # noqa: N802
        self.do_GET()

    def do_GET(self):  # noqa: N802
        path = urlparse(self.path).path
        try:
            if path in ('/', '/index.html'):
                self._send(HTTPStatus.OK, self.server.index_html(), 'text/html; charset=utf-8',
                           {'Content-Security-Policy': "default-src 'self'; style-src 'self' "
                            "'unsafe-inline'; script-src 'self' 'unsafe-inline'; img-src 'self' data:"})
            elif path == '/api/state':
                snap = self.server.state.snapshot()
                snap['commands_enabled'] = self.server.allow_commands
                snap['token_required'] = bool(self.server.token)
                self._json(HTTPStatus.OK, snap)
            elif path == '/api/maps':
                self._json(HTTPStatus.OK, {'maps': self.server.list_maps()})
            elif path == '/api/map.png':
                version, data = self.server.state.map_png()
                if not data:
                    self._json(HTTPStatus.NOT_FOUND, {'error': 'todavía no hay mapa'})
                else:
                    self._send(HTTPStatus.OK, data, 'image/png', {'X-Map-Version': str(version)})
            elif path == '/healthz':
                self._send(HTTPStatus.OK, b'ok\n', 'text/plain')
            else:
                self._json(HTTPStatus.NOT_FOUND, {'error': f'no existe {path}'})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:  # noqa: BLE001 - un error del panel nunca tumba al nodo
            self._safe_error(exc)

    def do_POST(self):  # noqa: N802
        path = urlparse(self.path).path
        try:
            length = int(self.headers.get('Content-Length') or 0)
            if length > 4096 or length < 0:
                self._json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, {'ok': False, 'message': 'cuerpo demasiado grande'})
                return
            raw = self.rfile.read(length) if length else b''
            if not path.startswith('/api/cmd/'):
                self._json(HTTPStatus.NOT_FOUND, {'ok': False, 'message': f'no existe {path}'})
                return
            name = path[len('/api/cmd/'):]
            if self.headers.get('X-Panel') != '1':
                self._json(HTTPStatus.FORBIDDEN, {'ok': False, 'message': 'falta la cabecera X-Panel: 1'})
                return
            if self.server.token and self.headers.get('X-Token') != self.server.token:
                self._json(HTTPStatus.UNAUTHORIZED, {'ok': False, 'message': 'token incorrecto'})
                return
            if not self.server.allow_commands:
                self._json(HTTPStatus.FORBIDDEN, {'ok': False, 'message': 'panel en sólo lectura'})
                return
            if name not in COMMANDS:
                self._json(HTTPStatus.NOT_FOUND, {'ok': False, 'message': f'orden desconocida {name!r}'})
                return
            args = None
            if name in ARG_PARSERS:
                try:
                    args = ARG_PARSERS[name](json.loads(raw.decode('utf-8') or 'null'))
                except (ValueError, UnicodeDecodeError) as exc:   # BadArguments o JSON roto
                    message = str(exc) if isinstance(exc, BadArguments) else 'cuerpo JSON inválido'
                    self._json(HTTPStatus.BAD_REQUEST, {'ok': False, 'message': message})
                    return
            ok, message = self.server.run_command(name, args)
            self.server.state.log_event(f'orden {name}: {"OK" if ok else "FALLÓ"} {message}')
            self._json(HTTPStatus.OK, {'ok': bool(ok), 'message': str(message)})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:  # noqa: BLE001
            self._safe_error(exc)

    def _safe_error(self, exc):
        try:
            self._json(HTTPStatus.INTERNAL_SERVER_ERROR, {'ok': False, 'error': repr(exc)})
        except Exception:  # noqa: BLE001
            pass


class DashboardServer(ThreadingHTTPServer):
    """Servidor HTTP del panel. `command_handler(nombre) -> (ok, mensaje)`."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, state, command_handler=None, host='0.0.0.0', port=8080, token='',
                 allow_commands=True, access_log=None, certfile=None, keyfile=None,
                 maps_lister=None):
        self.state = state
        self.command_handler = command_handler
        self.maps_lister = maps_lister   # () -> [{name, fecha, ...}] (prior_map.list_maps)
        self.token = token or ''
        self.allow_commands = bool(allow_commands) and command_handler is not None
        # Desde la red, con órdenes y sin token, cualquiera en el WiFi podía
        # aterrizar el dron: se inventa un token y se muestra al arrancar.
        self.token_generated = False
        if self.allow_commands and not self.token and host not in LOOPBACK:
            self.token = secrets.token_urlsafe(6)
            self.token_generated = True
        self.access_log = access_log
        self._index_cache = None
        self._thread = None
        super().__init__((host, int(port)), _Handler)
        self.tls = bool(certfile)
        if self.tls:
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.minimum_version = ssl.TLSVersion.TLSv1_2
            ctx.load_cert_chain(certfile, keyfile)
            # El saludo TLS se hace en el hilo de cada conexión, no en accept():
            # un cliente lento no traba al resto.
            self.socket = ctx.wrap_socket(self.socket, server_side=True,
                                          do_handshake_on_connect=False)

    @property
    def url(self):
        host, port = self.server_address[:2]
        if host in ('0.0.0.0', ''):
            host = '127.0.0.1'
        return f'{"https" if self.tls else "http"}://{host}:{port}/'

    def handle_error(self, request, client_address):
        # Un navegador que rechaza el certificado autofirmado (antes de que el
        # usuario lo acepte) o alguien que entra con http:// a un puerto https
        # cortan el saludo TLS: es normal, no es un error del panel.
        exc = sys.exc_info()[1]
        if isinstance(exc, (ssl.SSLError, ConnectionError, TimeoutError)):
            return
        super().handle_error(request, client_address)

    def index_html(self):
        if self._index_cache is None:
            with open(os.path.join(WEB_DIR, 'index.html'), 'rb') as fh:
                self._index_cache = fh.read()
        return self._index_cache

    def list_maps(self):
        if self.maps_lister is None:
            return []
        try:
            return list(self.maps_lister())[:200]
        except Exception:  # noqa: BLE001 - una carpeta rara no tumba el panel
            return []

    def run_command(self, name, args=None):
        """`command_handler(nombre)`, o `(nombre, args)` si la orden lleva argumentos."""
        try:
            result = (self.command_handler(name) if args is None
                      else self.command_handler(name, args))
        except Exception as exc:  # noqa: BLE001 - el handler llama a servicios ROS
            return False, f'error: {exc!r}'
        if isinstance(result, tuple) and len(result) == 2:
            return bool(result[0]), str(result[1])
        return bool(result), ''

    def start(self):
        """Sirve en un hilo daemon; devuelve self."""
        self._thread = threading.Thread(target=self.serve_forever, name='panel_http', daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self.shutdown()
        self.server_close()
