#!/usr/bin/env python3
"""El panel desde la terminal: ver el estado y mandar las mismas órdenes que los botones.

Lo usa `rmap panel` (que pone puerto y https según config/sala.yaml):

    rmap panel                 estado corto de la misión
    rmap panel orders          órdenes que se pueden mandar
    rmap panel map             = botón "Mapear sala"
    rmap panel abort           = botón "Aterrizar YA"
    rmap panel map_load casa   carga el mapa guardado "casa"
    rmap panel route 2,0 2,3   revisa y vuela una ruta (norte,este en m)

Habla con el servidor por HTTP(S) como la página (cabecera `X-Panel: 1`),
así que anda igual con el dron real, Gazebo o `rmap fake`. Sólo stdlib: no
necesita ROS. El certificado del panel es autofirmado, por eso no se verifica
(la conexión va cifrada igual, que es lo que importa en la red del lab).
"""
import argparse
import json
import ssl
import sys
import urllib.error
import urllib.request

from uav_dashboard.dashboard_core import COMMANDS

# s de espera. En WSL un puerto cerrado de localhost no rechaza: espera todo
# el timeout, así que es corto salvo en las rutas (route_timeout del nodo 20 s).
TIMEOUT = 6.0
ROUTE_TIMEOUT = 25.0
SLOW_ORDERS = ('route', 'route_check')
LIST_ORDERS = 'orders'


def _points(words):
    """['2,0', '2,3'] -> [[2.0, 0.0], [2.0, 3.0]] (norte,este en m, marco del mapa)."""
    try:
        return [[float(v) for v in w.split(',')] for w in words]
    except ValueError:
        raise SystemExit('❌ los puntos van como norte,este (p. ej. 2,0 2,3)') from None


# Órdenes que llevan argumentos: nombre -> (cómo se escriben, palabras -> cuerpo JSON).
ORDER_ARGS = {
    'map_load': ('<nombre del mapa>', lambda words: {'name': ' '.join(words)}),
    'route_check': ('n,e n,e ...', lambda words: {'points': _points(words)}),
    'route': ('n,e n,e ...', lambda words: {'points': _points(words)}),
}


def base_url(host, port, https):
    return f"{'https' if https else 'http'}://{host}:{port}"


def _request(url, data=None, timeout=TIMEOUT):
    """GET (data None) o POST con la cabecera del panel; devuelve el JSON de la respuesta."""
    headers = {'X-Panel': '1', 'Content-Type': 'application/json'} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers,
                                 method='POST' if data is not None else 'GET')
    ctx = ssl._create_unverified_context() if url.startswith('https') else None  # autofirmado
    try:
        with urllib.request.urlopen(req, timeout=timeout, context=ctx) as resp:
            return json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as err:   # 4xx/5xx también traen {"ok", "message"}
        try:
            return json.loads(err.read().decode('utf-8'))
        except ValueError:
            return {'ok': False, 'message': f'HTTP {err.code}'}


def _fmt(value, unit='', digits=1):
    if value is None:
        return '—'
    if isinstance(value, float):
        return f'{value + 0.0:.{digits}f}{unit}'.replace('-0.0', '0.0')   # sin "-0.0 m" en tierra
    return f'{value}{unit}'


def summary_lines(state):
    """Lo mismo que se ve arriba en la página, en pocas líneas."""
    st = state.get('status') or {}
    coverage = st.get('coverage')
    walls = state.get('wall_counts') or {}
    pose = state.get('pose') or {}
    position = state.get('position') or {}
    lines = [
        f"Misión:   {st.get('state_name') or '— (esperando /mission/status)'}  {st.get('message') or ''}".rstrip(),
        f"Mapeado:  {_fmt(100 * coverage if coverage is not None else None, ' %', 0)}"
        f"   paredes planas/irregulares: {walls.get('plana', 0)}/{walls.get('irregular', 0)}"
        f"   obstáculos: {walls.get('obstaculo', 0)}",
        f"Dron:     altura {_fmt(pose.get('alt', st.get('altitude')), ' m')}"
        f"   velocidad {_fmt(st.get('ground_speed'), ' m/s')}"
        f"   a casa {_fmt(st.get('distance_to_home'), ' m')}",
    ]
    if position.get('text'):   # ya viene como "posición: visión" (el mismo texto que la página)
        lines.append(position['text'][0].upper() + position['text'][1:])
    if not state.get('commands_enabled', True):
        lines.append('(panel en sólo lectura: no acepta órdenes)')
    return lines


def order_lines():
    out = []
    for name, (label, _service) in COMMANDS.items():
        usage = ORDER_ARGS.get(name, ('',))[0]
        out.append(f'  {(name + " " + usage).strip():30s} {label}')
    return out


def send_order(url, name, words):
    """POST de la orden; devuelve (ok, mensaje)."""
    if name not in COMMANDS:
        return False, f"orden desconocida '{name}' (ver: rmap panel {LIST_ORDERS})"
    if name in ORDER_ARGS and not words:
        return False, f'falta: rmap panel {name} {ORDER_ARGS[name][0]}'
    body = ORDER_ARGS[name][1](words) if name in ORDER_ARGS else {}
    reply = _request(f'{url}/api/cmd/{name}', json.dumps(body).encode('utf-8'),
                     ROUTE_TIMEOUT if name in SLOW_ORDERS else TIMEOUT)
    return bool(reply.get('ok')), str(reply.get('message') or reply.get('error') or '')


def main(argv=None):
    ap = argparse.ArgumentParser(prog='rmap panel', description=__doc__.split('\n')[0])
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=8443)
    ap.add_argument('--http', action='store_true', help='panel sin cifrar (panel.https: false)')
    ap.add_argument('order', nargs='?', help=f'orden (sin nada: estado; {LIST_ORDERS}: lista)')
    ap.add_argument('words', nargs='*', help='argumentos de la orden')
    args = ap.parse_args(argv)
    url = base_url(args.host, args.port, not args.http)
    if args.order == LIST_ORDERS:
        print('\n'.join(['Órdenes (rmap panel <orden>):'] + order_lines()))
        return 0
    try:
        if args.order is None:
            state = _request(f'{url}/api/state')
            print('\n'.join([f'Panel: {url}/'] + summary_lines(state)))
            return 0
        ok, message = send_order(url, args.order, args.words)
    except (urllib.error.URLError, OSError, ValueError) as exc:
        reason = getattr(exc, 'reason', exc)
        print(f'❌ no hay panel en {url}/ ({reason}). ¿Está corriendo rmap sim/fake/drone?'
              ' ¿Puerto o https distintos en sala.yaml?', file=sys.stderr)
        return 2
    label = COMMANDS.get(args.order, (args.order,))[0]
    print(f"{'✅' if ok else '❌'} {label}: {message or ('OK' if ok else 'falló')}")
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
