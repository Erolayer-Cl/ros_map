"""Certificado autofirmado para servir el panel por HTTPS.

HTTPS cifra todo lo que viaja entre la Jetson y la notebook. Para eso el
servidor necesita un certificado; como el dron no tiene un dominio de internet,
se usa uno **autofirmado**: el cifrado es el mismo, pero el navegador avisa la
primera vez ("la conexión no es privada") porque nadie conocido lo firmó. Se
acepta una vez (o se instala `panel.crt` en la notebook) y listo.

    python3 -m uav_dashboard.certs [carpeta]      # crea panel.crt / panel.key

El panel lo crea solo si falta (`ensure_certificate`). Hace falta `openssl`
(viene en Ubuntu/JetPack).
"""
import ipaddress
import os
import shutil
import socket
import subprocess
import sys

DEFAULT_DIR = os.path.join(os.path.expanduser('~'), '.ros_map', 'panel_cert')
DAYS = 825     # ~2 años: el máximo que aceptan los navegadores sin quejarse de más


def local_addresses():
    """Nombres e IPs con los que se puede llegar a esta máquina."""
    names = {'localhost', socket.gethostname()}
    ips = {'127.0.0.1'}
    try:
        out = subprocess.run(['hostname', '-I'], capture_output=True, text=True, timeout=2).stdout
        ips.update(out.split())
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        ips.update(info[4][0] for info in socket.getaddrinfo(socket.gethostname(), None))
    except OSError:
        pass
    good_ips = set()
    for ip in ips:
        try:
            if ipaddress.ip_address(ip).version == 4:
                good_ips.add(ip)
        except ValueError:
            pass
    return sorted(names), sorted(good_ips)


def ensure_certificate(cert_dir=DEFAULT_DIR, log=print):
    """Devuelve (certfile, keyfile); los crea si no existen. None si no se pudo."""
    cert = os.path.join(cert_dir, 'panel.crt')
    key = os.path.join(cert_dir, 'panel.key')
    if os.path.isfile(cert) and os.path.isfile(key):
        return cert, key
    if shutil.which('openssl') is None:
        log('no está openssl: no se puede crear el certificado del panel')
        return None
    os.makedirs(cert_dir, mode=0o700, exist_ok=True)
    names, ips = local_addresses()
    san = ','.join([f'DNS:{n}' for n in names] + [f'IP:{ip}' for ip in ips])
    cmd = ['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes', '-sha256',
           '-days', str(DAYS), '-subj', '/CN=ros_map panel',
           '-addext', f'subjectAltName={san}', '-keyout', key, '-out', cert]
    try:
        subprocess.run(cmd, check=True, capture_output=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as exc:
        log(f'no se pudo crear el certificado del panel: {exc}')
        return None
    os.chmod(key, 0o600)
    log(f'certificado autofirmado creado en {cert_dir} (válido para {", ".join(names + ips)})')
    return cert, key


def main():
    cert_dir = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_DIR
    if os.path.isfile(os.path.join(cert_dir, 'panel.crt')):
        print(f'ya existe {cert_dir}/panel.crt (borrarlo para crear uno nuevo, p. ej. si cambió la IP)')
        return 0
    return 0 if ensure_certificate(cert_dir) else 1


if __name__ == '__main__':
    sys.exit(main())
