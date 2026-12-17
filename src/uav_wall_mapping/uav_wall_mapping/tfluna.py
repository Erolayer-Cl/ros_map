"""Tramas serie del Benewake TF-Luna -> distancia (Python puro, sin rclpy).

Lo usa `tfluna_node` en la Jetson. Separado del nodo para probarlo con bytes
armados a mano (test_tfluna.py).

Trama UART (115200 8N1, 100 Hz de fábrica), 9 bytes:

    0x59 0x59 distL distH ampL ampH tempL tempH checksum

`dist` en cm, `amp` = fuerza de la señal, checksum = byte bajo de la suma de
los 8 primeros. Hoja de datos: con `amp` < 100 (poca luz de vuelta: nada en
8 m, superficie oscura o rasante) o `amp` = 65535 (saturado) la distancia no
vale. Eso se publica como NaN, "no sé" (`cloud.classify_range`): no se puede
distinguir "no hay nada" de "hay una pared negra".
"""
import math

HEADER = b'\x59\x59'
FRAME_LEN = 9
MIN_AMPLITUDE = 100          # debajo: señal débil, la distancia no vale
SATURATED_AMPLITUDE = 65535  # saturado (muy cerca o reflector): no vale
MAX_BUFFER = 4 * FRAME_LEN   # lo que se guarda sin encontrar cabecera (basura)
CM_PER_M = 100.0


def checksum_ok(frame):
    """True si el último byte es el byte bajo de la suma de los 8 primeros."""
    return len(frame) == FRAME_LEN and (sum(frame[:8]) & 0xFF) == frame[8]


def decode_frame(frame):
    """Trama de 9 bytes ya validada -> (dist_cm, amp, temp_c)."""
    dist = frame[2] | (frame[3] << 8)
    amp = frame[4] | (frame[5] << 8)
    temp = (frame[6] | (frame[7] << 8)) / 8.0 - 256.0
    return dist, amp, temp


def parse_frames(buffer):
    """Saca las tramas válidas de `buffer` (bytes).

    Devuelve `(lecturas, resto)`: `lecturas` es una lista de
    `(dist_cm, amp, temp_c)` y `resto` los bytes de una trama incompleta, para
    juntarlos con lo próximo que llegue del puerto (las lecturas de un puerto
    serie cortan tramas por cualquier lado). Una trama con checksum malo se
    salta byte a byte hasta la próxima cabecera.
    """
    data = bytes(buffer)
    readings = []
    i = 0
    while True:
        start = data.find(HEADER, i)
        if start < 0:
            # Sin cabecera: guardar sólo el último byte (puede ser el primer 0x59).
            rest = data[-1:] if data.endswith(HEADER[:1]) else b''
            return readings, rest
        if len(data) - start < FRAME_LEN:
            return readings, data[start:][-MAX_BUFFER:]
        frame = data[start:start + FRAME_LEN]
        if checksum_ok(frame):
            readings.append(decode_frame(frame))
            i = start + FRAME_LEN
        else:
            i = start + 1


def reading_to_range(dist_cm, amp):
    """Lectura -> metros, o NaN si la hoja de datos dice que no vale."""
    if amp < MIN_AMPLITUDE or amp >= SATURATED_AMPLITUDE:
        return math.nan
    return dist_cm / CM_PER_M
