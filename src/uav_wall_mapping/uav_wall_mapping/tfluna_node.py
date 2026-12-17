#!/usr/bin/env python3
"""TF-Luna por UART -> `sensor_msgs/Range` en `/tfluna/range` (Jetson).

Es lo que espera `config/mapper_tfluna.yaml`. Cableado (adaptador USB-serie
CP2102 o UART de 3.3 V): pin 1 +5 V, pin 2 RX -> TX del adaptador, pin 3 TX ->
RX, pin 4 GND, pin 5 SIN CONECTAR (a GND pasa a I2C). Ver docs/sensores.md.

    ros2 run uav_wall_mapping tfluna_node --ros-args -p port:=/dev/ttyUSB0

Lee el puerto con termios (biblioteca estándar: sin pyserial). La cuenta de
las tramas está en `tfluna.py`. Lectura no válida (señal débil o saturada) =
NaN, "no sé"; nunca `max_range`, que el mapper tomaría como "libre".
"""
import math
import os
import termios
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

from uav_wall_mapping.guard import GuardedNodeMixin
from uav_wall_mapping.tfluna import parse_frames, reading_to_range

BAUD_RATES = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
              57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
              460800: termios.B460800, 921600: termios.B921600}
READ_PERIOD = 0.005          # s: 200 Hz de lectura para una salida de 100 Hz
READ_CHUNK = 256             # bytes por lectura (≈ 28 tramas)
REOPEN_PERIOD = 2.0          # s entre intentos de abrir el puerto
SILENCE_WARN = 1.0           # s sin tramas válidas para avisar
# Hoja de datos del TF-Luna.
MIN_RANGE = 0.2
MAX_RANGE = 8.0
FIELD_OF_VIEW = math.radians(2.0)


def open_serial(port, baud):
    """Abre `port` en modo crudo 8N1, no bloqueante. Devuelve el descriptor."""
    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0                                         # iflag: crudo
        attrs[1] = 0                                         # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL   # 8N1
        attrs[3] = 0                                         # lflag: sin eco ni líneas
        attrs[4] = attrs[5] = BAUD_RATES[baud]
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)
    except Exception:
        os.close(fd)
        raise
    return fd


class TfLunaNode(GuardedNodeMixin, Node):

    def __init__(self):
        super().__init__('tfluna_node')
        d = self.declare_parameter
        d('port', '/dev/ttyUSB0')
        d('baud', 115200)
        d('topic', '/tfluna/range')
        d('frame_id', 'tfluna_link')
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        if int(p('baud')) not in BAUD_RATES:
            raise ValueError(f"baud = {p('baud')}: uno de {sorted(BAUD_RATES)}")
        self._fd = None
        self._buffer = b''
        self._last_open_try = -math.inf
        self._last_valid = time.monotonic()
        self._count = 0
        self._invalid = 0
        self.pub = self.create_publisher(Range, p('topic'), qos_profile_sensor_data)
        self.create_timer(READ_PERIOD, self._read)
        self.create_timer(10.0, self._report)

    def _ensure_open(self):
        """Abre el puerto si no está abierto (reintenta cada REOPEN_PERIOD)."""
        if self._fd is not None:
            return True
        now = time.monotonic()
        if now - self._last_open_try < REOPEN_PERIOD:
            return False
        self._last_open_try = now
        port = self.get_parameter('port').value
        try:
            self._fd = open_serial(port, int(self.get_parameter('baud').value))
        except OSError as exc:
            self.get_logger().error(f'TF-Luna: no se puede abrir {port}: {exc} '
                                    '(¿conectado? ¿usuario en el grupo dialout?)',
                                    throttle_duration_sec=10.0)
            return False
        self.get_logger().info(f'TF-Luna: leyendo {port}')
        self._last_valid = now
        return True

    def _close(self, reason):
        self.get_logger().warn(f'TF-Luna: se cerró el puerto ({reason}); reintentando')
        try:
            os.close(self._fd)
        except OSError:
            pass
        self._fd = None
        self._buffer = b''

    def _read(self):
        if not self._ensure_open():
            return
        try:
            chunk = os.read(self._fd, READ_CHUNK)
        except BlockingIOError:
            chunk = b''
        except OSError as exc:          # adaptador desenchufado
            self._close(exc)
            return
        if chunk:
            readings, self._buffer = parse_frames(self._buffer + chunk)
            for dist_cm, amp, _ in readings:
                self._publish(reading_to_range(dist_cm, amp))
        if time.monotonic() - self._last_valid > SILENCE_WARN:
            self.get_logger().warn('TF-Luna: no llegan tramas válidas (¿TX/RX cruzados? '
                                   '¿pin 5 a GND? ¿115200?)', throttle_duration_sec=5.0)

    def _publish(self, distance):
        self._last_valid = time.monotonic()
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('frame_id').value
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = FIELD_OF_VIEW
        msg.min_range = MIN_RANGE
        msg.max_range = MAX_RANGE
        msg.range = float(distance)
        self.pub.publish(msg)
        self._count += 1
        self._invalid += int(math.isnan(distance))

    def _report(self):
        if self._count:
            self.get_logger().info(f'TF-Luna: {self._count / 10.0:.0f} Hz, '
                                   f'{100.0 * self._invalid / self._count:.0f} % sin señal')
        self._count = self._invalid = 0

    def destroy_node(self):
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TfLunaNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
