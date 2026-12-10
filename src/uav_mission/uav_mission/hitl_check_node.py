#!/usr/bin/env python3
"""Chequeo previo de una prueba física: escucha N segundos y escribe un JSON.

No decide nada: sólo mide. Quién aprueba o no es `hitl.evaluate()` (Python
puro, con pruebas). Así el criterio se prueba sin ROS y este nodo queda corto.

Qué mide:
  - posición de PX4: cuántos mensajes por segundo y si es válida
  - estado de PX4, sincronía de reloj (timesync), radio (RC) y batería
  - fuente de posición del EKF (visión / flujo / GPS / ninguna)
  - la nube del sensor: cuántas por segundo y con cuánto retraso llegan
  - el telémetro frontal (TF-Luna), si hay: cuántas lecturas por segundo
  - la Jetson: temperatura y disco libre

    ros2 run uav_mission hitl_check_node --ros-args \\
        -p duration:=5.0 -p cloud_topic:=/stereo/points2 -p output:=/tmp/chequeo.json

No publica nada (en particular nada en /fmu/in/*).
"""
import glob
import json
import shutil
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, Range

from px4_msgs.msg import (BatteryStatus, EstimatorStatusFlags, ManualControlSetpoint,
                          TimesyncStatus, VehicleLocalPosition, VehicleStatus)
from uav_wall_mapping.guard import GuardedNodeMixin

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=10)

# Las banderas del EKF que dicen de dónde sale la posición (como el panel).
POSITION_FLAGS = ('cs_ev_pos', 'cs_ev_vel', 'cs_opt_flow', 'cs_gnss_pos', 'cs_gnss_vel',
                  'cs_inertial_dead_reckoning', 'cs_in_air')


def position_source(flags):
    """Misma regla que el panel (uav_dashboard.dashboard_core.position_source).

    Se importa del panel si está; si no (paquete no instalado), se responde
    "desconocida" y el chequeo lo marca.
    """
    try:
        from uav_dashboard.dashboard_core import position_source as rule
    except ImportError:
        return 'posición: desconocida (falta uav_dashboard)', 'bad'
    return rule(flags)


def cpu_temperature():
    """La zona térmica más caliente de la Jetson en °C, o None (en una PC puede no haber)."""
    temps = []
    for path in glob.glob('/sys/class/thermal/thermal_zone*/temp'):
        try:
            with open(path) as f:
                temps.append(int(f.read().strip()) / 1000.0)
        except (OSError, ValueError):
            pass
    return max(temps) if temps else None


def free_disk_gb(path):
    try:
        return shutil.disk_usage(path).free / 1e9
    except OSError:
        return None


class HitlCheckNode(GuardedNodeMixin, Node):

    def __init__(self):
        super().__init__('hitl_check_node')
        d = self.declare_parameter
        # dynamic_typing: `duration:=5` (entero) también vale, no sólo 5.0.
        d('duration', 5.0, ParameterDescriptor(dynamic_typing=True))
        d('output', '/tmp/hitl_chequeo.json')
        d('cloud_topic', '/stereo/points2')
        d('range_topic', '')            # telémetro frontal (sensor_msgs/Range); '' = no hay
        d('disk_path', '/tmp')
        d('px4.local_position_topic', '/fmu/out/vehicle_local_position_v1')
        d('px4.status_topic', '/fmu/out/vehicle_status_v1')
        d('px4.flags_topic', '/fmu/out/estimator_status_flags')
        d('px4.battery_topic', '/fmu/out/battery_status_v1')
        d('px4.rc_topic', '/fmu/out/manual_control_setpoint')
        d('px4.timesync_topic', '/fmu/out/timesync_status')
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.p = p

        # Contadores y últimos valores; los llenan las suscripciones.
        self.count = {'position': 0, 'position_valid': 0, 'status': 0, 'cloud': 0, 'range': 0}
        self.cloud_ages = []
        self.cloud_points = []
        self.flags = None
        self.battery = None
        self.rc_valid = None
        self.rtt_us = None
        self.failsafe = None

        sub = self.create_subscription
        sub(VehicleLocalPosition, p('px4.local_position_topic'), self._on_position, PX4_QOS)
        sub(VehicleStatus, p('px4.status_topic'), self._on_status, PX4_QOS)
        sub(EstimatorStatusFlags, p('px4.flags_topic'), self._on_flags, PX4_QOS)
        sub(BatteryStatus, p('px4.battery_topic'), self._on_battery, PX4_QOS)
        sub(ManualControlSetpoint, p('px4.rc_topic'), self._on_rc, PX4_QOS)
        sub(TimesyncStatus, p('px4.timesync_topic'), self._on_timesync, PX4_QOS)
        sub(PointCloud2, p('cloud_topic'), self._on_cloud, PX4_QOS)
        if p('range_topic'):
            sub(Range, p('range_topic'), self._on_range, PX4_QOS)
        self.started = time.monotonic()

    # ---------------- suscripciones: sólo guardan ----------------
    def _on_position(self, msg):
        self.count['position'] += 1
        if msg.xy_valid and msg.z_valid:
            self.count['position_valid'] += 1

    def _on_status(self, msg):
        self.count['status'] += 1
        self.failsafe = bool(msg.failsafe)

    def _on_flags(self, msg):
        self.flags = {name: bool(getattr(msg, name)) for name in POSITION_FLAGS}

    def _on_battery(self, msg):
        self.battery = msg

    def _on_rc(self, msg):
        self.rc_valid = bool(msg.valid)

    def _on_timesync(self, msg):
        self.rtt_us = int(msg.round_trip_time)

    def _on_range(self, msg):
        self.count['range'] += 1

    def _on_cloud(self, msg):
        self.count['cloud'] += 1
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if stamp > 0:
            self.cloud_ages.append(now - stamp)
        self.cloud_points.append(int(msg.width) * int(msg.height))

    # ---------------- resultado ----------------
    def finished(self):
        return time.monotonic() - self.started >= float(self.p('duration'))

    def report(self):
        """Diccionario con las claves que espera hitl.evaluate (None = no llegó)."""
        seconds = max(time.monotonic() - self.started, 1e-3)
        rate = lambda key: round(self.count[key] / seconds, 1)  # noqa: E731
        median = lambda xs: sorted(xs)[len(xs) // 2] if xs else None  # noqa: E731

        out = {
            'duracion_s': round(seconds, 1),
            'position_hz': rate('position'),
            'position_valid_hz': rate('position_valid'),
            'status_hz': rate('status'),
            'failsafe': self.failsafe,
            'rc_ok': self.rc_valid,
            'timesync_rtt_ms': None if self.rtt_us is None else round(self.rtt_us / 1000.0, 1),
            'cloud_topic': self.p('cloud_topic'),
            'cloud_hz': rate('cloud'),
            'cloud_age': None if not self.cloud_ages else round(median(self.cloud_ages), 3),
            'cloud_points': median(self.cloud_points),
            'range_topic': self.p('range_topic'),
            'range_hz': rate('range') if self.p('range_topic') else None,
            'cpu_temp_c': cpu_temperature(),
            'free_disk_gb': free_disk_gb(self.p('disk_path')),
            'position_source': None, 'position_level': None, 'in_air': None,
            'battery_remaining': None, 'battery_voltage': None,
        }
        if self.flags is not None:
            out['position_source'], out['position_level'] = position_source(self.flags)
            out['in_air'] = self.flags['cs_in_air']
        if self.battery is not None and self.battery.connected:
            remaining = float(self.battery.remaining)
            out['battery_remaining'] = remaining if 0.0 <= remaining <= 1.0 else None  # -1 = no sabe
            out['battery_voltage'] = round(float(self.battery.voltage_v), 2)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = HitlCheckNode()
    try:
        while rclpy.ok() and not node.finished():
            rclpy.spin_once(node, timeout_sec=0.1)
        report = node.report()
        path = node.p('output')
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(report, f, indent=2, ensure_ascii=False)
        node.get_logger().info(f'chequeo escrito en {path}')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
