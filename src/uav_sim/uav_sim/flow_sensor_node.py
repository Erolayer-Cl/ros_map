#!/usr/bin/env python3
"""Sensor de flujo óptico emulado para el dron ideal en Gazebo (`x500_ideal`).

Entra: la pose exacta de Gazebo (`odom_topic`, nav_msgs/Odometry, ENU/FLU,
puenteado desde el OdometryPublisher del modelo) y el telémetro de abajo
(`range_topic`, sensor_msgs/LaserScan de 1 rayo, el mismo que PX4 usa como
distance_sensor). Sale: `/fmu/in/sensor_optical_flow`, lo que mandaría un ARK
Flow. La cuenta está en `flow_sensor.py`.

Tiempos: con `use_sim_time` y `UXRCE_DDS_SYNCT=0` el reloj de PX4 SITL es el
tiempo simulado, así que el stamp de la odometría sirve tal cual como
`timestamp_sample` de PX4 (µs).

    ros2 run uav_sim flow_sensor_sim --ros-args -p use_sim_time:=true \
        -p odom_topic:=/gz/ideal/odometry -p range_topic:=/gz/ideal/range_down
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from px4_msgs.msg import SensorOpticalFlow
from uav_sim.flow_sensor import FlowEmulator, enu_flu_to_ned_frd
from uav_wall_mapping.guard import GuardedNodeMixin

DEVICE_ID = 0x00EE0001     # cualquier valor fijo: PX4 lo usa para distinguir sensores


class FlowSensorSim(GuardedNodeMixin, Node):

    def __init__(self):
        super().__init__('flow_sensor_sim')
        self.declare_parameter('odom_topic', '/gz/ideal/odometry')
        self.declare_parameter('range_topic', '/gz/ideal/range_down')
        self.declare_parameter('noise_std', 0.03)
        self.declare_parameter('range_timeout', 0.3)
        p = self.get_parameter
        self.emulator = FlowEmulator(noise_std=float(p('noise_std').value))
        self.range_timeout = float(p('range_timeout').value)
        self._range = None
        self._range_t = -math.inf
        self._sent = 0
        self.pub = self.create_publisher(SensorOpticalFlow, '/fmu/in/sensor_optical_flow', 10)
        self.create_subscription(Odometry, p('odom_topic').value, self._on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, p('range_topic').value, self._on_range, qos_profile_sensor_data)
        self.create_timer(10.0, self._report)
        self.get_logger().info(
            f"flujo óptico emulado: {p('odom_topic').value} + {p('range_topic').value} "
            '-> /fmu/in/sensor_optical_flow')

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_range(self, msg):
        value = msg.ranges[0] if len(msg.ranges) else math.nan
        # NaN = "no sé" (no hay eco válido); el emulador da calidad 0 igual.
        self._range = float(value)
        self._range_t = self._stamp(msg)

    def _on_odom(self, msg):
        t = self._stamp(msg)
        pose = msg.pose.pose
        q = pose.orientation
        position, rot = enu_flu_to_ned_frd(
            [pose.position.x, pose.position.y, pose.position.z], (q.w, q.x, q.y, q.z))
        fresh = self._range is not None and abs(t - self._range_t) <= self.range_timeout
        sample = self.emulator.update(t, position, rot, self._range if fresh else None)
        if sample is None:
            return
        out = SensorOpticalFlow()
        out.timestamp = sample.timestamp_us
        out.timestamp_sample = sample.timestamp_us
        out.device_id = DEVICE_ID
        out.pixel_flow = [sample.pixel_flow[0], sample.pixel_flow[1]]
        out.delta_angle = [math.nan, math.nan, math.nan]
        out.delta_angle_available = False
        out.distance_m = math.nan
        out.distance_available = False        # PX4 usa su distance_sensor de abajo
        out.integration_timespan_us = sample.integration_us
        out.quality = sample.quality
        out.max_flow_rate = self.emulator.max_flow_rate
        out.min_ground_distance = self.emulator.min_range
        out.max_ground_distance = self.emulator.max_range
        out.mode = SensorOpticalFlow.MODE_BRIGHT
        self.pub.publish(out)
        self._sent += 1

    def _report(self):
        state = 'sin telémetro de abajo' if self._range is None else f'piso a {self._range:.2f} m'
        self.get_logger().info(f'flujo óptico: {self._sent} muestras en 10 s, {state}')
        self._sent = 0


def main(args=None):
    rclpy.init(args=args)
    node = FlowSensorSim()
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
