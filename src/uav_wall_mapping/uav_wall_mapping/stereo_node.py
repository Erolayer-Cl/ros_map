#!/usr/bin/env python3
"""Nube de puntos de una cámara estéreo pasiva (Waveshare IMX219-83).

Entra: las dos imágenes rectificadas (`left_topic`, `right_topic`,
sensor_msgs/Image) y la calibración de la izquierda (`left_info_topic`). Sale:
`/stereo/points2` en el marco óptico de la cámara izquierda, como
`stereo_image_proc`, así `config/mapper_imx219_stereo.yaml` sirve igual en
Gazebo (SENSOR=actual) y en la Jetson.

Disparidad: OpenCV StereoSGBM (CPU). La cuenta de la nube está en `stereo.py`
(Python puro, con pruebas). En la Jetson también se puede usar
`stereo_image_proc` o Isaac ROS ESS: publican lo mismo.

    ros2 run uav_wall_mapping stereo_node --ros-args \
        -p left_topic:=/stereo/left/image_rect -p right_topic:=/stereo/right/image_rect \
        -p left_info_topic:=/stereo/left/camera_info -p baseline:=0.06
"""
import array
import collections
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from uav_wall_mapping.cloud import xyz_to_pointcloud2_data
from uav_wall_mapping.guard import GuardedNodeMixin
from uav_wall_mapping.stereo import (disparity_to_points, image_to_gray, low_texture,
                                     sgbm_settings)

try:
    import cv2
except ImportError:      # pragma: no cover - en la Jetson: sudo apt install python3-opencv
    cv2 = None


class StereoNode(GuardedNodeMixin, Node):

    def __init__(self):
        super().__init__('stereo_node')
        d = self.declare_parameter
        d('left_topic', '/stereo/left/image_raw')
        d('right_topic', '/stereo/right/image_raw')
        d('left_info_topic', '/stereo/left/camera_info')
        d('points_topic', '/stereo/points2')
        d('baseline', 0.06)            # m entre centros ópticos (IMX219-83: 60 mm)
        d('min_depth', 0.3)
        d('max_depth', 4.0)
        d('step', 3)                   # submuestreo de píxeles de la nube
        d('max_rate', 5.0)             # Hz; SGBM en CPU no da para más con 640 px
        d('stamp_tolerance', 0.005)    # s entre izquierda y derecha
        d('texture_threshold', 4.0)    # |gradiente| medio mínimo (niveles de gris); 0 = no filtrar
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        if cv2 is None:
            self.get_logger().error('falta OpenCV (python3-opencv): no hay nube estéreo')
        self._info = None
        self._lefts = collections.deque(maxlen=8)   # las dos cámaras no llegan juntas
        self._matcher = None
        self._last = 0.0
        self._count = 0
        self._points = 0
        self._report_wall = None
        self.pub = self.create_publisher(PointCloud2, p('points_topic'), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, p('left_info_topic'), self._on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, p('left_topic'), self._on_left, qos_profile_sensor_data)
        self.create_subscription(Image, p('right_topic'), self._on_right, qos_profile_sensor_data)
        self.create_timer(10.0, self._report)
        self.get_logger().info(f"estéreo: {p('left_topic')} + {p('right_topic')} -> "
                               f"{p('points_topic')} (base {p('baseline')} m)")

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_info(self, msg):
        k = list(msg.k)
        if len(k) == 9 and k[0] > 0.0:
            self._info = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    def _on_left(self, msg):
        self._lefts.append(msg)

    def _pair(self, right):
        """La izquierda con el mismo instante de captura que `right` (o None)."""
        t = self._stamp(right)
        tol = float(self.get_parameter('stamp_tolerance').value)
        for left in reversed(self._lefts):
            if abs(self._stamp(left) - t) <= tol:
                return left
        return None

    def _on_right(self, right):
        if self._info is None or cv2 is None:
            return
        left = self._pair(right)
        if left is None:
            return
        now = time.monotonic()
        if now - self._last < 1.0 / max(0.1, float(self.get_parameter('max_rate').value)):
            return
        self._last = now
        gl = image_to_gray(left.data, left.width, left.height, left.encoding, left.step)
        gr = image_to_gray(right.data, right.width, right.height, right.encoding, right.step)
        if gl is None or gr is None or gl.shape != gr.shape:
            self.get_logger().warn('imágenes estéreo ilegibles o de distinto tamaño',
                                   throttle_duration_sec=5.0)
            return
        fx, fy, cx, cy = self._info
        baseline = float(self.get_parameter('baseline').value)
        if self._matcher is None:
            num, block = sgbm_settings(gl.shape[1], fx, baseline,
                                       self.get_parameter('min_depth').value)
            self._matcher = cv2.StereoSGBM_create(
                minDisparity=0, numDisparities=num, blockSize=block,
                P1=8 * block * block, P2=32 * block * block, uniquenessRatio=10,
                speckleWindowSize=100, speckleRange=2, disp12MaxDiff=1,
                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        disparity = self._matcher.compute(gl, gr).astype(np.float32) / 16.0
        threshold = float(self.get_parameter('texture_threshold').value)
        if threshold > 0.0:
            disparity[low_texture(gl, 7, threshold)] = np.nan
        pts = disparity_to_points(disparity, fx, cx, cy, baseline,
                                  min_depth=self.get_parameter('min_depth').value,
                                  max_depth=self.get_parameter('max_depth').value,
                                  step=self.get_parameter('step').value, fy=fy)
        fields, data, step = xyz_to_pointcloud2_data(pts)
        msg = PointCloud2()
        msg.header = left.header          # instante de captura y marco de la izquierda
        msg.height = 1
        msg.width = len(pts)
        msg.fields = [PointField(name=n, offset=o, datatype=t, count=c) for n, o, t, c in fields]
        msg.is_bigendian = False
        msg.point_step = step
        msg.row_step = step * len(pts)
        msg.is_dense = True
        msg.data = array.array('B', data)
        self.pub.publish(msg)
        self._count += 1
        self._points += len(pts)

    def _report(self):
        # El timer va en el reloj del nodo (simulado con use_sim_time): 10 s de
        # él contra el reloj de pared da cuánto más lenta va la simulación.
        wall = time.monotonic()
        rtf = ''
        if self._report_wall is not None and wall > self._report_wall:
            rtf = f' (simulación a {10.0 / (wall - self._report_wall):.2f}x del tiempo real)'
        self._report_wall = wall
        if self._count:
            self.get_logger().info(f'estéreo: {self._count} nubes en 10 s, '
                                   f'{self._points // self._count} puntos por nube{rtf}')
        elif self._info is None:
            self.get_logger().warn('estéreo: no llega camera_info', throttle_duration_sec=30.0)
        self._count = self._points = 0


def main(args=None):
    rclpy.init(args=args)
    node = StereoNode()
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
