#!/usr/bin/env python3
"""Nodo del panel de control HTTP: adaptador ROS de `dashboard_core`.

Escucha lo que publican mapper_node y mission_node y lo sirve como página web
(`https://<ip-de-la-jetson-o-PC>:8443/`): el plano 2D con las paredes
clasificadas, el recorrido, el camino A*, los sectores de obstáculos, el
estado de la misión, y botones que llaman a los servicios de siempre
(`/mission/map`, `/mission/pause`, `/map/save`...). No publica nada en
`/fmu/in/*`: mission_node sigue siendo el único dueño del OFFBOARD.

Entradas: `/map` (OccupancyGrid ENU), `/walls` (WallArray NED),
`/mission/status`, `/mission/path` (Path ENU), `/obstacles/sectors`,
`/fmu/out/vehicle_local_position_v1` y `/fmu/out/vehicle_attitude` (pose).

Parámetros: `host` (0.0.0.0), `port` (8443), `https` (true: certificado
autofirmado que se crea solo, ver `certs.py`), `cert_dir`, `token` ('' = se
inventa uno y se muestra en el log si se escucha desde la red con órdenes),
`allow_commands` (true), `service_timeout` (s), `info.*` (texto del encabezado).

    ros2 run uav_dashboard dashboard_node --ros-args -p port:=8443
"""

import math
import threading

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from px4_msgs.msg import EstimatorStatusFlags, VehicleAttitude, VehicleLocalPosition
from uav_map_msgs.msg import MissionStatus, ObstacleSectors, WallArray

from uav_dashboard.certs import DEFAULT_DIR as DEFAULT_CERT_DIR, ensure_certificate
from uav_dashboard.dashboard_core import COMMANDS, DashboardServer, DashboardState
from uav_wall_mapping.guard import GuardedNodeMixin

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=5)
MAP_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
SECTORS_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

STATUS_FIELDS = ('state', 'state_name', 'mission_type', 'message', 'waypoint_index', 'waypoint_count',
                 'goal_kind', 'distance_to_goal', 'distance_to_home', 'distance_traveled',
                 'tracking_error', 'altitude', 'ground_speed', 'path_points', 'plan_status',
                 'avoiding', 'obstacle_distance', 'obstacle_bearing', 'avoid_reason', 'coverage',
                 'frontiers', 'goals_reached', 'walls_flat', 'walls_irregular', 'obstacles')


def yaw_from_px4_q(q):
    """Rumbo NED (rad, 0 = norte, + hacia el este) del cuaternión de PX4 (w, x, y, z)."""
    w, x, y, z = (float(v) for v in q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class DashboardNode(GuardedNodeMixin, Node):

    def __init__(self):
        super().__init__('dashboard_node')
        d = self.declare_parameter
        d('host', '0.0.0.0')
        d('port', 8443)
        d('https', True)
        d('cert_dir', '')            # '' = ~/.ros_map/panel_cert
        d('token', '')
        d('allow_commands', True)
        d('service_timeout', 5.0)
        d('px4.local_position_topic', '/fmu/out/vehicle_local_position_v1')
        d('px4.attitude_topic', '/fmu/out/vehicle_attitude')
        d('info.source', 'ROS 2')
        d('info.scenario', '')
        d('info.sensor', '')
        d('info.stage', '')          # etapa de `./sala.sh hitl` ('' = uso normal)
        d('info.position', '')       # fuente de posición prevista (se ve hasta que lleguen las banderas de PX4)
        d('px4.estimator_flags_topic', '/fmu/out/estimator_status_flags')
        d('info.area', [0.0])        # [n0, e0, n1, e1] relativos al despegue ([0.0] = no dibujar)
        p = lambda name: self.get_parameter(name).value  # noqa: E731

        self.state = DashboardState()
        area = [float(v) for v in p('info.area')]
        self.state.set_info(source=p('info.source'), scenario=p('info.scenario') or None,
                            sensor=p('info.sensor') or None, position=p('info.position') or None,
                            stage=p('info.stage') or None,
                            area=area if len(area) == 4 else None)
        self._yaw = None
        self._armed = None
        self._home_d = None

        inputs = MutuallyExclusiveCallbackGroup()
        self.create_subscription(OccupancyGrid, '/map', self._on_map, MAP_QOS, callback_group=inputs)
        self.create_subscription(WallArray, '/walls', self._on_walls, MAP_QOS, callback_group=inputs)
        self.create_subscription(MissionStatus, '/mission/status', self._on_status, 10,
                                 callback_group=inputs)
        self.create_subscription(Path, '/mission/path', self._on_path, 2, callback_group=inputs)
        self.create_subscription(ObstacleSectors, '/obstacles/sectors', self._on_sectors, SECTORS_QOS,
                                 callback_group=inputs)
        self.create_subscription(VehicleLocalPosition, p('px4.local_position_topic'), self._on_position,
                                 PX4_QOS, callback_group=inputs)
        self.create_subscription(EstimatorStatusFlags, p('px4.estimator_flags_topic'), self._on_flags,
                                 PX4_QOS, callback_group=inputs)
        self.create_subscription(VehicleAttitude, p('px4.attitude_topic'), self._on_attitude, PX4_QOS,
                                 callback_group=inputs)

        # Los clientes se llaman desde el hilo HTTP; el ejecutor (otro hilo) completa el future.
        clients = ReentrantCallbackGroup()
        self._cmd_clients = {name: self.create_client(Trigger, service, callback_group=clients)
                         for name, (_, service) in COMMANDS.items()}

        cert = None
        if p('https'):
            cert = ensure_certificate(p('cert_dir') or DEFAULT_CERT_DIR,
                                      log=lambda m: self.get_logger().info(m))
            if cert is None:
                self.get_logger().warn('sin certificado: el panel queda en HTTP (sin cifrar)')
        self.server = DashboardServer(self.state, self._command, host=p('host'), port=int(p('port')),
                                      token=p('token'), allow_commands=p('allow_commands'),
                                      certfile=cert[0] if cert else None,
                                      keyfile=cert[1] if cert else None).start()
        self.get_logger().info(
            f'panel en {self.server.url} (escuchando en {p("host")}:{p("port")}; '
            f'órdenes {"habilitadas" if self.server.allow_commands else "deshabilitadas"})')
        if self.server.token_generated:
            self.get_logger().warn(f'TOKEN DEL PANEL: {self.server.token}  (la página lo pide '
                                   'la primera vez; fijarlo con el parámetro token)')
        if cert:
            self.get_logger().info('certificado autofirmado: el navegador avisa la primera vez; '
                                   '"Avanzado" -> "Continuar" (el cifrado es real)')

    # ---------------- suscripciones ----------------
    def _on_map(self, msg):
        w, h = int(msg.info.width), int(msg.info.height)
        if w <= 0 or h <= 0 or len(msg.data) != w * h:
            self.get_logger().warn(f'/map ignorado: {len(msg.data)} celdas para {w}x{h}',
                                   throttle_duration_sec=10.0)
            return
        values = np.asarray(msg.data, dtype=np.int8)
        # ENU: origin.x = este, origin.y = norte; filas = norte, columnas = este.
        self.state.update_map(values.reshape(h, w), float(msg.info.resolution),
                              origin_n=float(msg.info.origin.position.y),
                              origin_e=float(msg.info.origin.position.x))

    def _on_walls(self, msg):
        self.state.update_walls([
            {'id': w.id, 'kind': int(w.type), 'points': [(p.x, p.y) for p in w.points],
             'length': w.length, 'rms': w.rms_error, 'height_min': w.height_min,
             'height_max': w.height_max} for w in msg.walls])

    def _on_status(self, msg):
        self.state.update_status({k: getattr(msg, k) for k in STATUS_FIELDS})

    def _on_path(self, msg):
        # ENU -> (norte, este)
        self.state.update_path([(p.pose.position.y, p.pose.position.x) for p in msg.poses])

    def _on_sectors(self, msg):
        self.state.update_sectors(list(msg.ranges), msg.angle_offset, msg.increment, msg.range_max)

    def _on_position(self, msg):
        if not (msg.xy_valid and msg.z_valid):
            return
        yaw = self._yaw if self._yaw is not None else (
            float(msg.heading) if math.isfinite(float(msg.heading)) else None)
        self.state.update_pose(float(msg.x), float(msg.y), float(msg.z), yaw)

    def _on_flags(self, msg):
        self.state.update_position_source(
            {name: bool(getattr(msg, name)) for name in
             ('cs_ev_pos', 'cs_ev_vel', 'cs_opt_flow', 'cs_gnss_pos', 'cs_gnss_vel',
              'cs_inertial_dead_reckoning', 'cs_in_air')})

    def _on_attitude(self, msg):
        yaw = yaw_from_px4_q(msg.q)
        if math.isfinite(yaw):
            self._yaw = yaw

    # ---------------- órdenes (desde el hilo HTTP) ----------------
    def _command(self, name):
        client = self._cmd_clients.get(name)
        if client is None:
            return False, f'orden desconocida {name!r}'
        service = COMMANDS[name][1]
        if not client.service_is_ready():
            return False, f'{service} no está disponible (¿corre el nodo que lo ofrece?)'
        done = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(float(self.get_parameter('service_timeout').value)):
            future.cancel()
            return False, f'{service} no respondió a tiempo'
        response = future.result()
        if response is None:
            return False, f'{service}: sin respuesta ({future.exception()!r})'
        self.get_logger().info(f'panel: {service} -> {response.success} {response.message}')
        return response.success, response.message

    def destroy_node(self):
        try:
            self.server.stop()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
