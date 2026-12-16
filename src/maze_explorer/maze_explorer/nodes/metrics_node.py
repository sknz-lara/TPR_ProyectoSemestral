"""Registra sesiones manuales de mapeo con /odom y /map; nunca mueve el robot."""
from math import hypot, isfinite

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_srvs.srv import Trigger

from maze_explorer.metrics import Metrics, save_csv


class MetricsNode(Node):
    def __init__(self):
        super().__init__('maze_metrics')
        self.declare_parameter('csv_file', 'results/mapping.csv')
        self.metrics = None
        self.last_odom = None
        self.grid = None
        self.started_at = None
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_service(Trigger, '/maze/metrics/start', self.start)
        self.create_service(Trigger, '/maze/metrics/stop', self.stop)

    def on_odom(self, msg):
        position = msg.pose.pose.position
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint'
                or not all(isfinite(v) for v in (position.x, position.y))):
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        current = (position.x, position.y, stamp)
        if self.metrics is not None and self.last_odom is not None:
            x, y, previous_stamp = self.last_odom
            if stamp > previous_stamp:
                self.metrics.distance_m = (self.metrics.distance_m or 0.0) + hypot(
                    position.x - x, position.y - y)
            elif stamp < previous_stamp:
                self.metrics.status = 'odom_time_reset'
        self.last_odom = current

    def on_map(self, msg):
        info = msg.info
        if (msg.header.frame_id == 'map' and info.width > 0 and info.height > 0
                and isfinite(info.resolution) and info.resolution > 0
                and len(msg.data) == info.width * info.height):
            self.grid = msg

    def start(self, _request, response):
        if self.metrics is not None:
            response.message = 'Ya hay una sesión activa'
        elif self.last_odom is None or self.grid is None:
            response.message = 'Esperando /odom y /map válidos'
        elif self.get_clock().now().nanoseconds == 0:
            response.message = 'Esperando reloj ROS'
        else:
            environment = 'gazebo' if self.get_parameter('use_sim_time').value else 'robot_real'
            self.metrics = Metrics(environment=environment)
            self.started_at = self.get_clock().now().nanoseconds
            # First sample after start is the baseline; no distance from before the session.
            self.last_odom = None
            response.success = True
            response.message = 'Registro iniciado (no inicia el movimiento)'
        return response

    def stop(self, _request, response):
        if self.metrics is None:
            response.message = 'No hay una sesión activa'
            return response
        metrics = self.metrics
        elapsed = (self.get_clock().now().nanoseconds - self.started_at) / 1e9
        if elapsed < 0:
            metrics.status = 'clock_reset'
        elif metrics.distance_m is None and metrics.status == 'stopped':
            metrics.status = 'insufficient_odom'
        metrics.elapsed_s = max(0.0, elapsed)
        metrics.update_map(self.grid.data, self.grid.info.resolution)
        filename = self.get_parameter('csv_file').value
        self.metrics = None
        try:
            save_csv(metrics, filename)
        except (OSError, ValueError) as exc:
            response.message = f'Registro detenido, no se pudo guardar: {exc}'
            self.get_logger().error(response.message)
            return response
        response.success = True
        response.message = f'Registro guardado: {filename}; estado: {metrics.status}'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MetricsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
