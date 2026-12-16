"""Comprobación puntual de sensores y TF, sin publicar velocidades."""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener, TransformException


class SlamCheck(Node):
    def __init__(self):
        super().__init__('maze_slam_check')
        self.scan = self.odom = self.map = self.clock = None
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), qos_profile_sensor_data)
        if self.get_parameter('use_sim_time').value:
            self.create_subscription(Clock, '/clock', lambda m: setattr(self, 'clock', m),
                                     qos_profile_sensor_data)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), qos)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def checks(self):
        scan, odom, grid = self.scan, self.odom, self.map
        result = {
            '/scan': scan is not None and bool(scan.header.frame_id) and any(
                math.isfinite(r) and scan.range_min <= r <= scan.range_max for r in scan.ranges),
            '/odom': odom is not None and odom.header.frame_id == 'odom' and odom.child_frame_id == 'base_footprint',
            '/map': grid is not None and grid.header.frame_id == 'map' and grid.info.resolution > 0
            and grid.info.width > 0 and grid.info.height > 0
            and len(grid.data) == grid.info.width * grid.info.height
            and any(v != -1 for v in grid.data),
        }
        if self.get_parameter('use_sim_time').value:
            result['/clock'] = self.clock is not None and (
                self.clock.clock.sec > 0 or self.clock.clock.nanosec > 0)
        scan_frame = scan.header.frame_id if scan is not None else ''
        frames = [('map', 'odom'), ('odom', 'base_footprint')]
        if scan_frame:
            frames.append(('base_footprint', scan_frame))
        for target, source in frames:
            try:
                self.buffer.lookup_transform(target, source, Time())
                result[f'TF {target} <- {source}'] = True
            except TransformException:
                result[f'TF {target} <- {source}'] = False
        return result


def main():
    parser = argparse.ArgumentParser(description='Verificar sensores, mapa SLAM y TF; no mueve el robot')
    parser.add_argument('--timeout', type=float, default=45.0)
    args, ros_args = parser.parse_known_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout debe ser positivo y finito')
    rclpy.init(args=ros_args)
    node = SlamCheck()
    try:
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(node.checks().values()):
                break
        checks = node.checks()
        for name, ok in checks.items():
            print(f'{"OK" if ok else "FALTA"}: {name}')
        if node.map is not None:
            m = node.map.info
            print(f'Mapa: {m.width} x {m.height}, resolución {m.resolution:.3f} m')
        return 0 if all(checks.values()) else 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
