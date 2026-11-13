"""Publica un mapa parcial, posición discreta y salida oculta para el ejemplo ROS.

IMPORTANTE: NO habla con /cmd_vel, Nav2, motores ni sensores físicos.
"""
from __future__ import annotations

import json
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from maze_explorer.core.maze_sim import MazeSim


class MazeSimNode(Node):
    def __init__(self) -> None:
        super().__init__('maze_maze_sim')
        root = Path(get_package_share_directory('maze_explorer'))
        default_file = str(next((path for path in (root / 'levels' / 'maze_easy.txt',
                                                  root / 'examples' / 'maze_easy.txt')
                                 if path.exists()), root / 'examples' / 'maze_easy.txt'))
        self.declare_parameter('maze_file', default_file)
        self.declare_parameter('sensor_range_cells', 4)
        self.declare_parameter('resolution_m', 0.20)
        self.world = MazeSim(
            self.get_parameter('maze_file').value,
            int(self.get_parameter('sensor_range_cells').value),
            float(self.get_parameter('resolution_m').value),
        )
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/maze/observed_map', latched)
        self.pose_pub = self.create_publisher(Point, '/maze/robot_cell', 10)
        self.exit_pub = self.create_publisher(Bool, '/maze/exit_detected', 10)
        self.move_pub = self.create_publisher(String, '/maze/move_result', 10)
        self.create_subscription(Point, '/maze/move_request', self.on_move, 10)
        self.create_timer(0.3, self.publish_state)
        self.publish_state()
        self.get_logger().info('Mundo temporal listo. No controla hardware.')

    def publish_state(self) -> None:
        data = self.world.observed
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'maze_sim'  # NO es el frame físico map
        msg.info.resolution = data.resolution
        msg.info.width = data.width
        msg.info.height = data.height
        msg.info.origin.position.x = data.origin_x
        msg.info.origin.position.y = data.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = list(data.cells)
        self.map_pub.publish(msg)

        x, y = self.world.robot_cell
        self.pose_pub.publish(Point(x=float(x), y=float(y), z=0.0))
        self.exit_pub.publish(Bool(data=self.world.exit_detected))

    def on_move(self, msg: Point) -> None:
        requested = (round(msg.x), round(msg.y))
        # Solo aceptamos índices enteros de celda, no posiciones en metros.
        valid_request = abs(msg.x-requested[0]) < 1e-6 and abs(msg.y-requested[1]) < 1e-6
        ok = valid_request and self.world.move_one_cell(requested)
        if not valid_request:
            self.world.blocked += 1
        result = {'ok': ok, 'target': list(requested),
                  'position': list(self.world.robot_cell), 'blocked_total': self.world.blocked}
        # Primero pose/mapa: la misión solo podrá elegir una nueva acción al recibir respuesta.
        self.publish_state()
        self.move_pub.publish(String(data=json.dumps(result)))
        if not ok:
            self.get_logger().warning(f'Movimiento temporal bloqueado: {requested}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MazeSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
