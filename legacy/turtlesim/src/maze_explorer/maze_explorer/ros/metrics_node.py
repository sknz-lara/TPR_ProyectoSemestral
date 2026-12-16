"""Registra métricas básicas del mundo temporal en CSV.

TODO: en el robot físico sustituir distancia discreta por /odom y
conectar eventos de contacto/colisión reales; cercanía no es colisión.
"""
from __future__ import annotations

import json

import rclpy
from geometry_msgs.msg import Point, Pose2D
from rclpy.node import Node
from std_msgs.msg import String

from maze_explorer.core.metrics import Metrics, DistanceTracker, save_csv

TERMINAL = {'success', 'stopped', 'no_route', 'blocked', 'timeout', 'step_limit'}


class MetricsNode(Node):
    def __init__(self) -> None:
        super().__init__('maze_metrics')
        self.declare_parameter('csv_file', '~/maze_results/demo.csv')
        self.declare_parameter('resolution_m', 0.20)
        self.metrics: Metrics | None = None
        self.last_cell: tuple[int, int] | None = None
        self.distance_tracker = DistanceTracker(max_step_m=0.4)
        self.continuous_pose_seen = False
        self.create_subscription(Point, '/maze/robot_cell', self.on_pose, 10)
        self.create_subscription(Pose2D, '/maze/robot_pose', self.on_continuous_pose, 10)
        self.create_subscription(String, '/maze/mission_status', self.on_status, 10)

    def on_pose(self, msg: Point) -> None:
        cell = (round(msg.x), round(msg.y))
        if self.metrics is not None and self.metrics.status == 'running':
            if self.last_cell is not None:
                steps = abs(cell[0]-self.last_cell[0]) + abs(cell[1]-self.last_cell[1])
                if steps == 1:
                    self.metrics.distance_m += float(self.get_parameter('resolution_m').value)
        self.last_cell = cell

    def on_continuous_pose(self, msg: Pose2D) -> None:
        # TODO: cuando se agregue odometría real, sustituir la fuente.
        if self.metrics is not None and self.metrics.status == 'running':
            self.continuous_pose_seen = True
            self.metrics.distance_m = self.distance_tracker.update(msg.x, msg.y)
        else:
            self.distance_tracker.last = (msg.x, msg.y)

    def on_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        state = data.get('state')
        if state == 'running' and self.metrics is None:
            self.metrics = Metrics(mode=data['mode'], strategy=data['strategy'])
        if self.metrics is None or self.metrics.status != 'running':
            return
        self.metrics.elapsed_s = float(data.get('elapsed_s', 0))
        # En el entorno temporal cada paso aceptado mide exactamente una celda;
        # esto evita perder el último paso si los tópicos llegan desordenados.
        if not self.continuous_pose_seen:
            self.metrics.distance_m = int(data.get('moves', 0)) * float(
                self.get_parameter('resolution_m').value)
        self.metrics.expanded_nodes = int(data.get('expanded_nodes', 0))
        self.metrics.replans = int(data.get('replans', 0))
        self.metrics.blocked_goals = int(data.get('blocked_goals', 0))
        self.metrics.known_cells = int(data.get('known_cells', 0))
        self.metrics.visited_cells = int(data.get('visited_cells', 0))
        self.metrics.coverage_pct = data.get('coverage_pct')
        if state in TERMINAL:
            # TODO: hacer un detector real que publique un evento de contacto.
            self.metrics.status = state
            filename = str(self.get_parameter('csv_file').value)
            save_csv(self.metrics, filename)
            self.get_logger().info(f'Guardado CSV: {filename}, estado={state}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MetricsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
