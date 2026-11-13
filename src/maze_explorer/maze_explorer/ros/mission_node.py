"""Coordinador mínimo ROS 2: mapa parcial + celda -> estrategia -> siguiente celda.

Sólo se comunica con `maze_sim_node`. No hay SLAM ni control de motores.
TODO: reemplazar los tópicos mock por un adaptador REAL (posición en metros,
mapa local, navegación con objetivos, cancelaciones y seguridad).
"""
from __future__ import annotations

import json
import time

import rclpy
from geometry_msgs.msg import Point, Pose2D, PoseStamped, Vector3
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from maze_explorer.core.explorer import ExplorationPlanner
from maze_explorer.core.grid import Cell, Grid


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__('maze_mission')
        self.declare_parameter('mode', 'informed')
        self.declare_parameter('strategy', 'astar')
        self.declare_parameter('goal_cell_x', -1)
        self.declare_parameter('goal_cell_y', -1)
        self.declare_parameter('random_seed', 42)
        self.declare_parameter('max_steps', 2000)
        self.declare_parameter('max_blocked', 8)
        self.declare_parameter('move_timeout_s', 20.0)  # turtlesim gira y avanza realmente

        self.mode = str(self.get_parameter('mode').value)
        self.strategy = str(self.get_parameter('strategy').value)
        self.planner = ExplorationPlanner(
            self.mode, self.strategy, int(self.get_parameter('random_seed').value))

        self.grid: Grid | None = None
        self.pose_m: Pose2D | None = None  # Posición continua temporal de turtlesim.
        self.clearance: Vector3 | None = None # Distancias conocidas: frente/izquierda/derecha.
        self.position: Cell | None = None
        self.last_position: Cell | None = None
        self.heading: Cell = (1, 0)
        self.goal: Cell | None = None
        if self.mode == 'informed':
            self.goal = (int(self.get_parameter('goal_cell_x').value),
                         int(self.get_parameter('goal_cell_y').value))
        self.active = False
        self.state = 'idle'
        self.phase = 'waiting_start'
        self.started_at = 0.0
        self.moves = 0
        self.expanded_nodes = 0
        self.replans = 0
        self.blocked_goals = 0
        self.pending_cell: Cell | None = None
        self.pending_accepted = False
        self.pending_since = 0.0
        self.exit_detected = False

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/maze/observed_map', self.on_map, latched)
        self.create_subscription(Point, '/maze/robot_cell', self.on_position, 10)
        self.create_subscription(Pose2D, '/maze/robot_pose', self.on_continuous_pose, 10)
        self.create_subscription(Vector3, '/maze/clearance', self.on_clearance, 10)
        self.create_subscription(Bool, '/maze/exit_detected', self.on_exit, 10)
        self.create_subscription(String, '/maze/move_result', self.on_move_result, 10)
        self.move_pub = self.create_publisher(Point, '/maze/move_request', 10)
        self.cancel_pub = self.create_publisher(Empty, '/maze/cancel_move', 10)
        self.path_pub = self.create_publisher(Path, '/maze/planned_path', 10)
        self.status_pub = self.create_publisher(String, '/maze/mission_status', latched)
        self.create_service(Trigger, '/maze/start', self.start)
        self.create_service(Trigger, '/maze/stop', self.stop)
        self.create_timer(0.4, self.tick)
        self.publish_status()

    def on_map(self, msg: OccupancyGrid) -> None:
        # TODO: reemplazar por el mapa observado de una fuente real.
        # La cuadrícula conserva -1 como desconocido (nunca es transitable).
        self.grid = Grid(msg.info.width, msg.info.height, list(msg.data),
                         resolution=msg.info.resolution,
                         origin_x=msg.info.origin.position.x,
                         origin_y=msg.info.origin.position.y)

    def on_position(self, msg: Point) -> None:
        # TODO: recibir posición física y convertir metros -> celdas con grid.cell_from_world.
        cell: Cell = (round(msg.x), round(msg.y))
        if self.position != cell:
            if self.position is not None:
                delta = (cell[0] - self.position[0], cell[1] - self.position[1])
                if abs(delta[0]) + abs(delta[1]) == 1:
                    self.heading = delta
            self.last_position = self.position
            self.position = cell
            if self.active:
                self.planner.observe_position(cell)

    def on_continuous_pose(self, msg: Pose2D) -> None:
        # TODO: sustituir estas coordenadas simuladas por la pose de SLAM/TF.
        self.pose_m = msg

    def on_clearance(self, msg: Vector3) -> None:
        # TODO: usar holgura para validar si el robot físico cabe en un pasillo.
        self.clearance = msg

    def on_exit(self, msg: Bool) -> None:
        # TODO: reemplazar por un detector físico de salida.
        self.exit_detected = msg.data

    def on_move_result(self, msg: String) -> None:
        # TODO: sustituir por feedback/resultados de acciones reales de navegación.
        if not self.active or self.pending_cell is None:
            return
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning('Resultado mock inválido')
            return
        target = tuple(data.get('target', []))
        if target != self.pending_cell:
            return
        if data.get('ok'):
            self.pending_accepted = True
            self.moves += 1
            self.phase = 'moving'
        else:
            self.blocked_goals += 1
            self.planner.target_failed(self.pending_cell)
            self.pending_cell = None
            self.pending_accepted = False
            self.phase = 'blocked'
            if self.blocked_goals >= int(self.get_parameter('max_blocked').value):
                self.finish('blocked', 'limite_de_bloqueos')

    def start(self, _request, response):
        if self.active:
            response.success, response.message = False, 'Ya hay una misión activa'
        elif self.state not in ('idle',):
            response.success, response.message = False, 'Reinicia el launch para una nueva prueba'
        elif self.grid is None or self.position is None:
            response.success, response.message = False, 'Esperando mapa/posición temporales'
        elif self.mode == 'informed' and (
                self.goal is None or not self.grid.inside(self.goal)):
            response.success, response.message = False, 'Configura goal_cell_x/y dentro del mapa'
        else:
            self.active = True
            self.state = 'running'
            self.phase = 'planning'
            self.started_at = time.monotonic()
            self.planner.observe_position(self.position)
            response.success, response.message = True, 'Misión de prueba iniciada'
            self.publish_status()
        return response

    def stop(self, _request, response):
        self.finish('stopped', 'parada_por_servicio')
        response.success, response.message = True, 'Misión detenida'
        return response

    def finish(self, state: str, reason: str) -> None:
        self.active = False
        self.state = state
        self.phase = reason
        self.pending_cell = None
        self.pending_accepted = False
        self.publish_status()
        self.cancel_pub.publish(Empty())
        self.get_logger().info(f'Misión: {state} ({reason})')
        # TODO: parada segura real cuando exista hardware.

    def tick(self) -> None:
        if not self.active:
            return
        if self.grid is None or self.position is None:
            self.phase = 'waiting_inputs'
            self.publish_status()
            return
        if self.pending_cell is not None:
            if self.pending_accepted and self.position == self.pending_cell:
                self.pending_cell = None
                self.pending_accepted = False
            elif time.monotonic() - self.pending_since > float(self.get_parameter('move_timeout_s').value):
                self.finish('timeout', 'sin_respuesta_de_movimiento')
                return
            else:
                self.phase = 'waiting_move'
                self.publish_status()
                return
        if self.mode == 'informed' and self.position == self.goal:
            self.finish('success', 'meta_alcanzada')
            return
        if self.mode == 'uninformed' and self.exit_detected:
            self.finish('success', 'salida_detectada')
            return
        if self.moves >= int(self.get_parameter('max_steps').value):
            self.finish('step_limit', 'max_steps')
            return
        decision = self.planner.plan(self.grid, self.position, self.goal, self.heading)
        self.expanded_nodes += decision.expanded
        self.replans += 1
        self.publish_path(decision.path)
        if len(decision.path) < 2:
            self.finish('no_route', decision.reason)
            return
        next_cell = decision.path[1]
        self.pending_cell = next_cell
        self.pending_accepted = False
        self.pending_since = time.monotonic()
        self.phase = decision.reason
        self.move_pub.publish(Point(x=float(next_cell[0]), y=float(next_cell[1]), z=0.0))
        self.publish_status()

    def publish_path(self, cells: list[Cell]) -> None:
        if self.grid is None:
            return
        path = Path()
        path.header.frame_id = 'maze_sim'
        path.header.stamp = self.get_clock().now().to_msg()
        for cell in cells:
            x, y = self.grid.world_from_cell(cell)
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

    def publish_status(self) -> None:
        total = len(self.grid.cells) if self.grid else 0
        known = self.grid.known_cells() if self.grid else 0
        status = {
            'state': self.state, 'phase': self.phase,
            'mode': self.mode, 'strategy': self.strategy,
            'replans': self.replans, 'expanded_nodes': self.expanded_nodes,
            'blocked_goals': self.blocked_goals, 'moves': self.moves,
            'known_cells': known, 'total_cells': total,
            'coverage_pct': round(100.0 * known / total, 2) if total else None,
            'visited_cells': len(self.planner.visits),
            'elapsed_s': round(time.monotonic()-self.started_at, 3) if self.started_at else 0.0,
            'pose_x_m': round(self.pose_m.x, 3) if self.pose_m else None,
            'pose_y_m': round(self.pose_m.y, 3) if self.pose_m else None,
            'forward_clearance_m': round(self.clearance.x, 3) if self.clearance else None,
            'left_clearance_m': round(self.clearance.y, 3) if self.clearance else None,
            'right_clearance_m': round(self.clearance.z, 3) if self.clearance else None,
            'corridor_width_m': round(self.clearance.y+self.clearance.z, 3) if self.clearance else None,
        }
        self.status_pub.publish(String(data=json.dumps(status)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
