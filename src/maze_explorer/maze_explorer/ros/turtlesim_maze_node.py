from __future__ import annotations

import json
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose2D, Twist, Vector3
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty as EmptyMsg, String
from std_srvs.srv import Empty as EmptySrv
from turtlesim.msg import Pose as TurtlePose
from turtlesim.srv import Kill, SetPen, Spawn, TeleportAbsolute

from maze_explorer.core.clearance import estimate_clearance
from maze_explorer.core.maze_sim import MazeSim
from maze_explorer.core.motion import StepController
from maze_explorer.core.turtle_board import TurtleBoard


class TurtlesimMazeNode(Node):
    def __init__(self) -> None:
        super().__init__('maze_turtlesim')
        root = Path(get_package_share_directory('maze_explorer'))
        default_file = next((path for path in (root / 'levels' / 'maze_easy.txt',
                                              root / 'examples' / 'maze_easy.txt')
                             if path.exists()), root / 'examples' / 'maze_easy.txt')
        self.declare_parameter('maze_file', str(default_file))
        self.declare_parameter('sensor_range_cells', 4)
        self.declare_parameter('resolution_m', 0.20)
        self.declare_parameter('max_linear_speed', 1.1)
        self.declare_parameter('max_angular_speed', 2.2)
        self.declare_parameter('linear_acceleration', 2.5)
        self.declare_parameter('angular_acceleration', 5.0)
        self.declare_parameter('motion_timeout_s', 16.0)

        self.world = MazeSim(
            str(self.get_parameter('maze_file').value),
            int(self.get_parameter('sensor_range_cells').value),
            float(self.get_parameter('resolution_m').value),
        )
        self.board = TurtleBoard(self.world.truth)
        self.controller = StepController(
            max_linear=float(self.get_parameter('max_linear_speed').value),
            max_angular=float(self.get_parameter('max_angular_speed').value),
            linear_accel=float(self.get_parameter('linear_acceleration').value),
            angular_accel=float(self.get_parameter('angular_acceleration').value),
        )

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/maze/observed_map', latched)
        self.cell_pub = self.create_publisher(Point, '/maze/robot_cell', 10)
        self.pose_pub = self.create_publisher(Pose2D, '/maze/robot_pose', 10)
        self.exit_pub = self.create_publisher(Bool, '/maze/exit_detected', 10)
        self.result_pub = self.create_publisher(String, '/maze/move_result', 10)
        self.clearance_pub = self.create_publisher(Vector3, '/maze/clearance', 10)
        self.ready_pub = self.create_publisher(Bool, '/maze/ready', latched)
        self.motion_pub = self.create_publisher(String, '/maze/motion_state', 10)
        self.velocity_pub = self.create_publisher(Twist, '/robot/cmd_vel', 10)
        self.create_subscription(TurtlePose, '/robot/pose', self.on_turtle_pose, 10)
        self.create_subscription(Point, '/maze/move_request', self.on_move, 10)
        self.create_subscription(EmptyMsg, '/maze/cancel_move', self.on_cancel, 10)

        # /turtle1 es únicamente una brocha: se elimina tras dibujar.
        self.turtle_clients = {
            'clear': self.create_client(EmptySrv, '/clear'),
            'pen': self.create_client(SetPen, '/turtle1/set_pen'),
            'teleport': self.create_client(TeleportAbsolute, '/turtle1/teleport_absolute'),
            'kill': self.create_client(Kill, '/kill'),
            'spawn': self.create_client(Spawn, '/spawn'),
            'robot_pen': self.create_client(SetPen, '/robot/set_pen'),
        }
        self.setup_ops = self._drawing_commands()
        self.setup_index = 0
        self.setup_future = None
        self.setup_delay_until = None  # Esperar render de turtlesim entre teleports.
        self.ready = False
        self.turtle_pose: TurtlePose | None = None
        self.pose_time = 0.0
        self.pending: tuple[int, int] | None = None
        self.pending_start = 0.0
        self.last_motion_tick = time.monotonic()
        self.heading = (1, 0)
        self.create_timer(0.025, self.setup_tick)
        self.create_timer(0.05, self.motion_tick)
        self.create_timer(0.2, self.publish_state)
        self.ready_pub.publish(Bool(data=False))
        self.get_logger().info('Esperando turtlesim; dibujando laberinto antes de habilitar misión...')

    def _drawing_commands(self) -> list[tuple[str, object]]:
        commands: list[tuple[str, object]] = [('clear', None), ('pen', (0, 0, 0, 1, 1))]
        for line in self.board.walls() + self.board.markers(self.world.start, self.world.exit_cell):
            commands.extend([
                ('teleport', line.start),
                ('wait', 0.06),  # Dejar que turtlesim dibuje tras cada teleport.
                ('pen', (*line.color, line.width, 0)),
                ('teleport', line.end),
                ('wait', 0.06),
                ('pen', (0, 0, 0, 1, 1)),
            ])
        commands.extend([('kill', 'turtle1'),
                         ('spawn', self.board.center(self.world.start)),
                         ('robot_pen', (230, 30, 40, 2, 0))])
        return commands

    def _request(self, kind: str, value):
        if kind == 'clear':
            return EmptySrv.Request()
        if kind in ('pen', 'robot_pen'):
            req = SetPen.Request()
            req.r, req.g, req.b, req.width, req.off = value
            return req
        if kind == 'teleport':
            req = TeleportAbsolute.Request()
            req.x, req.y, req.theta = float(value[0]), float(value[1]), 0.0
            return req
        if kind == 'kill':
            req = Kill.Request()
            req.name = value
            return req
        if kind == 'spawn':
            req = Spawn.Request()
            req.x, req.y, req.theta, req.name = float(value[0]), float(value[1]), 0.0, 'robot'
            return req
        raise ValueError(kind)

    def setup_tick(self) -> None:
        if self.ready:
            return
        if self.setup_future is not None:
            if not self.setup_future.done():
                return
            try:
                self.setup_future.result()
            except Exception as error:
                self.get_logger().error(f'Fallo al dibujar el laberinto: {error}')
                self.setup_ops = []
                return
            self.setup_index += 1
            self.setup_future = None
        if self.setup_index < len(self.setup_ops):
            kind, value = self.setup_ops[self.setup_index]
            if kind == 'wait':
                if self.setup_delay_until is None:
                    self.setup_delay_until = time.monotonic() + float(value)
                if time.monotonic() >= self.setup_delay_until:
                    self.setup_delay_until = None
                    self.setup_index += 1
                return
            client = self.turtle_clients[kind]
            if client.service_is_ready():
                self.setup_future = client.call_async(self._request(kind, value))
            return
        if self.turtle_pose is None:
            return
        self.ready = True
        self.ready_pub.publish(Bool(data=True))
        self.publish_state()
        self.get_logger().info('Laberinto dibujado; tortuga robot lista. Ejecuta /maze/start.')

    def on_turtle_pose(self, msg: TurtlePose) -> None:
        self.turtle_pose = msg
        self.pose_time = time.monotonic()
        if not self.ready:
            return
        x, y = self.board.meters_from_turtle(msg.x, msg.y)
        self.pose_pub.publish(Pose2D(x=x, y=y, theta=msg.theta))

    def _velocity(self, linear: float = 0.0, angular: float = 0.0) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.velocity_pub.publish(msg)

    def on_move(self, msg: Point) -> None:
        cell = (round(msg.x), round(msg.y))
        integer = abs(msg.x - cell[0]) < 1e-6 and abs(msg.y - cell[1]) < 1e-6
        if not self.ready or self.pending is not None:
            self.get_logger().warning('Se ignoró orden: simulador no listo o movimiento en curso')
            return
        x, y = self.world.robot_cell
        adjacent = abs(cell[0] - x) + abs(cell[1] - y) == 1
        if not integer or not adjacent or not self.world.truth.free(cell):
            self.world.blocked += 1
            self._report_move(False, cell)
            return
        self.pending = cell
        self.pending_start = time.monotonic()
        self.last_motion_tick = self.pending_start
        tx, ty = self.board.center(cell)
        self.controller.begin(tx, ty)
        self.get_logger().info(f'Avanzando {self.world.robot_cell} -> {cell}')

    def on_cancel(self, _msg: EmptyMsg) -> None:
        self.controller.cancel()
        self.pending = None
        self._velocity()
        self.motion_pub.publish(String(data='stopped'))

    def _report_move(self, ok: bool, target: tuple[int, int]) -> None:
        # Conservar el contrato del gestor de misión anterior.
        self.publish_state()
        info = {'ok': ok, 'target': list(target),
                'position': list(self.world.robot_cell), 'blocked_total': self.world.blocked}
        self.result_pub.publish(String(data=json.dumps(info)))

    def motion_tick(self) -> None:
        if not self.ready or self.pending is None:
            return
        now = time.monotonic()
        if self.turtle_pose is None or now - self.pose_time > 1.5:
            self._velocity()
            self._abort_move('sin_pose_de_turtlesim')
            return
        if now - self.pending_start > float(self.get_parameter('motion_timeout_s').value):
            self._velocity()
            self._abort_move('timeout_control')
            return
        dt = now - self.last_motion_tick
        self.last_motion_tick = now
        c = self.controller.update(self.turtle_pose.x, self.turtle_pose.y,
                                   self.turtle_pose.theta, dt)
        self._velocity(c.linear, c.angular)
        self.motion_pub.publish(String(data=c.phase))
        if c.arrived:
            # Confirmación únicamente después de alcanzar el centro de la celda.
            target = self.pending
            old = self.world.robot_cell
            ok = self.world.move_one_cell(target)
            self.pending = None
            if ok:
                self.heading = (target[0] - old[0], target[1] - old[1])
            self._report_move(ok, target)

    def _abort_move(self, reason: str) -> None:
        target = self.pending
        self.pending = None
        self.controller.cancel()
        self.motion_pub.publish(String(data=reason))
        if target is not None:
            self.world.blocked += 1
            self._report_move(False, target)
            self.get_logger().warning(f'Movimiento abortado: {reason}')

    def publish_state(self) -> None:
        if not self.ready:
            return
        grid = self.world.observed
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'maze_sim'  # Solo frame didáctico, NO TF.
        msg.info.resolution = grid.resolution
        msg.info.width, msg.info.height = grid.width, grid.height
        msg.info.origin.position.x = grid.origin_x
        msg.info.origin.position.y = grid.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = list(grid.cells)
        self.map_pub.publish(msg)
        cell = self.world.robot_cell
        self.cell_pub.publish(Point(x=float(cell[0]), y=float(cell[1]), z=0.0))
        self.exit_pub.publish(Bool(data=self.world.exit_detected))
        # La holgura depende SOLO del mapa observado, que todavía tiene incógnitas.
        heading = ((self.pending[0]-cell[0], self.pending[1]-cell[1])
                   if self.pending is not None else self.heading)
        c = estimate_clearance(grid, cell, heading)
        self.clearance_pub.publish(Vector3(x=c.forward_m, y=c.left_m, z=c.right_m))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TurtlesimMazeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node._velocity()
            except Exception:
                pass  # El contexto puede cerrarse simultáneamente al Ctrl+C.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
