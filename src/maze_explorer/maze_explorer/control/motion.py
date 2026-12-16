"""Control de un objetivo local, independiente de ROS.

Cálculo puro de velocidades en SI. Mission integra TF, publicación y seguridad.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, sin, sqrt


def angle_difference(target: float, current: float) -> float:
    return atan2(sin(target - current), cos(target - current))


def limit(value: float, low: float, high: float) -> float:
    return min(high, max(low, value))


def ramp(current: float, desired: float, increment: float) -> float:
    return limit(desired, current - increment, current + increment)


@dataclass
class MotionCommand:
    linear: float = 0.0
    angular: float = 0.0
    phase: str = 'idle'
    arrived: bool = False


class StepController:
    def __init__(self, max_linear: float, max_angular: float,
                 linear_accel: float, angular_accel: float,
                 position_tolerance: float = 0.025,
                 angle_tolerance: float = 0.055) -> None:
        if not all(isfinite(value) and value > 0 for value in (
                max_linear, max_angular, linear_accel, angular_accel,
                position_tolerance, angle_tolerance)):
            raise ValueError('Los límites de control deben ser positivos')
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.linear_accel = linear_accel
        self.angular_accel = angular_accel
        self.position_tolerance = position_tolerance
        self.angle_tolerance = angle_tolerance
        self.target: tuple[float, float] | None = None
        self.phase = 'idle'
        self.linear = 0.0
        self.angular = 0.0

    def begin(self, x: float, y: float) -> None:
        self.target = (x, y)
        self.phase = 'turn'
        self.linear = 0.0
        self.angular = 0.0

    def cancel(self) -> MotionCommand:
        self.target = None
        self.phase = 'idle'
        self.linear = 0.0
        self.angular = 0.0
        return MotionCommand(phase='stopped')

    def update(self, x: float, y: float, theta: float, dt: float) -> MotionCommand:
        if self.target is None:
            return MotionCommand(phase='idle')
        dt = limit(dt, 0.001, 0.20)
        dx, dy = self.target[0] - x, self.target[1] - y
        distance = hypot(dx, dy)
        if distance <= self.position_tolerance:
            self.cancel()
            return MotionCommand(phase='arrived', arrived=True)

        desired_heading = atan2(dy, dx)
        error = angle_difference(desired_heading, theta)
        if self.phase == 'turn':
            if abs(error) <= self.angle_tolerance:
                self.phase = 'drive'
                self.linear = self.angular = 0.0
                return MotionCommand(phase='drive')
            desired_angular = limit(3.0 * error, -self.max_angular, self.max_angular)
            self.angular = ramp(self.angular, desired_angular, self.angular_accel * dt)
            self.linear = 0.0
            return MotionCommand(angular=self.angular, phase='turn')

        if abs(error) > 0.22:
            self.phase = 'turn'
            self.linear = 0.0
            self.angular = 0.0
            return MotionCommand(phase='turn')

        # Frenado progresivo: velocidad máxima disminuye cerca del destino.
        stop_speed = sqrt(max(0.0, 2.0 * self.linear_accel * distance))
        desired_linear = min(self.max_linear, 2.0 * distance, stop_speed)
        desired_linear *= max(0.3, 1.0 - abs(error))
        self.linear = ramp(self.linear, desired_linear, self.linear_accel * dt)
        self.angular = ramp(self.angular, limit(2.0 * error, -self.max_angular, self.max_angular), self.angular_accel * dt)
        return MotionCommand(self.linear, self.angular, 'drive')
