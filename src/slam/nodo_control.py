"""Nodo de control que explora el entorno mientras SLAM construye el mapa."""
import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class NodoControl(Node):
    """Navegación reactiva basada en LaserScan."""

    def __init__(self):
        super().__init__('nodo_control')
        self.declare_parameter('dist_obstaculo', 0.5)
        self.declare_parameter('vel_lineal', 0.15)
        self.declare_parameter('vel_angular', 0.6)

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            LaserScan, 'scan', self.scan_cb, 10)

    def _min_rango(self, scan, ang_ini, ang_fin):
        """Distancia mínima en un sector angular (grados, 0 = frente)."""
        valores = []
        n = len(scan.ranges)
        for i, r in enumerate(scan.ranges):
            ang = math.degrees(scan.angle_min + i * scan.angle_increment)
            ang = (ang + 180) % 360 - 180
            if ang_ini <= ang <= ang_fin and math.isfinite(r) and r > scan.range_min:
                valores.append(r)
        return min(valores) if valores else float('inf')

    def scan_cb(self, scan):
        d_lim = self.get_parameter('dist_obstaculo').value
        v = self.get_parameter('vel_lineal').value
        w = self.get_parameter('vel_angular').value

        frente = self._min_rango(scan, -30, 30)
        izq = self._min_rango(scan, 30, 90)
        der = self._min_rango(scan, -90, -30)

        cmd = Twist()
        if frente > d_lim:
            cmd.linear.x = v
        else:
            # Gira hacia el lado con más espacio
            cmd.angular.z = w if izq > der else -w
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoControl()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.pub.publish(Twist())
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()