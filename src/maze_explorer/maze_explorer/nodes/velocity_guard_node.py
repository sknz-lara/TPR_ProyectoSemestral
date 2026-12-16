"""Independent wall-clock watchdog; only publisher of /cmd_vel in autonomous mode."""
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class VelocityGuard(Node):
    def __init__(self):
        super().__init__('maze_velocity_guard'); self.command=None; self.received=0.; self.scan_at=0.
        self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(Twist,'/maze/cmd_vel_raw',self.on_cmd,1)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME); self.create_timer(.05,self.tick,clock=self.steady)
    def on_scan(self,msg): self.scan_at=time.monotonic()
    def on_cmd(self,msg):
        x,w=msg.linear.x,msg.angular.z
        self.command=msg if math.isfinite(x) and math.isfinite(w) and 0<=x<=.18 and abs(w)<=1. else None
        self.received=time.monotonic()
    def tick(self):
        now=time.monotonic()
        self.pub.publish(self.command if self.command is not None and now-self.received<.4 and now-self.scan_at<1. else Twist())


def main(args=None):
    rclpy.init(args=args); node=VelocityGuard()
    try: rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        if rclpy.ok(): node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
