#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String
from geometry_msgs.msg import Twist
from line_follower.pid_core import PIDCore


class PIDControllerNode(Node):
    def __init__(self):
        super().__init__('pid_controller')
        self.declare_parameter('kp', 1.15)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.08)
        self.declare_parameter('max_angular_vel', 2.4)
        self.declare_parameter('base_linear_vel', 0.17)
        self.declare_parameter('turn_linear_vel', 0.12)
        self.declare_parameter('sharp_turn_angular', 1.65)
        self.declare_parameter('search_angular', 1.35)

        kp = self.get_parameter('kp').value
        ki = self.get_parameter('ki').value
        kd = self.get_parameter('kd').value
        max_w = self.get_parameter('max_angular_vel').value

        self.base_v = self.get_parameter('base_linear_vel').value
        self.turn_v = self.get_parameter('turn_linear_vel').value
        self.sharp_w = self.get_parameter('sharp_turn_angular').value
        self.search_w = self.get_parameter('search_angular').value

        self.pid = PIDCore(kp, ki, kd, max_w)
        self.state = 'START'
        self.error = 0.0

        self.create_subscription(String, '/line_state', self.state_cb, 10)
        self.create_subscription(Float32, '/line_error', self.error_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.dt = 1.0 / 30.0
        self.create_timer(self.dt, self.control_loop)

    def state_cb(self, msg: String):
        self.state = msg.data

    def error_cb(self, msg: Float32):
        self.error = msg.data

    def control_loop(self):
        cmd = Twist()

        if self.state == 'STOP':
            self.cmd_pub.publish(cmd)
            return

        if self.state in ('START', 'CROSSING', 'GAP'):
            cmd.linear.x = self.base_v
            cmd.angular.z = 0.0
        elif self.state == 'SHARP_TURN':
            cmd.linear.x = 0.04
            cmd.angular.z = self.sharp_w if self.error > 0.0 else -self.sharp_w
        elif self.state == 'SEARCH':
            cmd.linear.x = 0.03
            cmd.angular.z = self.search_w if self.error >= 0.0 else -self.search_w
        else:  # FOLLOW
            cmd.linear.x = self.base_v if abs(self.error) < 0.6 else self.turn_v
            cmd.angular.z = self.pid.compute(self.error, self.dt)

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PIDControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
