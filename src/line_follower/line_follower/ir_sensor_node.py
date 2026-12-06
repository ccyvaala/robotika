#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Int8MultiArray
from line_follower.track_generator import is_black_surface


class IRSensorNode(Node):
    def __init__(self):
        super().__init__('ir_sensor_node')
        self.sensor_x = 0.16
        self.sensor_y_offsets = [0.070, 0.032, 0.0, -0.032, -0.070]
        self.robot_x = 0.0
        self.robot_y = 2.0
        self.robot_yaw = 0.0

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.ir_pub = self.create_publisher(Int8MultiArray, '/ir_sensors', 10)
        self.create_timer(1.0 / 30.0, self.publish_ir)

    def odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)

    def publish_ir(self):
        cos_y = math.cos(self.robot_yaw)
        sin_y = math.sin(self.robot_yaw)
        readings = []
        for y_off in self.sensor_y_offsets:
            wx = self.robot_x + (self.sensor_x * cos_y - y_off * sin_y)
            wy = self.robot_y + (self.sensor_x * sin_y + y_off * cos_y)
            readings.append(1 if is_black_surface(wx, wy) else 0)

        msg = Int8MultiArray()
        msg.data = readings
        self.ir_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = IRSensorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
