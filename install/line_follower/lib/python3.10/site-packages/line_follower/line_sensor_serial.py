#!/usr/bin/env python3
"""Pembaca sensor IR dari serial ESP32 (untuk tahap hardware nyata)."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8MultiArray


class LineSensorSerialNode(Node):
    def __init__(self):
        super().__init__('line_sensor_serial')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.ir_pub = self.create_publisher(Int8MultiArray, '/ir_sensors', 10)
        self.get_logger().info('Node pembaca serial IR ESP32 siap.')


def main(args=None):
    rclpy.init(args=args)
    node = LineSensorSerialNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
