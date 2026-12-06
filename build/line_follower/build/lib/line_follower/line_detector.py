#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8MultiArray, Float32, String
from line_follower.detector_core import IRLineAnalyzer


class LineDetectorNode(Node):
    def __init__(self):
        super().__init__('line_detector')
        self.declare_parameter('stop_confirm_ticks', 14)
        self.declare_parameter('gap_bridge_ticks', 35)

        stop_ticks = self.get_parameter('stop_confirm_ticks').value
        gap_ticks = self.get_parameter('gap_bridge_ticks').value
        self.analyzer = IRLineAnalyzer(stop_ticks, gap_ticks)

        self.create_subscription(Int8MultiArray, '/ir_sensors', self.ir_cb, 10)
        self.error_pub = self.create_publisher(Float32, '/line_error', 10)
        self.state_pub = self.create_publisher(String, '/line_state', 10)
        self.prev_state = ''

    def ir_cb(self, msg: Int8MultiArray):
        if len(msg.data) != 5:
            return
        state, error = self.analyzer.update(list(msg.data))

        if state == 'STOP' and self.prev_state != 'STOP':
            self.get_logger().info('Lingkaran STOP hitam terdeteksi! Menghentikan robot.')
        self.prev_state = state

        s_msg = String()
        s_msg.data = state
        self.state_pub.publish(s_msg)

        e_msg = Float32()
        e_msg.data = float(error)
        self.error_pub.publish(e_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LineDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
