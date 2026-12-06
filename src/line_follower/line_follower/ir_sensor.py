import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32, Float32
from line_follower.detector_core import compute_ir_error


class IRSensorNode(Node):
    def __init__(self):
        super().__init__('ir_sensor')
        self.declare_parameter('range_threshold', 0.039)
        self.r_left = 0.045
        self.r_center = 0.045
        self.r_right = 0.045

        self.pub_left = self.create_publisher(Int32, '/ir_left', 10)
        self.pub_center = self.create_publisher(Int32, '/ir_center', 10)
        self.pub_right = self.create_publisher(Int32, '/ir_right', 10)
        self.pub_error = self.create_publisher(Float32, '/line_error', 10)

        for t in ('/ir/left', '/ir/ir_left_plugin/out'):
            self.create_subscription(LaserScan, t, self._cb_left, qos_profile_sensor_data)
        for t in ('/ir/center', '/ir/ir_center_plugin/out'):
            self.create_subscription(LaserScan, t, self._cb_center, qos_profile_sensor_data)
        for t in ('/ir/right', '/ir/ir_right_plugin/out'):
            self.create_subscription(LaserScan, t, self._cb_right, qos_profile_sensor_data)

        self.create_timer(0.02, self.publish_ir)
        self.get_logger().info('Node ir_sensor aktif.')

    @staticmethod
    def _min_range(msg: LaserScan):
        vals = [float(r) for r in msg.ranges if math.isfinite(r) and r > 0.0]
        return min(vals) if vals else None

    def _cb_left(self, msg: LaserScan):
        v = self._min_range(msg)
        if v is not None:
            self.r_left = v

    def _cb_center(self, msg: LaserScan):
        v = self._min_range(msg)
        if v is not None:
            self.r_center = v

    def _cb_right(self, msg: LaserScan):
        v = self._min_range(msg)
        if v is not None:
            self.r_right = v

    def publish_ir(self):
        th = float(self.get_parameter('range_threshold').value)
        l_val = 1 if self.r_left < th else 0
        c_val = 1 if self.r_center < th else 0
        r_val = 1 if self.r_right < th else 0

        for pub, v in ((self.pub_left, l_val), (self.pub_center, c_val), (self.pub_right, r_val)):
            m = Int32()
            m.data = v
            pub.publish(m)

        found, err = compute_ir_error(l_val, c_val, r_val)
        em = Float32()
        em.data = float(err) if found else float('nan')
        self.pub_error.publish(em)

        self.get_logger().info(
            f'IR[L,C,R]=[{l_val}, {c_val}, {r_val}] (jarak: {self.r_left*100:.2f}, {self.r_center*100:.2f}, {self.r_right*100:.2f} cm)',
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    n = IRSensorNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()
