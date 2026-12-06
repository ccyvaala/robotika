#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Pose

LINE_WIDTH = 0.06


def _arc_points(cx: float, cy: float, r: float, start_deg: float, end_deg: float, steps: int = 18):
    pts = []
    for i in range(steps + 1):
        ang = math.radians(start_deg + (end_deg - start_deg) * i / steps)
        pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    return pts


def get_polylines() -> list[list[tuple[float, float]]]:
    lines = []

    # 1. Jalur awal dari kotak START (0.0, 2.0) ke belah ketupat (1.7, 2.0)
    lines.append([(0.0, 2.0), (1.7, 2.0)])

    # 2. Percabangan belah ketupat (Diamond)
    lines.append([(1.7, 2.0), (2.25, 2.55), (2.8, 2.0)])
    lines.append([(1.7, 2.0), (2.25, 1.45), (2.8, 2.0)])

    # 3. Tikungan 90 derajat & S-Curve Loops
    main_curve = [
        (2.8, 2.0),
        (3.6, 2.0),
        (3.6, 1.15),
        (4.8, 1.15),
    ]
    main_curve.extend(_arc_points(4.8, 0.575, 0.575, 90, -90, 20))
    main_curve.append((4.0, 0.0))
    main_curve.extend(_arc_points(4.0, -0.575, 0.575, 90, 270, 20))
    main_curve.append((4.8, -1.15))
    main_curve.extend(_arc_points(4.8, -1.725, 0.575, 90, -90, 20))
    main_curve.append((2.7, -2.3))
    lines.append(main_curve)

    # 4. Dua persimpangan silang (+) di lengkungan S
    lines.append([(4.35, 1.60), (4.35, 0.70)])
    lines.append([(4.35, -0.70), (4.35, -1.60)])

    # 5. Garis putus-putus (- - - -) menuju lingkaran STOP (0.0, -2.3)
    lines.append([(2.70, -2.3), (2.25, -2.3)])
    lines.append([(2.08, -2.3), (1.63, -2.3)])
    lines.append([(1.46, -2.3), (1.01, -2.3)])
    lines.append([(0.84, -2.3), (0.39, -2.3)])
    lines.append([(0.22, -2.3), (0.00, -2.3)])

    # 6. Jalur cabang diagonal & 2 kait buntu melengkung
    lines.append([
        (2.7, -2.3),
        (0.7, 0.4),
        (0.0, -0.3),
        (0.0, -2.3),
    ])
    hook1 = [(1.45, -0.61), (1.05, -1.05)]
    hook1.extend(_arc_points(1.32, -1.30, 0.37, 135, 320, 14))
    lines.append(hook1)

    hook2 = [(1.95, -1.28), (2.35, -0.85)]
    hook2.extend(_arc_points(2.08, -0.60, 0.37, -45, 140, 14))
    lines.append(hook2)

    return lines


def is_black_surface(px: float, py: float) -> bool:
    if abs(px - 0.0) <= 0.28 and abs(py - 2.0) <= 0.28:
        return True
    if math.hypot(px - 0.0, py - (-2.3)) <= 0.34:
        return True

    half_w = LINE_WIDTH / 2.0
    for poly in get_polylines():
        for i in range(len(poly) - 1):
            x1, y1 = poly[i]
            x2, y2 = poly[i + 1]
            dx, dy = x2 - x1, y2 - y1
            len_sq = dx * dx + dy * dy
            if len_sq < 1e-9:
                dist = math.hypot(px - x1, py - y1)
            else:
                t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / len_sq))
                dist = math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))
            if dist <= half_w:
                return True
    return False


def build_sdf() -> str:
    visuals = [
        """
      <visual name="start_square">
        <pose>0.0 2.0 0.0016 0 0 0</pose>
        <geometry><box><size>0.56 0.56 0.001</size></box></geometry>
        <material><ambient>0.01 0.01 0.01 1</ambient><diffuse>0.01 0.01 0.01 1</diffuse></material>
      </visual>""",
        """
      <visual name="stop_circle">
        <pose>0.0 -2.3 0.0016 0 0 0</pose>
        <geometry><cylinder><radius>0.34</radius><length>0.001</length></cylinder></geometry>
        <material><ambient>0.01 0.01 0.01 1</ambient><diffuse>0.01 0.01 0.01 1</diffuse></material>
      </visual>""",
    ]

    seg_id = 0
    for poly in get_polylines():
        for i in range(len(poly) - 1):
            x1, y1 = poly[i]
            x2, y2 = poly[i + 1]
            seg_len = math.hypot(x2 - x1, y2 - y1)
            if seg_len < 1e-5:
                continue
            mid_x, mid_y = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            yaw = math.atan2(y2 - y1, x2 - x1)
            visuals.append(f"""
      <visual name="seg_{seg_id}">
        <pose>{mid_x:.4f} {mid_y:.4f} 0.0015 0 0 {yaw:.4f}</pose>
        <geometry><box><size>{seg_len + 0.022:.4f} {LINE_WIDTH:.4f} 0.001</size></box></geometry>
        <material><ambient>0.02 0.02 0.02 1</ambient><diffuse>0.02 0.02 0.02 1</diffuse></material>
      </visual>""")
            seg_id += 1

    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="competition_track">
    <static>true</static>
    <link name="link">
      <collision name="floor_col">
        <pose>2.7 0.0 0.0005 0 0 0</pose>
        <geometry><box><size>9.0 9.0 0.001</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="floor_vis">
        <pose>2.7 0.0 0.0005 0 0 0</pose>
        <geometry><box><size>9.0 9.0 0.001</size></box></geometry>
        <material><ambient>0.96 0.96 0.96 1</ambient><diffuse>0.96 0.96 0.96 1</diffuse></material>
      </visual>
      {''.join(visuals)}
    </link>
  </model>
</sdf>"""


class TrackGenerator(Node):
    def __init__(self):
        super().__init__('track_generator')
        client = self.create_client(SpawnEntity, '/spawn_entity')
        while not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('Menunggu Gazebo /spawn_entity...')

        req = SpawnEntity.Request()
        req.name = 'competition_track'
        req.xml = build_sdf()
        req.initial_pose = Pose()
        req.reference_frame = 'world'

        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        self.get_logger().info('Lintasan START -> STOP berhasil dimuat di Gazebo!')


def main(args=None):
    rclpy.init(args=args)
    node = TrackGenerator()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
