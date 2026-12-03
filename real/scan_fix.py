#!/usr/bin/env python3
"""/scan 점 개수를 처음 받은 개수로 고정해서 /scan_fixed 로 다시 낸다.

LIMO 라이다는 한 바퀴 점 개수가 248/249 처럼 바뀌는데, slam_toolbox 는 처음과 개수가 다른 스캔을 버린다
('LaserRangeScan contains 248 range readings, expected 249' → 지도가 안 만들어짐, map→base_link 대기 중).
리모마다 라이다가 달라서 개수는 첫 스캔에서 정한다.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFix(Node):
    def __init__(self):
        super().__init__('scan_fix')
        self.n = None
        self.pub = self.create_publisher(LaserScan, '/scan_fixed', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, m):
        if self.n is None:
            self.n = len(m.ranges)
            self.get_logger().info(f'점 개수 {self.n}개로 고정 → /scan_fixed')
        n = self.n
        if len(m.ranges) != n:
            m.ranges = (list(m.ranges) + [float('inf')] * n)[:n]
            m.intensities = (list(m.intensities) + [0.0] * n)[:n] if len(m.intensities) else []
        m.angle_max = m.angle_min + m.angle_increment * (n - 1)
        self.pub.publish(m)


def main():
    rclpy.init()
    node = ScanFix()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
