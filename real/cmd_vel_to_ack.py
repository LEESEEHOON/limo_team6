#!/usr/bin/env python3
"""키보드 teleop(/cmd_vel, Twist) → /limo/ack_cmd(AckermannDrive) 변환.

LIMO2 PRO 는 /limo/ack_cmd 만 들어서 teleop_twist_keyboard 로는 안 움직인다.
teleop 을 끄면 아무것도 안 보내므로 자율주행과 섞이지 않는다 (주행 중엔 teleop 끄기).
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from ackermann_msgs.msg import AckermannDrive

L, MAX = 0.20, 0.51   # 축거 [m], 최대 조향 명령 [rad] (PRO 드라이버가 받는 상한. 주행 코드의 보정된 명령을 자르지 않게)


class Relay(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_ack')
        self.pub = self.create_publisher(AckermannDrive, '/limo/ack_cmd', 10)
        self.create_subscription(Twist, '/cmd_vel', self.cb, 10)

    def cb(self, t):
        v, w = t.linear.x, t.angular.z
        d = math.atan(L * w / v) if abs(v) > 0.01 else MAX * max(-1.0, min(1.0, w))
        self.pub.publish(AckermannDrive(speed=float(v), steering_angle=float(max(-MAX, min(MAX, d)))))


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
