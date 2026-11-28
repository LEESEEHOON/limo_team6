# 시뮬 실제 위치 기록: /odom (gazebo ackermann 플러그인 = 실제 위치) → t,x,y,yaw
# SLAM 위치(pose_rec)는 한 바퀴 끝 무렵 오차가 쌓여서, 상대 리모와의 간격은 이걸로 잰다
import sys, math, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
out = open(sys.argv[1], 'w')
rclpy.init()
n = Node('gt_rec', parameter_overrides=[Parameter('use_sim_time', value=True)])
last = [0.0]
def cb(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if t - last[0] < 0.05: return
    last[0] = t; q = m.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    out.write(f'{t:.2f},{m.pose.pose.position.x:.3f},{m.pose.pose.position.y:.3f},{yaw:.3f}\n'); out.flush()
n.create_subscription(Odometry, '/odom', cb, 50)
rclpy.spin(n)
