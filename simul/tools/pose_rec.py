#!/usr/bin/env python3
# map->base_link 궤적 + 회피 local plan을 CSV로 기록 (보고서 그림용)
import sys, rclpy, math
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import Path
from rclpy.parameter import Parameter
rclpy.init()
n = Node('pose_rec', parameter_overrides=[Parameter('use_sim_time', value=True)])
buf = Buffer(); TransformListener(buf, n)
f = open(sys.argv[1], 'w'); g = open(sys.argv[1].replace('.csv', '_local.csv'), 'w')
def tick():
    try:
        t = buf.lookup_transform('map', 'base_link', Time())
    except Exception:
        return
    tr, q = t.transform.translation, t.transform.rotation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    f.write(f'{n.get_clock().now().nanoseconds*1e-9:.2f},{tr.x:.3f},{tr.y:.3f},{yaw:.3f}\n'); f.flush()
def lp(m):
    if m.poses:
        g.write(';'.join(f'{p.pose.position.x:.2f},{p.pose.position.y:.2f}' for p in m.poses) + '\n'); g.flush()
n.create_timer(0.1, tick)
n.create_subscription(Path, '/local_plan', lp, 10)
rclpy.spin(n)
