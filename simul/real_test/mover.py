# 다른 리모 흉내. 로봇이 trigger m 안으로 오면 시작.
#  follow : 레이싱 라인을 따라 0.35 m/s로 계속 앞으로 (추월해야 함)
#  reverse: 로봇 쪽으로 0.3 m/s 후진 3초 → 정지 (다가오는 리모)
#  brake  : 0.35 m/s로 가다가 로봇이 1.2 m 안에 오면 급정거 후 0.4 m/s 후진 2초 → 정지
import sys, math, numpy as np, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener
rl = np.loadtxt(sys.argv[1], delimiter=',', comments='#')[:, :2]
out = open(sys.argv[2], 'w'); mode = sys.argv[3]
rclpy.init(); n = Node('mover_ctl', parameter_overrides=[Parameter('use_sim_time', value=True)])
buf = Buffer(); TransformListener(buf, n)
pub = n.create_publisher(Twist, '/mover/cmd_vel', 10)
st = {'p': None, 't0': None}
def odom(m):
    q = m.pose.pose.orientation
    st['p'] = (m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
n.create_subscription(Odometry, '/mover/odom', odom, 10)
def tick():
    if st['p'] is None: return
    now = n.get_clock().now().nanoseconds * 1e-9
    x, y, yaw = st['p']
    out.write(f'{now:.2f},{x:.3f},{y:.3f},{yaw:.3f}\n'); out.flush()
    if st['t0'] is None:
        try:
            tr = buf.lookup_transform('map', 'base_link', Time()).transform.translation
            if math.hypot(tr.x - x, tr.y - y) < 3.0:
                st['t0'] = now; n.get_logger().info('start')
        except Exception:
            pass
        v = 0.0
    else:
        t = now - st['t0']
        if mode == 'brake':
            try:
                tr = buf.lookup_transform('map', 'base_link', Time()).transform.translation
                dist = math.hypot(tr.x - x, tr.y - y)
            except Exception:
                dist = 9.0
            if st.get('tb') is None and dist < 1.2:
                st['tb'] = now; n.get_logger().info('brake')
            v = 0.35 if st.get('tb') is None else (-0.4 if now - st['tb'] < 2.0 else 0.0)
        else:
            v = 0.35 if mode == 'follow' else (-0.3 if t < 3.0 else 0.0)
    i = int(np.argmin(np.hypot(rl[:, 0] - x, rl[:, 1] - y)))
    j = (i + (3 if v >= 0 else -3)) % len(rl); k = (i + 3) % len(rl)
    tang = math.atan2(rl[k, 1] - rl[i, 1], rl[k, 0] - rl[i, 0])
    dx, dy = rl[j, 0] - x, rl[j, 1] - y; dn = math.hypot(dx, dy) or 1.0
    vx_w, vy_w = abs(v) * dx / dn, abs(v) * dy / dn
    m = Twist()
    m.linear.x = math.cos(yaw) * vx_w + math.sin(yaw) * vy_w
    m.linear.y = -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w
    m.angular.z = 2.0 * math.atan2(math.sin(tang - yaw), math.cos(tang - yaw))
    pub.publish(m)
n.create_timer(0.05, tick); rclpy.spin(n)
