# 레이싱 상대 리모 흉내 (리모 크기 상자, planar_move). 우리 로봇이 출발하면(0.2 m 이동) 같이 출발.
# usage: race_mover.py <raceline.csv> <기록.csv> <ns> <mode> <속도> <옆 오프셋[m, 왼쪽+]> [벽 지도 q1_grid.npz]
#  cruise : 레이싱 라인(+오프셋)을 일정 속도로 계속 주행
#  brake  : cruise로 가다가 우리 로봇이 뒤 1.0 m 안에 오면 급정거 1 s → 0.3 m/s 후진 1 s → 다시 출발 (한 번만)
#  defend : cruise로 가다가 우리 로봇이 뒤 1.5 m 안에 오면 우리 쪽으로 차선을 옮겨 막음 (다른 팀 코드를 못 믿는 상황)
#  weave  : 오프셋을 ±0.25 m, 주기 3 s로 좌우로 흔들며 주행 (불안정한 다른 팀 코드)
#  속도 0  : 그 자리에 멈춰 있는 고장 차
import sys, math, numpy as np, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener

rl = np.loadtxt(sys.argv[1], delimiter=',', comments='#')[:, :2]
out = open(sys.argv[2], 'w')
ns, mode, v_cruise, off0 = sys.argv[3], sys.argv[4], float(sys.argv[5]), float(sys.argv[6])
tang = np.roll(rl, -1, axis=0) - np.roll(rl, 1, axis=0)
tang /= np.hypot(tang[:, 0], tang[:, 1])[:, None]
nrm = np.column_stack([-tang[:, 1], tang[:, 0]])
# 벽 지도(있으면): 레이싱 라인 점마다 왼쪽/오른쪽으로 벽까지 거리 → 오프셋이 벽을 넘지 않게 (차폭 절반 + 여유 0.2 m)
lim_l = np.full(len(rl), 0.6); lim_r = np.full(len(rl), 0.6)
if len(sys.argv) > 7:
    z = np.load(sys.argv[7]); occ = z['occ'].astype(bool); res, ox, oy = float(z['res']), float(z['ox']), float(z['oy'])
    def wall(px, py):
        c, r = int((px - ox) // res), int((py - oy) // res)
        return not (0 <= r < occ.shape[0] and 0 <= c < occ.shape[1]) or occ[r, c]
    for i in range(len(rl)):
        for sgn, lim in ((1, lim_l), (-1, lim_r)):
            for d in np.arange(0.0, 1.0, 0.05):
                if wall(rl[i, 0] + sgn * nrm[i, 0] * d, rl[i, 1] + sgn * nrm[i, 1] * d):
                    lim[i] = max(d - 0.31, 0.0); break

rclpy.init()
n = Node(f'{ns}_ctl', parameter_overrides=[Parameter('use_sim_time', value=True)])
buf = Buffer(); TransformListener(buf, n)
pub = n.create_publisher(Twist, f'/{ns}/cmd_vel', 10)
st = {'p': None, 'go': False, 'r0': None, 'tb': None, 'off': off0, 'done': False}


def odom(m):
    q = m.pose.pose.orientation
    st['p'] = (m.pose.pose.position.x, m.pose.pose.position.y,
               math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    st['z'] = m.pose.pose.position.z


n.create_subscription(Odometry, f'/{ns}/odom', odom, 10)


def robot():
    try:
        tr = buf.lookup_transform('map', 'base_link', Time()).transform.translation
        return tr.x, tr.y
    except Exception:
        return None


def tick():
    if st['p'] is None:
        return
    now = n.get_clock().now().nanoseconds * 1e-9
    x, y, yaw = st['p']
    out.write(f'{now:.2f},{x:.3f},{y:.3f},{yaw:.3f},{st.get("z", 0.0):.3f}\n'); out.flush()   # 5번째 열: 높이 (바닥 뚫고 빠지는지 확인용)
    r = robot()
    if not st['go']:
        if r is not None:
            if st['r0'] is None:
                st['r0'] = r
            elif math.hypot(r[0] - st['r0'][0], r[1] - st['r0'][1]) > 0.2:
                st['go'] = True; n.get_logger().info('start')
        pub.publish(Twist()); return
    i = int(np.argmin(np.hypot(rl[:, 0] - x, rl[:, 1] - y)))
    # 우리 로봇이 뒤에 얼마나 붙었나 (레이싱 라인 방향으로 뒤쪽 거리, 옆 거리)
    behind, side = 9.0, 0.0
    if r is not None:
        dx, dy = r[0] - x, r[1] - y
        lon = dx * tang[i, 0] + dy * tang[i, 1]
        if lon < 0:
            behind, side = -lon, dx * nrm[i, 0] + dy * nrm[i, 1]
    v = v_cruise
    if mode == 'brake' and not st['done']:
        if st['tb'] is None and behind < 1.0:
            st['tb'] = now; n.get_logger().info('brake')
        if st['tb'] is not None:
            t = now - st['tb']
            v = 0.0 if t < 1.0 else (-0.3 if t < 2.0 else v_cruise)
            if t >= 2.0:
                st['done'] = True
    if mode == 'defend':
        want = off0
        if behind < 1.5 and abs(side) > 0.1:
            want = float(np.clip(side, -0.3, 0.3))     # 우리 쪽 차선으로 옮겨 막기
        st['off'] += float(np.clip(want - st['off'], -0.02, 0.02))   # 초당 0.4 m 정도로 천천히 옮김
    if mode == 'weave':
        st['off'] = off0 + 0.25 * math.sin(2 * math.pi * now / 3.0)
    off = float(np.clip(st['off'], -lim_r[i], lim_l[i]))
    j = (i + (3 if v >= 0 else -3)) % len(rl)
    k = (i + 3) % len(rl)
    tx, ty = rl[j, 0] + nrm[j, 0] * off, rl[j, 1] + nrm[j, 1] * off
    th = math.atan2(rl[k, 1] - rl[i, 1], rl[k, 0] - rl[i, 0])
    dx, dy = tx - x, ty - y
    dn = math.hypot(dx, dy) or 1.0
    vx_w, vy_w = abs(v) * dx / dn, abs(v) * dy / dn
    m = Twist()
    m.linear.x = math.cos(yaw) * vx_w + math.sin(yaw) * vy_w
    m.linear.y = -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w
    m.angular.z = 2.0 * math.atan2(math.sin(th - yaw), math.cos(th - yaw))
    pub.publish(m)


n.create_timer(0.05, tick)
rclpy.spin(n)
