#!/usr/bin/env python3
"""ROS 토픽 없이 raceline_pursuit의 로컬 플래너 + Pure Pursuit를 자전거 모델로 한 바퀴 돌려 본다.
usage: offline_sim.py <world_name> [v_max]"""
import sys, re, math, yaml, numpy as np
sys.path.insert(0, '/home/seehoon/Documents/ws_limo_humble/src/limo_ros2/limo_slam/scripts')
from extract_centerline import read_pgm
import rclpy
from rclpy.parameter import Parameter
import raceline_pursuit_switching_backup as rp
WS = '/home/seehoon/Documents/ws_limo_humble'
world = sys.argv[1]; vmax = float(sys.argv[2]) if len(sys.argv) > 2 else 0.6
M = f'{WS}/src/limo_ros2/limo_slam/maps/roboracer_map'
m = yaml.safe_load(open(M + '.yaml')); res, (ox, oy) = m['resolution'], m['origin'][:2]
w, h, p = read_pgm(M + '.pgm')
occ = (255 - p.astype(float)) / 255 > 0.65
occ = occ[::-1]  # row 0 = bottom
# 장애물 상자를 격자에 그려 넣기
src = open(f'{WS}/src/limo_ros2/limo_car/worlds/roboracer/{world}.world').read()
boxes = []
for mdl in re.findall(r'<model name="[^"]*obstacle[^"]*">.*?</model>', src, re.S):
    pose = [float(v) for v in re.search(r'<pose>([^<]+)</pose>', mdl).group(1).split()]
    sx, sy = [float(v) for v in re.search(r'<size>([^<]+)</size>', mdl).group(1).split()][:2]
    boxes.append((pose[0], pose[1], pose[5], sx, sy))
YY, XX = np.mgrid[0:h, 0:w]
wx, wy = ox + (XX + 0.5) * res, oy + (YY + 0.5) * res
for bx, by, bt, sx, sy in boxes:
    c, s = math.cos(bt), math.sin(bt)
    lx = c * (wx - bx) + s * (wy - by); ly = -s * (wx - bx) + c * (wy - by)
    occ |= (np.abs(lx) <= sx / 2) & (np.abs(ly) <= sy / 2)
def is_occ(x, y):
    cx = ((x - ox) / res).astype(int); cy = ((y - oy) / res).astype(int)
    ok = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
    out = np.ones_like(x, dtype=bool); out[ok] = occ[cy[ok], cx[ok]]
    return out
ang = np.linspace(-2.094, 2.094, 720)
rs = np.arange(0.2, 4.0, 0.02)
def scan(x, y, yaw):
    a = yaw + ang
    px = x + 0.1 * math.cos(yaw) + np.cos(a)[:, None] * rs[None]   # 라이다가 약간 앞
    py = y + 0.1 * math.sin(yaw) + np.sin(a)[:, None] * rs[None]
    hit = is_occ(px.ravel(), py.ravel()).reshape(px.shape)
    first = np.where(hit.any(1), hit.argmax(1), -1)
    k = first >= 0
    r = rs[first[k]]
    return np.column_stack([0.1 + r * np.cos(ang[k]), r * np.sin(ang[k])])   # base_link 기준
rclpy.init()
node = rp.RacelinePursuit.__new__(rp.RacelinePursuit)
rclpy.node.Node.__init__(node, 'offline_test', parameter_overrides=[Parameter('use_sim_time', value=False)])
# __init__ 대신 필요한 것만 설정 (타이머/구독 없이)
P = dict(track='roboracer', csv_path='', wheelbase=0.24, max_steer=0.40, v_max=vmax, v_min=0.25, a_lat_max=0.8,
         a_long_max=0.6, ld_min=0.6, ld_gain=0.6, local_len=3.0, d_max=0.6, d_step=0.1, trans_min=1.2,
         w_offset=1.0, w_change=0.5, w_clear=0.05, half_len=0.16, half_wid=0.11, margin=0.03, v_avoid=0.35,
         recovery_time=1.5, laps=1, dwa_dist=1.6, rejoin_clear=0.5, rejoin_extra=0.8)
for k_, v_ in P.items(): setattr(node, k_, v_)
node.check_dist=2.5; node.trigger_radius=0.35; node.clear_cycles=10; node.clear_count=0; node.avoid_enabled=True
import types
def _dec(self, x, y, yaw):
    vt=float(self.v_ref[self.idx])
    ahead=self._to_base(self._path_ahead(self.check_dist), x, y, yaw); ahead=ahead[ahead[:,0]>-0.1]
    blocked=False
    if len(ahead) and len(self.scan_pts):
        dd=np.min(np.hypot(ahead[:,None,0]-self.scan_pts[None,:,0], ahead[:,None,1]-self.scan_pts[None,:,1]),axis=1); blocked=bool(np.any(dd<self.trigger_radius))
    if blocked: self.clear_count=0; self.avoiding_old=True
    elif getattr(self,'avoiding_old',False):
        self.clear_count+=1
        if self.clear_count>=self.clear_cycles: self.avoiding_old=False
    if getattr(self,'avoiding_old',False):
        r=self._dwa(x,y,yaw,vt)
        if r is None: return None
        return r[1], r[0], 'steer', 0.0
    st,v=self._pure_pursuit(x,y,yaw,vt); return v, st, 'offset', 0.0
node._decide=types.MethodType(_dec,node)
node.csv_path = rp.DEFAULT_CSV
node._load_path()
node.local_pub = node.create_publisher(rp.Path, '/offline_local_plan', 1)
node.idx = None; node.progress = 0.0; node.d_prev = 0.0; node.avoiding = False; node.prev_steer = 0.0
x, y, yaw, v = 0.0, 1.0, 0.0, 0.0
dt, t = 0.05, 0.0
L = 0.24; events = []; min_clear = 9; traj = []
def body_clear(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    gx, gy = np.meshgrid(np.linspace(-0.16, 0.16, 9), np.linspace(-0.11, 0.11, 7))
    px = x + c * gx - s * gy; py = y + s * gx + c * gy
    return not is_occ(px.ravel(), py.ravel()).any()
rev_until = -1; rev_steer = 0
while t < 300:
    node.progress += node._update_index(x, y)
    if node.progress >= node.total_len - 0.3:
        break
    node.scan_pts = scan(x, y, yaw)
    if t < rev_until:
        cmd_v, steer = -0.2, rev_steer
    else:
        dec = node._decide(x, y, yaw)
        if dec is None:
            rev_steer = node._choose_reverse_steer(x, y, yaw) or 0.0
            rev_until = t + 1.5; events.append((round(t, 1), 'REVERSE')); cmd_v, steer = -0.2, rev_steer
        else:
            cmd_v, steer, kind, d_sel = dec
            node.prev_steer = steer
            off = kind == 'steer' or abs(d_sel) > 0.05
            if off and not node.avoiding:
                node.avoiding = True; events.append((round(t, 1), kind + (f' d={d_sel:+.1f}' if kind == 'offset' else '')))
            elif not off and node.avoiding:
                node.avoiding = False; events.append((round(t, 1), 'back d=0'))
    # 1차 지연으로 속도 반영
    v += (cmd_v - v) * min(1.0, dt / 0.2)
    x += v * math.cos(yaw) * dt; y += v * math.sin(yaw) * dt; yaw += v * math.tan(steer) / L * dt
    t += dt; traj.append((t, x, y))
    if not body_clear(x, y, yaw):
        events.append((round(t, 1), f'COLLISION at ({x:.2f},{y:.2f})')); break
print(world, 'v_max', vmax, 'lap time %.1f s' % t, 'progress %.1f/%.1f' % (node.progress, node.total_len))
print('  events:', len(events), 'reverse:', sum(e[1]=='REVERSE' for e in events), 'collision:', [e for e in events if 'COLL' in e[1]])
np.savetxt(f'{WS}/.qtest/offline_{world}.csv', np.array(traj), delimiter=',', fmt='%.3f')
