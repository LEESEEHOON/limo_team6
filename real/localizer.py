#!/usr/bin/env python3
"""[시험용] 주어진 지도(given_map.py 가 만든 maps/q1_grid.npz) 위에서 라이다로 위치를 찾고 따라간다. SLAM 대신.

  - 켜지면: 지도 전체에서 지금 라이다와 가장 잘 맞는 자리·방향을 찾음 (전역 위치 찾기)
            → 비슷하게 맞는 곳이 여러 개면 지도 원점(조교님 매핑 출발점)에 가까운 쪽
  - 첫 '준비'(/team6/ready, start 의 첫 Enter): start 를 아무 데서나 쳤어도 되게 출발 자리에서 다시 전역 찾기
            → 그때 차가 보는 방향으로 글로벌 패스(q1_raceline_real.csv) 주행 방향을 맞춤 (한 번만)
  - 그 뒤: 바퀴 odom 으로 움직임을 예측하고, 라이다를 지도 벽에 맞춰 바로잡음 → TF map→odom 발행
  - 손으로 차를 고쳐 놓을 때: 위치추정은 계속 켜져 있어 따라감 (60 cm 안은 스스로 바로잡음)
  - 출발 전 확인 (start 가 Enter 때 자동으로 보냄): /team6/check → 지금 위치가 라이다와 맞으면 그대로,
        안 맞으면 지도 전체에서 다시 찾기. (직접: /team6/relocalize = 무조건 다시 찾기, RViz 2D Pose Estimate = 그 근처에서)
  - /map (지도), /team6/loc (상태 문자열) 발행 → RViz 에서 지도와 라이다가 겹치는지 보면 됨

방법: 지도 벽까지 거리표(likelihood field)를 만들어 두고, 라이다 점들이 벽에 얼마나 붙는지 점수(0~1)를 매긴다.
      전역: 빈 칸 10 cm × 방향 5° 모든 후보 → 상위 후보를 세밀하게 → 최고점.
      추적: 예측 위치 ±10 cm·±6° → ±2 cm·±1.2° 두 단계 격자 탐색 (correlative scan matching).
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
D_CAP = 0.5


def dist_field(occ, res):
    """벽 칸까지 거리 [m] (D_CAP 에서 자름). scipy 가 있으면 정확히, 없으면 8방향 전파."""
    try:
        from scipy import ndimage
        return np.minimum(ndimage.distance_transform_edt(~occ) * res, D_CAP)
    except ImportError:
        d = np.where(occ, 0.0, D_CAP)
        steps = [(dr, dc, math.hypot(dr, dc) * res) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
        for _ in range(int(D_CAP / res) + 2):
            nd = d.copy()
            for dr, dc, w in steps:
                s = np.full_like(d, D_CAP)
                h, wd = d.shape
                s[max(dr, 0):h + min(dr, 0), max(dc, 0):wd + min(dc, 0)] = \
                    d[max(-dr, 0):h + min(-dr, 0), max(-dc, 0):wd + min(-dc, 0)]
                nd = np.minimum(nd, s + w)
            if np.array_equal(nd, d):
                break
            d = nd
        return np.minimum(d, D_CAP)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """a ∘ b (2D 자세 x, y, θ)"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


class Localizer(Node):
    def __init__(self):
        super().__init__('team6_localizer')
        p = self.declare_parameter
        self.grid_path = p('grid', os.path.join(HERE, 'maps', 'q1_grid.npz')).value
        self.csv_path = p('csv_path', os.path.join(HERE, 'q1_raceline_real.csv')).value
        self.orient = p('orient_path', True).value          # 처음 찾을 때 차 방향으로 경로 방향 맞추기
        self.min_score = p('min_score', 0.45).value          # 이보다 낮으면 '못 맞춤' (예측만 씀)
        self.good_score = p('good_score', 0.55).value        # 전역 찾기 성공 기준
        self.check_score = p('check_score', 0.75).value      # 출발 전 확인: 이보다 낮으면 다시 찾기 (제자리면 보통 0.9 이상)
        self.auto_reloc = p('auto_reloc', 1.5).value         # [12/14] 이만큼[s] 계속 지도와 안 맞으면 저절로 지도 전체에서 다시 찾기 (0 = 끔)
        self.last_auto = 0.0
        self.sigma = p('sigma', 0.05).value
        self.w_xy = p('w_xy', 2.0).value                     # odom 예측에서 10 cm 벗어나면 점수 -0.02
        self.w_th = p('w_th', 2.0).value                     # 5° 벗어나면 -0.015
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        scan_topic = p('scan_topic', '/scan').value
        self.max_range = p('max_range', 12.0).value          # 긴 직선 끝 코너까지 보이게 (8 m 로 자르면 직선 위치를 못 정함)
        self.last_wide = 0.0
        self.t_sum, self.t_n, self.t_log = 0.0, 0, time.time()
        self.n_scan, self.wait_why, self.t_boot, self.search_t0 = 0, '', time.time(), None

        g = np.load(self.grid_path)
        self.occ, self.free = g['occ'].astype(bool), g['free'].astype(bool)
        self.res, self.ox, self.oy = float(g['res']), float(g['ox']), float(g['oy'])
        # [12/15] 지도에 주행 방향이 정해져 있으면(cw/ccw) 경로를 뒤집지 않고, 차가 반대로 놓였으면 알려 준다
        self.fixed_dir = str(g['direction']) if 'direction' in g.files else 'any'
        self.h, self.w = self.occ.shape
        self.dist = dist_field(self.occ, self.res)
        rr_o, cc_o = np.nonzero(self.occ)
        k = np.linspace(0, len(rr_o) - 1, min(len(rr_o), 3000)).astype(int)
        self.occ_xy = np.column_stack([self.ox + (cc_o[k] + 0.5) * self.res, self.oy + (rr_o[k] + 0.5) * self.res])
        self.tables = {}                  # sigma → 칸별 점수표 exp(-d²/2σ²) (매번 exp 를 안 하게, float32)
        # 전역 찾기 후보: 벽에서 12 cm 이상 떨어진 빈 칸 (차가 놓일 수 있는 곳), 10 cm 간격
        st = max(1, int(round(0.10 / self.res)))
        rr, cc = np.nonzero(self.free & (self.dist >= 0.12))
        keep = (rr % st == 0) & (cc % st == 0)
        self.cand_xy = np.column_stack([self.ox + (cc[keep] + 0.5) * self.res, self.oy + (rr[keep] + 0.5) * self.res])
        self.get_logger().info(f'[loc] 지도 {self.w}×{self.h} 칸 ({self.res} m), 전역 찾기 후보 {len(self.cand_xy)}곳 × 72방향')

        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.tfb = TransformBroadcaster(self)
        self.map_odom = None              # 아직 위치 모름 → TF 안 냄
        self.laser = None                 # base_link → 라이다 (x, y, θ)
        self.scan = None                  # 마지막 스캔: (점들 N×2 라이다 기준, 시각)
        self.last_good = 0.0
        self.last_score = 0.0
        self.busy = False
        self.req = 'global'               # 처음엔 전역 찾기
        self.req_prior = (0.0, 0.0, 0.0)  # 동점이면 이쪽 (지도 원점 = 조교님 매핑 출발점)
        self.oriented = False             # 주행 방향(경로 순서)을 정했나 → 첫 '준비'(/team6/ready) 때 출발선 방향으로
        self.start_pose = None
        self.n_found = 0
        self.lock = threading.Lock()

        qos_latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos_latched)
        self.st_pub = self.create_publisher(String, '/team6/loc', 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Empty, '/team6/relocalize', self.on_reloc, 10)
        self.create_subscription(Empty, '/team6/check', self.on_check, 10)
        self.create_subscription(Empty, '/team6/ready', self.on_ready, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        self.create_timer(0.05, self.publish_tf)
        self.create_timer(2.0, self.status)
        self.create_timer(0.2, self.watch)          # [12/14] 상태를 자주 (주행 코드가 위치가 불확실하면 멈춤) + 길 잃으면 자동 재탐색
        self.publish_map()
        self.create_timer(5.0, self.publish_map)   # RViz 를 나중에 켜도 지도가 보이게 (지도가 작아 부담 없음)

    # ------------------------------------------------------------------ 입력
    def on_reloc(self, _msg):
        self.get_logger().info('[loc] 다시 찾기 요청 → 지도 전체에서 찾는 중 (차를 움직이지 마세요)')
        # 동점(대칭)이면 처음 찾은 출발 자리 쪽: 손으로 옮길 땐 보통 출발선에 다시 둔다
        self.req, self.req_prior = 'global', (self.start_pose or (0.0, 0.0, 0.0))

    def on_ready(self, _msg):
        """[12/12] 첫 Enter(준비): start 를 출발선이 아닌 곳에서 쳤을 수 있으니 무조건 지도 전체에서 다시 찾고,
        그때 차가 보는 방향을 주행 방향으로 정한다 (출발선에 놓은 뒤라 정확). 동점이면 지도 원점(조교님 매핑 출발점) 쪽."""
        self.get_logger().info('[loc] 준비: 출발 자리에서 지도 전체로 위치 찾는 중 (차를 움직이지 마세요)')
        self.req, self.req_prior = 'ready', (self.start_pose or (0.0, 0.0, 0.0))

    def on_check(self, _msg):
        """출발 직전 확인: 지금 위치가 라이다와 잘 맞으면 그대로, 아니면(손으로 옮김) 지도 전체에서 다시 찾기"""
        ok = self.map_odom is not None and time.time() - self.last_good < 1.0 and self.last_score >= self.check_score
        if ok:
            if (not self.oriented or self.fixed_dir != 'any') and self.scan is not None:
                self.set_direction(compose(self.map_odom, self.scan[1]))
            self.get_logger().info(f'[loc] 위치 확인: 그대로 (점수 {self.last_score:.2f})')
        else:
            self.get_logger().info(f'[loc] 위치 확인: 지금 위치가 라이다와 안 맞음 (점수 {self.last_score:.2f}) '
                                   '→ 손으로 옮긴 것으로 보고 다시 찾기 (차를 움직이지 마세요)')
            self.req, self.req_prior = 'global', (self.start_pose or (0.0, 0.0, 0.0))

    def on_initialpose(self, m):
        q = m.pose.pose.orientation
        pr = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(q))
        self.get_logger().info(f'[loc] RViz 에서 준 위치 ({pr[0]:.2f}, {pr[1]:.2f}, {math.degrees(pr[2]):.0f}°) 근처에서 찾는 중')
        self.req, self.req_prior = 'near', pr

    def on_scan(self, m):
        self.n_scan += 1
        if self.laser is None:
            try:
                t = self.buf.lookup_transform(self.base_frame, m.header.frame_id, Time())
                self.laser = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
            except Exception:      # noqa: BLE001
                self.wait_why = f'{self.base_frame}→{m.header.frame_id} (라이다 위치) TF 없음 → bringup 확인'
                return
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > max(m.range_min, 0.05)) & (r < min(m.range_max, self.max_range))
        if ok.sum() < 30:
            return
        lx, ly, lth = self.laser
        x, y = r[ok] * np.cos(a[ok] + lth) + lx, r[ok] * np.sin(a[ok] + lth) + ly     # base_link 기준 점
        pts = np.column_stack([x, y])
        ob = self.odom_base(m.header.stamp)
        if ob is None:
            self.wait_why = f'{self.odom_frame}→{self.base_frame} (바퀴 odom) TF 없음 → bringup·EKF 확인 (/odom 나오나?)'
            return
        self.wait_why = ''
        self.scan = (pts, ob)
        if self.busy:
            return
        if self.req is not None:
            req, prior = self.req, self.req_prior
            self.req = None
            self.busy = True
            self.search_t0 = time.time()
            threading.Thread(target=self.relocalize, args=(req, prior, pts, ob), daemon=True).start()
            return
        if self.map_odom is not None:
            self.track(pts, ob)

    def odom_base(self, stamp):
        for when in (Time.from_msg(stamp), Time()):
            try:
                t = self.buf.lookup_transform(self.odom_frame, self.base_frame, when, timeout=Duration(seconds=0.05))
                return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
            except Exception:      # noqa: BLE001
                continue
        return None

    # ------------------------------------------------------------------ 점수
    def score(self, poses, pts, sigma=None):
        """poses P×3, pts N×2 (base_link) → 점수 P (0~1, 라이다 점이 벽에 붙을수록 큼)"""
        sigma = sigma or self.sigma
        tab = self.tables.get(sigma)
        if tab is None:
            tab = np.exp(-0.5 * (self.dist / sigma) ** 2).astype(np.float32)
            tab = np.pad(tab, 1)                          # 테두리 0 → 지도 밖 점은 0점 (범위 검사 대신 clip)
            self.tables[sigma] = tab
        poses = poses.astype(np.float32)
        pts = pts.astype(np.float32)
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        inv = np.float32(1.0 / self.res)
        X = (poses[:, 0:1] - self.ox) * inv + (c * pts[None, :, 0] - s * pts[None, :, 1]) * inv
        Y = (poses[:, 1:2] - self.oy) * inv + (s * pts[None, :, 0] + c * pts[None, :, 1]) * inv
        ci = np.clip(np.floor(X).astype(np.int32) + 1, 0, self.w + 1)
        ri = np.clip(np.floor(Y).astype(np.int32) + 1, 0, self.h + 1)
        return tab[ri, ci].mean(axis=1, dtype=np.float64)

    def search(self, center, pts, span_xy, step_xy, span_th, step_th, sigma=None, prior=None):
        """center 주변 격자 탐색. prior 가 있으면 거기서 멀어질수록 감점
        → 라이다로 구분이 안 되는 방향(긴 직선의 앞뒤, 원형 코너의 회전)은 odom 예측을 따르고,
          구분되는 방향만 라이다로 고친다 (12/09 가짜 차: 감점 없으면 대칭 트랙에서 매 프레임 조금씩 미끄러져 반대편으로)"""
        n = int(round(span_xy / step_xy))
        m = int(round(span_th / step_th))
        dx = np.arange(-n, n + 1) * step_xy
        dth = np.arange(-m, m + 1) * step_th
        X, Y, T = np.meshgrid(center[0] + dx, center[1] + dx, center[2] + dth, indexing='ij')
        poses = np.column_stack([X.ravel(), Y.ravel(), T.ravel()])
        sc = self.score(poses, pts, sigma)
        obj = sc
        if prior is not None:
            d2 = (poses[:, 0] - prior[0]) ** 2 + (poses[:, 1] - prior[1]) ** 2
            obj = sc - self.w_xy * d2 - self.w_th * wrap(poses[:, 2] - prior[2]) ** 2
        k = int(np.argmax(obj))
        return tuple(poses[k]), float(sc[k])

    def refine(self, pose, pts, prior=None):
        pose, _ = self.search(pose, pts, 0.10, 0.025, math.radians(6), math.radians(1.5), prior=prior)
        return self.search(pose, pts, 0.02, 0.005, math.radians(1.2), math.radians(0.3), prior=prior)

    @staticmethod
    def sub(pts, n):
        return pts[::max(1, len(pts) // n)]

    # ------------------------------------------------------------------ 추적
    def track(self, pts, ob):
        t0 = time.perf_counter()
        self._track(pts, ob)
        self.t_sum += time.perf_counter() - t0
        self.t_n += 1

    def _track(self, pts, ob):
        pred = compose(self.map_odom, ob)
        p120 = self.sub(pts, 120)
        pose, sc = self.refine(pred, p120, prior=pred)
        # 잘 안 맞으면 예측 주변을 넓게 (긴 직선에서 odom 이 앞뒤로 밀려 코너에서 어긋난 경우 복구). 0.5 초에 한 번까지
        if sc < self.good_score and time.time() - self.last_wide > 0.5:
            self.last_wide = time.time()
            wide, _ = self.search(pred, self.sub(pts, 60), 0.6, 0.05, math.radians(12), math.radians(2), sigma=0.1)
            wide, sc_w = self.refine(wide, p120)
            if sc_w > sc + 0.1:
                self.get_logger().info(f'[loc] 어긋남 바로잡음: {math.hypot(wide[0] - pose[0], wide[1] - pose[1]) * 100:.0f} cm, '
                                       f'점수 {sc:.2f} → {sc_w:.2f}')
                pose, sc = wide, sc_w
        self.last_score = sc
        if sc >= self.min_score:
            with self.lock:
                self.map_odom = compose(pose, inverse(ob))
            self.last_good = time.time()

    # ------------------------------------------------------------------ 전역 찾기 / 근처 찾기
    def relocalize(self, req, prior, pts, ob):
        try:
            t0 = time.time()
            if req == 'near':
                best, sc = self.search(prior, self.sub(pts, 60), 0.5, 0.05, math.radians(30), math.radians(3), sigma=0.1)
                best, sc = self.refine(best, self.sub(pts, 120))
                alts = []
            else:                                   # 'global', 'ready'
                best, sc, alts = self.global_search(pts, prior)
            dt = time.time() - t0
            if sc < self.good_score:
                self.get_logger().warn(f'[loc] 위치를 확실히 못 찾음 (점수 {sc:.2f} < {self.good_score}, {dt:.1f} s) '
                                       '→ 차를 직선 구간 트랙 가운데에 두고 Enter (출발 전에 다시 확인함). 지도와 다른 트랙/장애물이 많으면 점수가 낮음')
                if self.map_odom is not None and req != 'near':
                    return                      # 예전 위치 유지
            with self.lock:
                self.map_odom = compose(best, inverse(ob))
            self.last_good, self.last_score = time.time(), sc
            self.n_found += 1
            if sc >= self.good_score and ((req == 'ready' and not self.oriented)
                                          or (req in ('ready', 'global') and self.oriented and self.fixed_dir != 'any')):
                self.set_direction(best)             # 로그(위치 찾음)보다 먼저 → start 가 로그를 본 뒤 주행 코드가 새 경로를 읽음
            amb = ' (확실)'
            risky = [a for a in alts if not self.symmetric(best, a)]
            if risky:
                a = risky[0]
                amb = (f' (애매: 비슷하게 맞는 다른 자리 ({a[0]:.2f}, {a[1]:.2f}, {math.degrees(a[2]):.0f}°) '
                       '→ 차를 직선 구간에 진행 방향으로 두고 Enter 하면 다시 확인)')
            elif alts:
                amb = ' (확실 · 트랙이 대칭이라 반대편과 구분은 안 되지만 경로가 똑같이 보여 주행엔 지장 없음)'
            self.get_logger().info(f'[loc] 위치 찾음 #{self.n_found}: x {best[0]:.2f} y {best[1]:.2f} '
                                   f'방향 {math.degrees(best[2]):.0f}° 점수 {sc:.2f} ({dt:.1f} s){amb}')
        finally:
            self.busy = False

    def global_search(self, pts, prior):
        p60 = self.sub(pts, 60)
        ths = np.radians(np.arange(0, 360, 5.0))
        res = []
        for i in range(0, len(self.cand_xy), 400):
            xy = self.cand_xy[i:i + 400]
            poses = np.column_stack([np.repeat(xy, len(ths), axis=0), np.tile(ths, len(xy))])
            res.append(np.column_stack([poses, self.score(poses, p60, sigma=0.1)]))
        allp = np.vstack(res)
        order = np.argsort(-allp[:, 3])
        picks = []
        for k in order:                                          # 서로 떨어진 상위 후보 (30 cm 또는 30°)
            x, y, th, _ = allp[k]
            if all(math.hypot(x - q[0], y - q[1]) > 0.3 or abs(wrap(th - q[2])) > math.radians(30) for q in picks):
                picks.append((x, y, th))
                if len(picks) >= 40:
                    break
        ref = []
        p120 = self.sub(pts, 120)
        for q in picks:
            pose, sc = self.refine(q, p120)
            ref.append((pose[0], pose[1], pose[2], sc))
        # [12/15] 마지막 고르기는 '보이는 거리' 로 다시 채점: 벽에 붙는 점수만 보면, 네모나고 폭이 일정한 트랙에서
        #   콘·상대 차에 맞은 점 때문에 정답이 깎여 비슷하게 생긴 다른 코너가 이기는 일이 있었다 (가짜 트랙에서 출발 자리 37% 틀림)
        full = self.sub(pts, 300)
        tan = self.path_dirs()
        ray = {}
        for r in ref:
            v = self.ray_score(r[:3], full)
            if tan is not None:                                  # 주행 방향(시계방향)을 보고 있는 자리를 조금 선호
                k = int(np.argmin(np.hypot(tan[0][:, 0] - r[0], tan[0][:, 1] - r[1])))
                v += 0.02 if math.cos(tan[1][k] - r[2]) > 0.5 else 0.0
            ray[r] = v
        ref.sort(key=lambda r: -ray[r])
        top = ray[ref[0]]
        # 사실상 같은 점수가 여러 곳이면 (대칭 트랙) prior 에 가까운 쪽. 대칭이면 어느 쪽이든 경로가 똑같이 보여 주행엔 지장 없음
        near_eq = [r for r in ref if ray[r] >= top - 0.004]
        best = min(near_eq, key=lambda r: math.hypot(r[0] - prior[0], r[1] - prior[1]) + 0.3 * abs(wrap(r[2] - prior[2])))
        alts = [r for r in ref if r is not best and ray[r] >= top - 0.012
                and (math.hypot(r[0] - best[0], r[1] - best[1]) > 0.3 or abs(wrap(r[2] - best[2])) > math.radians(30))]
        return best[:3], best[3], alts

    def path_dirs(self):
        """주행 방향이 정해져 있을 때(cw/ccw) 글로벌 패스의 (점, 방향). 아니면 None"""
        if self.fixed_dir == 'any' or not os.path.exists(self.csv_path):
            return None
        xy = np.loadtxt(self.csv_path, delimiter=',', ndmin=2)[:, :2]
        t = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
        return xy, np.arctan2(t[:, 1], t[:, 0])

    def ray_score(self, pose, pts):
        """[12/15] 이 자리라면 라이다가 실제처럼 보였을까. 점마다: 지도 벽까지 거리와 맞음 1 / 더 짧음(콘·상대 차가 가림) 0.6 /
        더 김(벽을 뚫고 봐야 함 = 있을 수 없음) -1. 벽에 스치는 점은 거리가 크게 달라도 끝점이 벽에 붙으면 맞음으로 본다."""
        lx, ly = self.laser[:2]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x0, y0 = pose[0] + c * lx - s * ly, pose[1] + s * lx + c * ly
        X, Y = pose[0] + c * pts[:, 0] - s * pts[:, 1], pose[1] + s * pts[:, 0] + c * pts[:, 1]
        r = np.hypot(X - x0, Y - y0)
        ux, uy = (X - x0) / np.maximum(r, 1e-6), (Y - y0) / np.maximum(r, 1e-6)

        def wall_d(x, y):
            ci = ((x - self.ox) / self.res).astype(int)
            ri = ((y - self.oy) / self.res).astype(int)
            ok = (ci >= 0) & (ci < self.w) & (ri >= 0) & (ri < self.h)
            d = np.full(len(x), D_CAP)
            d[ok] = self.dist[ri[ok], ci[ok]]
            return d
        e = np.zeros(len(r))                                     # 이 자리에서 각 빛이 지도 벽에 닿는 거리
        live = np.ones(len(r), dtype=bool)
        for _ in range(80):
            d = wall_d(x0 + ux * e, y0 + uy * e)
            live &= (d > 0.5 * self.res) & (e < r + 0.5)
            if not live.any():
                break
            e = np.where(live, e + np.maximum(0.9 * d, 0.5 * self.res), e)
        on_wall = np.exp(-0.5 * (wall_d(X, Y) / 0.07) ** 2)
        val = np.where(r > e + 0.20, -1.0, np.where(r < e - 0.20, 0.6, 0.0) + 0.0)
        near = np.abs(r - e) <= 0.20
        val = np.where(near, on_wall, val)
        val = np.where(~near & (r < e) & (on_wall > 0.6), on_wall, val)      # 짧지만 끝점이 벽 = 스치는 점
        return float(val.mean())

    def symmetric(self, a, b):
        """a 대신 b 라고 착각해도 괜찮은가 = 지도 전체를 (a→b) 만큼 옮겨도 벽이 그대로 겹치는가 (대칭 트랙).
        b 는 덜 다듬어진 후보일 수 있어 (12/12: 반대편인데 9°·12 cm 어긋남) ±10°·±20 cm 안에서 가장 잘 겹치는 경우로 본다."""
        best = 0.0
        for dth in np.radians(np.arange(-10, 11, 2)):
            for dx in (-0.2, -0.1, 0.0, 0.1, 0.2):
                for dy in (-0.2, -0.1, 0.0, 0.1, 0.2):
                    T = compose((b[0] + dx, b[1] + dy, b[2] + dth), inverse(a))
                    c, s_ = math.cos(T[2]), math.sin(T[2])
                    X = T[0] + c * self.occ_xy[:, 0] - s_ * self.occ_xy[:, 1]
                    Y = T[1] + s_ * self.occ_xy[:, 0] + c * self.occ_xy[:, 1]
                    ci = ((X - self.ox) / self.res).astype(int)
                    ri = ((Y - self.oy) / self.res).astype(int)
                    ok = (ci >= 0) & (ci < self.w) & (ri >= 0) & (ri < self.h)
                    d = np.full(len(X), D_CAP)
                    d[ok] = self.dist[ri[ok], ci[ok]]
                    best = max(best, float(np.mean(d < 0.1)))
                    if best > 0.95:
                        return True
        return False

    def set_direction(self, pose):
        self.start_pose = pose
        self.oriented = True
        if self.orient:
            self.orient_path(pose)

    def orient_path(self, pose):
        """차가 보는 방향과 글로벌 패스 방향이 반대면 경로 순서를 뒤집어 저장 (주행 방향 = 차가 처음 놓인 방향)"""
        if not os.path.exists(self.csv_path):
            return
        data = np.loadtxt(self.csv_path, delimiter=',', ndmin=2)
        xy = data[:, :2]
        k = int(np.argmin(np.hypot(xy[:, 0] - pose[0], xy[:, 1] - pose[1])))
        t = xy[(k + 1) % len(xy)] - xy[k - 1]
        dot = math.cos(pose[2]) * t[0] + math.sin(pose[2]) * t[1]
        if dot < 0 and self.fixed_dir != 'any':
            self.get_logger().warn('[loc] 차가 경로 반대 방향을 보고 있음 → '
                                   f'이 경기는 {"시계" if self.fixed_dir == "cw" else "반시계"}방향! 차를 180도 돌려 놓으세요')
        elif dot < 0:
            np.savetxt(self.csv_path, data[::-1], fmt='%.4f', delimiter=',')
            self.get_logger().info('[loc] 차가 경로 반대 방향을 보고 있음 → 글로벌 패스 방향을 차 방향으로 뒤집어 저장')
        else:
            self.get_logger().info('[loc] 글로벌 패스 방향 = 차 방향 (그대로)')

    # ------------------------------------------------------------------ 출력
    def publish_tf(self):
        if self.map_odom is None:
            return
        with self.lock:
            x, y, th = self.map_odom
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + Duration(seconds=0.1)).to_msg()
        t.header.frame_id, t.child_frame_id = 'map', self.odom_frame
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        self.tfb.sendTransform(t)

    def status(self):
        # [12/12] 처음 위치를 찾기 전엔 무엇을 기다리는지 알림 (리모에서 '위치추정 켜는 중' 이 오래 걸릴 때 원인 보기)
        if self.map_odom is None:
            el = time.time() - self.t_boot
            if self.busy and self.search_t0:
                self.get_logger().info(f'[loc] 대기: 지도 전체에서 위치 계산 중 ({time.time() - self.search_t0:.0f} s째, 리모 CPU 가 느리면 오래 걸림)')
            elif self.n_scan == 0:
                self.get_logger().warn(f'[loc] 대기: 라이다(/scan) 가 안 들어옴 ({el:.0f} s째) → 라이다가 도는지, bringup 이 켜졌는지')
            elif self.wait_why:
                self.get_logger().warn(f'[loc] 대기: {self.wait_why} ({el:.0f} s째)')
        if self.t_n and time.time() - self.t_log > 10.0:
            ms = 1000 * self.t_sum / self.t_n
            self.get_logger().info(f'[loc] 스캔 처리 평균 {ms:.0f} ms ({self.t_n}회, 점수 {self.last_score:.2f})'
                                   + (' → 느림: 라이다 주기보다 길어 위치가 늦게 따라옴' if ms > 80 else ''))
            self.t_sum, self.t_n, self.t_log = 0.0, 0, time.time()
        if self.map_odom is not None:
            lost = time.time() - self.last_good
            if lost > 3.0 and not self.busy:
                self.get_logger().warn(f'[loc] {lost:.0f}초째 라이다가 지도와 잘 안 맞음 (점수 {self.last_score:.2f}) '
                                       '→ 멈추고 차를 트랙 가운데에 두고 Enter (출발 전에 다시 확인함)')

    def state(self):
        if self.map_odom is None:
            return 'searching' if self.busy else 'waiting'
        if self.busy or self.req is not None:
            return 'searching'
        lost = time.time() - self.last_good
        return f'ok {self.last_score:.2f}' if lost < 1.0 else f'weak {self.last_score:.2f} {lost:.0f}s'

    def watch(self):
        """[12/14] 손으로 멀리 옮기거나 미끄러져 추적이 놓치면(±0.6 m 넓은 찾기로도 안 맞음) 예전엔 경고만 하고
        틀린 위치를 계속 냈다 → 주행 코드가 벽을 장애물로 보고 후진·제자리 회전·역주행.
        이제 auto_reloc 초 넘게 안 맞으면 지도 전체에서 다시 찾는다 (동점이면 지금 위치 근처). 그동안 상태 'searching' → 주행은 정지."""
        if (self.auto_reloc > 0 and self.map_odom is not None and not self.busy and self.req is None
                and self.scan is not None and time.time() - self.last_good > self.auto_reloc
                and time.time() - self.last_auto > 3.0):
            self.last_auto = time.time()
            with self.lock:
                prior = compose(self.map_odom, self.scan[1])
            self.get_logger().warn(f'[loc] {time.time() - self.last_good:.1f}초째 지도와 안 맞음 (점수 {self.last_score:.2f}) '
                                   '→ 길 잃음: 지도 전체에서 다시 찾는 중 (그동안 주행 정지)')
            self.req, self.req_prior = 'global', prior
        self.st_pub.publish(String(data=self.state()))

    def publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.res
        m.info.width, m.info.height = self.w, self.h
        m.info.origin.position.x, m.info.origin.position.y = self.ox, self.oy
        m.info.origin.orientation.w = 1.0
        d = np.full(self.occ.shape, -1, np.int8)
        d[self.free] = 0
        d[self.occ] = 100
        m.data = d.ravel().tolist()
        self.map_pub.publish(m)


def main():
    rclpy.init()
    n = Localizer()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
