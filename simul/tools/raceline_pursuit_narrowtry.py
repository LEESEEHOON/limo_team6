#!/usr/bin/env python3
"""레이싱 라인 추종 + 라이다 기반 장애물 회피 노드 (LIMO Ackermann) — 계층형 구조.

구조 (계층형: 글로벌 → 로컬 → 추종, 세 단계가 매 주기 함께 동작)
  - Global path : Raceline-Optimization으로 미리 계산한 CSV. 출발 전에 한 번 읽어 주행 내내 유지.
  - Local path  : 장애물 유무와 상관없이 매 주기(20 Hz) 생성.
                  global path 앞 구간을 기준선으로, 좌우 오프셋 d 후보 경로들을 만들고
                  라이다 점과 차체 사각형으로 충돌 검사 → 비용 최소 경로 선택.
                  장애물이 없으면 d = 0 → local path = global path.
  - 추종        : 차는 항상 local path만 Pure Pursuit로 추종.
  - 보조 후보    : 끝까지 안전한 오프셋 경로가 없을 때(코너 안 장애물, 좁은 틈)는 같은 로컬 플래너 안에서
                  S자 조향 궤적 후보(목표는 막힌 구간 뒤 raceline 위의 점)를 쓴다.
  - 예외        : 모든 후보가 막혔을 때만 후진 복구.

출력
  /cmd_vel    (Twist: linear.x=속도, angular.z=yaw rate) → 조교님 ackermann_twist_adapter가 조향각으로 변환
  /plan       (Path) RViz 표시용 global path
  /local_plan (Path) RViz 표시용 local path (항상 발행)

설계 메모
  - 단일 스레드 executor + 논블로킹 TF 조회(timeout 0)로 교착 상태를 원천 차단.
  - 가장 가까운 경로점은 직전 위치 주변(window)만 검색 → 트랙 반대편 점으로 튀지 않는다.
  - 한 바퀴(경로 전체 길이) 진행하면 정지하고 랩타임을 출력한다.
  - 이전(전환형) 버전은 raceline_pursuit_switching_backup.py에 보관.

사용법
  python3 raceline_pursuit.py                       (use_sim_time=true, v_max=1.0 기본)
  python3 raceline_pursuit.py --ros-args -p v_max:=0.8   (속도 낮출 때만)
  python3 raceline_pursuit.py --ros-args -p track:=q1    (Q1: 새 트랙 레이싱 라인)
"""
import math
import csv

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

DEFAULT_CSV = ('/home/seehoon/Documents/ws_limo_humble/src/limo_ros2/limo_slam/raceline_tool/'
               'Raceline-Optimization/outputs/roboracer/traj_race_cl_limo.csv')
Q1_CSV = '/home/seehoon/Documents/ws_limo_humble/src/limo_ros2/limo_slam/raceline_tool/q1_raceline.csv'


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class RacelinePursuit(Node):
    def __init__(self):
        # 시뮬레이션 시계를 기본으로 사용 (명령줄에서 use_sim_time을 안 줘도 되게)
        super().__init__('raceline_pursuit',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        p = self.declare_parameter
        # 경로 / 차량
        # track: roboracer(기본, Q2용 저장 트랙) | q1(q1_build_raceline.py가 만든 새 트랙)
        self.track = p('track', 'roboracer').value
        self.csv_path = p('csv_path', '').value or (Q1_CSV if self.track == 'q1' else DEFAULT_CSV)
        self.wheelbase = p('wheelbase', 0.24).value
        self.max_steer = p('max_steer', 0.40).value        # 실제 한계 0.42보다 살짝 안쪽
        # 속도
        self.v_max = p('v_max', 1.0).value                 # 직선 최고 속도 (시뮬 상한 1.0 m/s)
        self.v_min = p('v_min', 0.25).value
        self.a_lat_max = p('a_lat_max', 0.8).value         # 코너 감속 기준 횡가속도 [m/s^2]
        self.a_long_max = p('a_long_max', 0.6).value       # 가감속 한계 (속도 프로파일 평활화)
        # Pure Pursuit
        self.ld_min = p('lookahead_min', 0.6).value
        self.ld_gain = p('lookahead_gain', 0.6).value      # Ld = ld_min + gain * v
        self.ld_narrow = p('lookahead_narrow', 0.35).value # 좁은 곳(여유 0.3 m 미만)에서 줄일 수 있는 최소 Ld
        # 로컬 플래너 (항상 동작)
        self.local_len = p('local_length', 3.0).value           # local path 길이 [m]
        self.d_max = p('offset_max', 1.0).value                 # 좌우 오프셋 후보 범위 [m]
        self.d_step = p('offset_step', 0.05).value              # 오프셋 간격 [m] (좁은 틈 한가운데를 지날 수 있게)
        self.trans_min = p('transition_min', 1.2).value         # 오프셋 바꾸는 최소 거리 [m]
        self.w_offset = p('w_offset', 1.0).value                # 비용: raceline에서 벗어난 정도
        self.w_change = p('w_change', 0.5).value                # 비용: 직전 선택과의 차이 (흔들림 억제)
        self.w_clear = p('w_clear', 0.6).value                  # 비용: 장애물과 가까움
        self.clear_pref = p('clear_pref', 0.15).value           # 이 여유보다 가까우면 비용이 붙는다 [m]
        # 차체 사각형 (base_link = 앞뒤 바퀴 정중앙). LIMO 길이 ~0.32 m, 폭 ~0.213 m
        self.half_len = p('half_length', 0.16).value
        self.half_wid = p('half_width', 0.11).value
        self.margin = p('safety_margin', 0.03).value            # 사각형 바깥 여유
        self.v_obstacle = p('v_obstacle', 0.8).value            # 레이싱 라인 위에 장애물이 보이면 이 속도 이하로
        self.v_avoid = p('v_avoid', 0.6).value                  # 장애물 바로 옆(여유 작음)을 지날 때 최고 속도
        self.dwa_dist = p('dwa_dist', 1.6).value                # 보조 후보(조향 궤적) 예측 거리 [m]
        self.rejoin_clear = p('rejoin_clear', 0.5).value        # 복귀점: 장애물에서 이만큼 떨어진 경로점
        self.rejoin_extra = p('rejoin_extra', 0.8).value        # 그 점에서 경로를 따라 더 앞으로
        self.recovery_time = p('recovery_time', 1.5).value      # 막혔을 때 후진 시간 [s]
        # 기타
        self.laps = p('laps', 1).value                     # 0이면 무한 반복
        self.finish_extra = p('finish_extra', 0.45).value  # 출발선을 차 중심이 지난 뒤 더 갈 거리 (뒷바퀴까지 통과)
        self.rate = p('control_rate', 20.0).value

        self._load_path()

        qos_latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', qos_latched)
        self.local_pub = self.create_publisher(Path, '/local_plan', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.scan_pts = None          # base_link 기준 라이다 점 (N,2)
        self.idx = None               # 현재 경로 진행 인덱스
        self.progress = 0.0           # 누적 진행 거리 [m]
        self.start_time = None
        self.finished = False
        self.d_prev = 0.0             # 직전에 고른 목표 오프셋
        self.avoiding = False         # 로그용: 오프셋 ≠ 0 상태인가
        self.prev_steer = 0.0
        self.recovery_until = None    # 후진 복구 종료 시각
        self.recovery_steer = 0.0     # 후진할 때 조향 (앞머리를 빠져나갈 쪽으로 돌림)
        self.stuck_ref = None         # (시각, x, y): 전진 명령인데 안 움직이는지 감시
        self.cross_time = None        # 차 중심이 출발선을 다시 지난 시각
        self.raceline_blocked = False # 레이싱 라인(d=0) 후보가 막혔나 (장애물 접근 감속용)

        self.create_timer(1.0 / self.rate, self._control)
        self.create_timer(1.0, self._publish_plan)
        self.get_logger().info(
            f'경로 {self.n}점, 길이 {self.total_len:.1f} m, v_max {self.v_max} m/s, '
            f'로컬 플래너 상시 동작 (오프셋 ±{self.d_max} m)')

    # ------------------------------------------------------------------ 경로
    def _load_path(self):
        pts = []
        with open(self.csv_path) as f:
            for row in csv.reader(f):
                if not row or row[0].strip().startswith('#'):
                    continue
                pts.append((float(row[0]), float(row[1])))
        xy = np.array(pts)
        if np.hypot(*(xy[0] - xy[-1])) < 1e-3:   # 마지막 점이 시작점과 같으면 제거 (루프로 다룸)
            xy = xy[:-1]
        self.xy = xy
        self.n = len(xy)
        seg = np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T)
        self.seg = seg                                    # i → i+1 거리
        self.total_len = float(seg.sum())
        self.s_cum = np.concatenate([[0.0], np.cumsum(seg)])   # 루프 보간용 누적 거리 (n+1개)

        # 곡률 (세 점 외접원)
        k = np.zeros(self.n)
        for i in range(self.n):
            a, b, c = xy[i - 1], xy[i], xy[(i + 1) % self.n]
            ab, bc, ac = np.hypot(*(b - a)), np.hypot(*(c - b)), np.hypot(*(c - a))
            cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            k[i] = 2 * abs(cross) / (ab * bc * ac) if ab * bc * ac > 1e-9 else 0.0
        self.kappa = k

        # 속도 프로파일: 횡가속도 한계 → 앞/뒤로 가감속 한계 평활화 (루프라 두 바퀴 돌림)
        v = np.minimum(self.v_max, np.sqrt(self.a_lat_max / np.maximum(k, 1e-6)))
        v = np.maximum(v, self.v_min)
        for _ in range(2):
            for i in range(self.n):        # 가속 한계 (앞으로)
                j = (i + 1) % self.n
                v[j] = min(v[j], math.sqrt(v[i] ** 2 + 2 * self.a_long_max * seg[i]))
            for i in range(self.n - 1, -1, -1):  # 감속 한계 (뒤로)
                j = (i + 1) % self.n
                v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2 * self.a_long_max * seg[i]))
        self.v_ref = v

    def _publish_plan(self):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in np.vstack([self.xy, self.xy[:1]]):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.plan_pub.publish(msg)

    # ------------------------------------------------------------------ 센서
    def _lookup(self, target, source):
        """논블로킹 TF 조회. 없으면 None."""
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time(), timeout=Duration(seconds=0.0))
        except Exception:
            return None
        tr = t.transform.translation
        return tr.x, tr.y, yaw_from_quat(t.transform.rotation)

    def _on_scan(self, msg: LaserScan):
        tf = self._lookup('base_link', msg.header.frame_id)
        if tf is None:
            return
        r = np.asarray(msg.ranges, dtype=float)
        ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 4.0))
        r, ang = r[ok], ang[ok]
        lx, ly = r * np.cos(ang), r * np.sin(ang)
        ox, oy, oyaw = tf
        c, s = math.cos(oyaw), math.sin(oyaw)
        self.scan_pts = np.column_stack([ox + c * lx - s * ly, oy + s * lx + c * ly])

    # ------------------------------------------------------------------ 경로 진행
    def _update_index(self, x, y):
        if self.idx is None:      # 처음엔 전체에서 검색
            self.idx = int(np.argmin(np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)))
            return 0.0
        ids = (self.idx + np.arange(-5, 40)) % self.n   # 직전 위치 주변만 검색
        d = np.hypot(self.xy[ids, 0] - x, self.xy[ids, 1] - y)
        new = int(ids[int(np.argmin(d))])
        step = (new - self.idx) % self.n
        if step > self.n // 2:    # 뒤로 간 경우 (거의 없음)
            step = 0
            new = self.idx
        advanced = float(sum(self.seg[(self.idx + i) % self.n] for i in range(step)))
        self.idx = new
        return advanced

    def _point_ahead(self, dist):
        """현재 인덱스에서 경로를 따라 dist[m] 앞의 점과 인덱스."""
        i, acc = self.idx, 0.0
        while acc < dist:
            acc += self.seg[i]
            i = (i + 1) % self.n
        return self.xy[i], i

    def _reference(self, x, y, length, ds=0.1):
        """global path에서 로봇 위치에 해당하는 지점부터 length[m]를 ds 간격으로 다시 뽑은 기준선.
        반환: 점(M,2), 단위 접선(M,2), 왼쪽 법선(M,2), 로봇의 현재 횡오프셋 d0 (왼쪽 +)."""
        # 현재 인덱스 구간 위로 로봇을 투영해서 시작 거리 s0를 정한다
        i, j = self.idx, (self.idx + 1) % self.n
        a, b = self.xy[i], self.xy[j]
        t_vec = b - a
        seg = max(float(np.hypot(*t_vec)), 1e-6)
        u = float(np.dot([x - a[0], y - a[1]], t_vec)) / seg
        s0 = self.s_cum[i] + min(max(u, -seg), 2 * seg)
        s = (s0 + np.arange(0.0, length + 1e-6, ds)) % self.total_len
        loop = np.vstack([self.xy, self.xy[:1]])
        px = np.interp(s, self.s_cum, loop[:, 0])
        py = np.interp(s, self.s_cum, loop[:, 1])
        ref = np.column_stack([px, py])
        tang = np.gradient(ref, axis=0)
        tang /= np.maximum(np.hypot(tang[:, 0], tang[:, 1]), 1e-9)[:, None]
        nrm = np.column_stack([-tang[:, 1], tang[:, 0]])
        d0 = float(np.dot([x - ref[0, 0], y - ref[0, 1]], nrm[0]))
        return ref, tang, nrm, d0

    # ------------------------------------------------------------------ 제어
    def _control(self):
        if self.finished:
            return
        pose = self._lookup('map', 'base_link')
        if pose is None:
            self.get_logger().info('map→base_link TF 대기 중...', throttle_duration_sec=2.0)
            return
        x, y, yaw = pose
        self.progress += self._update_index(x, y)
        if self.start_time is None:
            self.start_time = self.get_clock().now()
            self.get_logger().info(f'출발! 시작 인덱스 {self.idx}')

        if self.laps > 0 and self.progress >= self.laps * self.total_len:
            if self.cross_time is None:      # 차 중심(base_link)이 출발선을 지난 순간
                self.cross_time = self.get_clock().now()
            if self.progress >= self.laps * self.total_len + self.finish_extra:
                self._finish()               # 차 전체(뒷바퀴까지)가 출발선을 넘어감
                return

        v_target = float(self.v_ref[self.idx])

        # 후진 복구 중이면 그대로 후진
        if self.recovery_until is not None:
            if self.get_clock().now() < self.recovery_until:
                if self._reverse_clear(self.recovery_steer):
                    self._send(-0.2, self.recovery_steer)
                else:                                   # 뒤도 막힘 → 후진 중단
                    self.recovery_until = None
                    self._send(0.0, 0.0)
                return
            self.recovery_until = None
            self.get_logger().info('후진 복구 끝 → 로컬 경로 다시 생성')

        dec = self._decide(x, y, yaw)
        # 끼임 감시: 전진 명령을 내는데 2.5초 동안 5 cm도 못 움직였으면 막힌 것으로 본다
        now = self.get_clock().now()
        if self.stuck_ref is None or math.hypot(x - self.stuck_ref[1], y - self.stuck_ref[2]) > 0.05:
            self.stuck_ref = (now, x, y)
        elif dec is not None and (now - self.stuck_ref[0]) > Duration(seconds=2.5):
            self.get_logger().warn('전진 명령인데 움직이지 않음 (장애물에 걸림)')
            self.stuck_ref = (now, x, y)
            dec = None
        if dec is None:   # 모든 후보가 막힘 → 방향 틀며 후진
            self.recovery_steer = self._choose_reverse_steer(x, y, yaw)
            if self.recovery_steer is None:
                self.get_logger().warn('앞뒤 모두 막힘 → 정지 대기', throttle_duration_sec=1.0)
                self._send(0.0, 0.0)
                return
            self.get_logger().warn(f'로컬 경로 없음 → 후진 복구 (조향 {self.recovery_steer:+.2f})')
            self.recovery_until = self.get_clock().now() + Duration(seconds=self.recovery_time)
            self._send(-0.2, self.recovery_steer)
            return
        v, steer, kind, d_sel = dec

        # 로그: local path가 raceline에서 벗어나고 돌아올 때만 알림 (모드 전환이 아니라 local path 모양 변화)
        off = kind == 'steer' or abs(d_sel) > 0.05
        if off and not self.avoiding:
            self.avoiding = True
            how = '조향 궤적 후보' if kind == 'steer' else f'오프셋 d={d_sel:+.1f} m'
            self.get_logger().warn(f'장애물 → local path가 raceline에서 비켜감 ({how})')
        elif not off and self.avoiding:
            self.avoiding = False
            self.get_logger().info('장애물 통과 → local path = raceline (d=0)')
        self.prev_steer = steer
        self._send(v, steer)

    def _decide(self, x, y, yaw):
        """로컬 플래너 → 추종. 반환 (v, steer, 종류, d) 또는 None(모든 후보 막힘).
        종류 'offset': raceline 오프셋 경로를 Pure Pursuit로 추종 / 'steer': 보조 조향 궤적을 그대로 따름."""
        v_target = float(self.v_ref[self.idx])
        res = self._local_plan(x, y, yaw)
        if res is None:
            return None
        kind, a, d_sel, clear = res
        self.last_clear = clear
        # 레이싱 라인 위에 장애물이 보이거나 비켜가는 중이면 v_obstacle 이하로 (직선·빈 구간은 v_max까지)
        if kind == 'steer' or self.raceline_blocked or abs(d_sel) > 0.05:
            v_target = min(v_target, self.v_obstacle)
        # 장애물 바로 옆(차 앞 여유가 clear_pref 미만)이거나 보조 조향 궤적으로 빠져나갈 때는 더 감속
        if kind == 'steer' or clear < self.clear_pref:
            scale = min(1.0, max(0.0, (clear - self.margin) / (self.clear_pref - self.margin)))
            v_target = max(self.v_min, min(v_target, self.v_avoid) * (0.6 + 0.4 * scale))
        if kind == 'steer':
            steer = a
            v = max(self.v_min, v_target * (1.0 - 0.3 * abs(steer) / self.max_steer))
        else:
            # 좁은 곳(앞 1.2 m 여유가 작음)에서는 앞을 보는 거리를 줄여 경로를 바짝 따라간다
            ld_scale = min(1.0, max(0.0, clear / 0.3))
            steer, v = self._pure_pursuit(a, x, y, yaw, v_target, ld_scale)
        return v, steer, kind, d_sel

    def _local_plan(self, x, y, yaw):
        """로컬 경로 생성 (매 주기). 반환 ('offset', 경로(M,2), d, 앞 1.2 m 여유) / ('steer', 조향, 0, 여유) / None.
        1순위 후보: raceline 오프셋 경로. d(s)는 현재 횡오프셋 d0에서 목표 d_t까지 부드럽게(smoothstep) 옮긴 뒤 유지.
        1순위가 전부 막히면 비켰다가 다시 d=0으로 돌아오는 오프셋 경로, 그것도 없으면
        조향 궤적 후보(복귀 목표는 raceline 위)를 쓴다."""
        obs = self.scan_pts if self.scan_pts is not None else np.empty((0, 2))
        if len(obs):        # base_link → map, 가까운 점만
            obs = obs[np.hypot(obs[:, 0], obs[:, 1]) < self.local_len + 0.8]
            if len(obs) > 300:
                obs = obs[::int(math.ceil(len(obs) / 300))]
            c, s = math.cos(yaw), math.sin(yaw)
            obs = np.column_stack([x + c * obs[:, 0] - s * obs[:, 1], y + s * obs[:, 0] + c * obs[:, 1]])

        targets = np.round(np.arange(-self.d_max, self.d_max + 1e-6, self.d_step), 3)
        ref, tang, nrm, d0 = self._reference(x, y, self.local_len)
        sl = np.arange(len(ref)) * 0.1

        def smooth(u):
            u = np.clip(u, 0.0, 1.0)
            return 3 * u ** 2 - 2 * u ** 3

        def evaluate(d, d_t):
            """오프셋 모양 d(s) 하나를 충돌 검사하고 (비용, 경로, d_t, 앞 1.2 m 여유) 또는 None."""
            path = ref + nrm * d[:, None]
            g = np.gradient(path, axis=0)
            heading = np.arctan2(g[:, 1], g[:, 0])         # 경로 자체의 진행 방향 (옆으로 옮길 때 기울어짐 반영)
            if len(obs):
                cl = self._box_clearance(path[:, 0], path[:, 1], heading, obs, per_pose=True)
                if np.any(cl < self.margin):               # 어디선가 막힘 → 이 후보는 못 씀
                    return None
                clear = float(cl.min())                    # 경로 전체 최소 여유 (비용용)
                near = float(cl[sl < 1.2].min())           # 차 바로 앞 1.2 m 여유 (속도용)
            else:
                clear = near = 5.0
            cost = (self.w_offset * abs(d_t) + self.w_change * abs(d_t - self.d_prev)
                    + self.w_clear * max(0.0, self.clear_pref - clear) / self.clear_pref)
            return cost, path, float(d_t), near

        # 후보 1: d0 → d_t로 옮긴 뒤 유지 (옮기는 양이 클수록 길게: smoothstep 최대 곡률 6·Δd/T² ≤ 1.5)
        best = None
        for d_t in targets:
            trans = max(self.trans_min, math.sqrt(4.0 * abs(d_t - d0)))
            res = evaluate(d0 + (d_t - d0) * smooth(sl / trans), d_t)
            if d_t == 0.0:
                self.raceline_blocked = res is None
            if res is not None and (best is None or res[0] < best[0]):
                best = res
        # 후보 2 (후보 1이 전부 막혔을 때만): d_t로 비켰다가 장애물을 지나면 다시 레이싱 라인(d=0)으로 복귀
        #   → 커브 출구의 장애물처럼 비킨 채 계속 가면 벽에 막히는 경우
        if best is None:
            for d_t in targets:
                if d_t == 0.0:
                    continue
                t_out = max(self.trans_min, math.sqrt(4.0 * abs(d_t - d0)))
                t_back = max(self.trans_min, math.sqrt(4.0 * abs(d_t)))
                for hold in (0.3, 0.8, 1.5):
                    s_back = t_out + hold
                    d = d0 + (d_t - d0) * smooth(sl / t_out) - d_t * smooth((sl - s_back) / t_back)
                    res = evaluate(d, d_t)
                    if res is not None and (best is None or res[0] < best[0]):
                        best = res
        if best is None:
            # 끝까지 안전한 오프셋이 없음(코너 안 장애물, 좁은 틈 등) → 보조 후보: 조향 궤적
            res = self._steer_candidates(x, y, yaw)
            if res is None:
                return None
            steer, traj, clear = res
            self.d_prev = 0.0
            self._publish_local(traj)
            return 'steer', steer, 0.0, clear
        _, path, d_sel, near = best
        self.d_prev = d_sel
        self._publish_local(path)
        return 'offset', path, d_sel, near

    def _steer_candidates(self, x, y, yaw):
        """보조 후보: 조향 11×11 S자 궤적을 차체 사각형으로 충돌 검사하고, 막힌 raceline 구간 뒤의
        복귀 목표에 가장 잘 가는 궤적을 고른다. 반환 (첫 조향, 궤적(map 좌표), 여유) 또는 None."""
        obs = self.scan_pts if self.scan_pts is not None else np.empty((0, 2))
        if len(obs):
            obs = obs[np.hypot(obs[:, 0], obs[:, 1]) < self.dwa_dist + 0.8]
            if len(obs) > 300:
                obs = obs[::int(math.ceil(len(obs) / 300))]
        goal = self._rejoin_target(x, y, yaw, obs)
        steers = np.linspace(-self.max_steer, self.max_steer, 11)
        best = None
        # 1.6 m 궤적이 전부 막히면 더 짧은 궤적으로 다시 찾는다 (좁은 코너에서 조금씩 전진)
        for dist in (self.dwa_dist, 1.0, 0.6):
            d1 = min(0.5, dist / 2)
            for s1 in steers:
                for s2 in steers:
                    tx, ty, th = self._rollout(s1, s2, d1, 0.1, dist)
                    clear = self._box_clearance(tx, ty, th, obs) if len(obs) else 5.0
                    if clear < self.margin:
                        continue
                    cost = (math.hypot(goal[0] - tx[-1], goal[1] - ty[-1])
                            + 0.08 / (clear + 0.05) + 0.15 * abs(s1 - self.prev_steer))
                    if best is None or cost < best[0]:
                        best = (cost, float(s1), np.column_stack([tx, ty]), clear)
            if best is not None:
                break
        if best is None:
            return None
        _, s1, traj, clear = best
        c, s = math.cos(yaw), math.sin(yaw)
        traj_map = np.column_stack([x + c * traj[:, 0] - s * traj[:, 1], y + s * traj[:, 0] + c * traj[:, 1]])
        return s1, traj_map, clear

    def _rejoin_target(self, x, y, yaw, obs):
        """장애물에 막힌 raceline 구간을 지난 뒤, 처음으로 비어 있는 경로점 + 여유거리 (base_link 좌표)."""
        c, s = math.cos(-yaw), math.sin(-yaw)
        i, acc, seen_blocked, clear_at = self.idx, 0.0, False, None
        while acc < 6.0:
            dx, dy = self.xy[i, 0] - x, self.xy[i, 1] - y
            pb = (c * dx - s * dy, s * dx + c * dy)
            if pb[0] > 0.2 and len(obs):
                d = float(np.min(np.hypot(obs[:, 0] - pb[0], obs[:, 1] - pb[1])))
                if d < self.rejoin_clear:
                    seen_blocked, clear_at = True, None
                elif seen_blocked and clear_at is None:
                    clear_at = acc
            if clear_at is not None and acc >= clear_at + self.rejoin_extra:
                return pb
            acc += self.seg[i]
            i = (i + 1) % self.n
        (gx, gy), _ = self._point_ahead(2.5)          # 못 찾으면 2.5 m 앞
        return (c * (gx - x) - s * (gy - y), s * (gx - x) + c * (gy - y))

    def _pure_pursuit(self, local, x, y, yaw, v_target, ld_scale=1.0):
        ld = max(self.ld_narrow, (self.ld_min + self.ld_gain * v_target) * ld_scale)
        # local path 위에서 로봇과 가장 가까운 점부터 ld만큼 앞의 점
        i0 = int(np.argmin(np.hypot(local[:, 0] - x, local[:, 1] - y)))
        j = min(i0 + int(round(ld / 0.1)), len(local) - 1)
        gx, gy = local[j]
        dx, dy = gx - x, gy - y
        lx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
        ly = math.sin(-yaw) * dx + math.cos(-yaw) * dy
        alpha = math.atan2(ly, lx)
        steer = math.atan2(2.0 * self.wheelbase * math.sin(alpha), max(math.hypot(lx, ly), 1e-3))
        steer = max(-self.max_steer, min(self.max_steer, steer))
        # 크게 꺾을수록 감속
        v = v_target * (1.0 - 0.5 * abs(steer) / self.max_steer)
        return steer, max(self.v_min, v)

    def _rollout(self, s1, s2, d1, ds, dist):
        """앞 d1[m]는 조향 s1, 나머지는 s2로 가는 궤적 (base_link 기준 x, y, heading).
        dist가 음수면 후진 궤적."""
        sign = -1.0 if dist < 0 else 1.0
        n = max(1, int(abs(dist) / ds))
        ds = sign * ds
        k = np.where(np.arange(n) * abs(ds) < d1, math.tan(s1), math.tan(s2)) / self.wheelbase
        th = np.cumsum(k * ds)
        return np.cumsum(np.cos(th) * ds), np.cumsum(np.sin(th) * ds), th

    def _box_clearance(self, tx, ty, th, obs, per_pose=False):
        """궤적 위 각 자세에서 차체 사각형과 장애물 점 사이 최소 여유[m]. 음수면 사각형 안(충돌).
        per_pose=True면 자세별 여유 배열을 돌려준다."""
        dx = obs[None, :, 0] - tx[:, None]
        dy = obs[None, :, 1] - ty[:, None]
        c, s = np.cos(th)[:, None], np.sin(th)[:, None]
        lx = np.abs(c * dx + s * dy) - self.half_len     # 차체 좌표로 옮긴 뒤 사각형 밖으로 얼마나 떨어졌나
        ly = np.abs(-s * dx + c * dy) - self.half_wid
        outside = np.hypot(np.maximum(lx, 0), np.maximum(ly, 0))
        inside = np.minimum(np.maximum(lx, ly), 0)
        if per_pose:
            return np.min(outside + inside, axis=1)
        return float(np.min(outside + inside))

    def _reverse_clear(self, steer, dist=0.35):
        """조향 steer로 dist[m] 후진했을 때 뒤쪽이 비어 있나 (base_link 기준으로 검사)."""
        obs = self.scan_pts if self.scan_pts is not None else np.empty((0, 2))
        if not len(obs):
            return True
        tx, ty, th = self._rollout(steer, steer, 1.0, 0.05, -dist)
        return self._box_clearance(tx, ty, th, obs) >= self.margin

    def _choose_reverse_steer(self, x, y, yaw):
        """후진하면서 앞머리가 global path 1.5 m 앞 점 쪽으로 돌도록 조향을 고른다.
        (후진할 땐 핸들을 반대로 꺾어야 앞머리가 그쪽으로 돈다) 뒤가 다 막혔으면 None."""
        (gx, gy), _ = self._point_ahead(1.5)
        gyb = math.sin(-yaw) * (gx - x) + math.cos(-yaw) * (gy - y)   # 목표의 로봇 기준 좌우 위치
        want = -math.copysign(1.0, gyb) if abs(gyb) > 0.05 else 0.0
        for steer in (want * self.max_steer, want * 0.5 * self.max_steer, 0.0,
                      -want * 0.5 * self.max_steer):
            if self._reverse_clear(steer):
                return steer
        return None

    # ------------------------------------------------------------------ 유틸
    def _publish_local(self, path):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.local_pub.publish(msg)

    def _send(self, v, steer):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(v * math.tan(steer) / self.wheelbase)  # 어댑터가 다시 조향각으로 변환
        self.cmd_pub.publish(cmd)

    def _finish(self):
        self.finished = True
        for _ in range(5):
            self.cmd_pub.publish(Twist())
        now = self.get_clock().now()
        lap_c = (self.cross_time - self.start_time).nanoseconds / 1e9
        lap_f = (now - self.start_time).nanoseconds / 1e9
        self.get_logger().info(f'완주! 진행 거리 {self.progress:.1f} m, 랩타임 {lap_c:.1f} s '
                               f'(차 중심 출발선 통과) / {lap_f:.1f} s (차 전체 통과) (시뮬 시간)')


def main():
    rclpy.init()
    node = RacelinePursuit()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
