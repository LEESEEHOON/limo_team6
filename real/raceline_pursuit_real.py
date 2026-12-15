#!/usr/bin/env python3
"""[실물 LIMO용] 레이싱 라인 추종 + 라이다 기반 장애물 회피 노드 (LIMO Ackermann) — 계층형 구조.
(시뮬 코드 raceline_pursuit.py를 복사해서 출력/토픽/시계/속도만 실물에 맞게 바꾼 파일. 시뮬 코드는 그대로 둔다.)

구조 (계층형: 글로벌 → 로컬 → 추종, 세 단계가 매 주기 함께 동작)
  - Global path : Raceline-Optimization으로 미리 계산한 CSV. 출발 전에 한 번 읽어 주행 내내 유지.
  - Local path  : 장애물 유무와 상관없이 매 주기(20 Hz) 생성.
                  global path 앞 구간을 기준선으로, 좌우 오프셋 d 후보 경로들을 만들고
                  라이다 점과 차체 사각형으로 충돌 검사 → 비용 최소 경로 선택.
                  장애물이 없으면 d = 0 → local path = global path.
  - 추종        : 차는 항상 local path만 Pure Pursuit로 추종.
  - 보조 후보    : 막힌 곳이 steer_trigger(2.0 m) 안이면 S자 조향 궤적 후보(급회피,
                  목표는 막힌 구간 뒤 raceline 위의 점)를 쓴다. 한 번 시작하면 steer_hold만큼 더 트일 때까지 유지.
                  (0.8 m로 줄여 봤더니 움직이는 앞차 뒤를 따라가며 TTC 브레이크 → 뒤차에 받힘. 시뮬 레이싱 결과로 2.0)
  - [레이싱] 늦은 브레이크 (11/25 실물: 2~3 m 앞 장애물에도 0.25 m/s로 떨어져 느렸음)
        끝까지 빈 오프셋 후보가 없으면 '가장 멀리까지 빈' 후보를 그대로 따라가고,
        급회피 지점에 v_avoid로, 그 안쪽은 막힌 곳 stop_gap(30 cm) 앞에서 설 수 있는 속도로만 줄인다.
  - [레이싱] F1식 선택: 피하던 방향을 반대로 바꾸지 않기(w_side), 다가오는 코너 안쪽으로 추월 선호(w_inside).
  - [레이싱] 후진 최소화: 앞 장애물이 reverse_dist(10 cm) 안이거나, 실제로 걸려 못 움직이거나,
        wait_max(3 s) 동안 기다려도 안 풀릴 때만 후진. 그 전엔 멈춰서 기다린다 (다른 리모가 비킬 수 있음).
  - [A] 지도 기반 장애물 구분: Q1 지도(maps/q1_grid.npz)에 있던 벽 근처 점은 '벽', 없던 점은 '장애물'.
        충돌 검사와 경로 비용은 벽+장애물 모두(벽에 붙지 않게), 장애물 옆 감속은 장애물만 본다.
  - [D] 속도: 제한값을 모아 가장 작은 값 하나만 쓴다.
        v = min(레이싱 라인 속도 프로파일, local path 곡률 제한, 늦은 브레이크,
                지금 조향의 횡가속도 제한, TTC 비상 브레이크) → 가속만 a_long_max로 제한 (감속은 바로).
        장애물 옆 간격 감속(use_gap_speed)은 11/25 실물에서 벽을 장애물로 착각해 느려져서 기본 끔.
  - [추적] (기본 끔, use_tracking) 장애물 점을 덩어리로 묶어 프레임마다 이어 붙이고 속도를 추정한다 (다른 리모).
        속도 = 점마다 이전 프레임의 가장 가까운 점까지 이동량의 중앙값 (4프레임 연속 일정해야 '움직임').
        움직이는 덩어리는 경로 후보를 검사할 때 '그 시각의 예상 위치'로 옮겨서 본다 (최대 track_horizon 초).
  - [TTC] 지금 명령(속도, 조향)대로 앞으로 굴려서 차체가 점에 닿는 거리 s_c를 구하고,
        그 전에 a_emerg로 멈출 수 있는 속도로 제한한다 (v ≤ √(2·a_emerg·(s_c − 5 cm))). 플래너가 틀려도 마지막 안전장치.
  - [B] 오프셋 후보마다 옆으로 옮기는 길이를 여러 개(trans_scales배) 만들고, 보는 거리를 속도에 비례해 늘린다(최대 local_length_max).
        비용에 '그 경로로 낼 수 있는 속도'를 넣어(w_speed) 감속이 적은 완만한 경로를 고른다.

출력
  /limo/ack_cmd (ackermann_msgs/AckermannDrive: speed[m/s], steering_angle[rad]) → 리모 구동 노드가 바로 받음
                (output:=twist 로 바꾸면 /cmd_vel Twist를 내보냄. 시뮬에서 이 파일을 테스트할 때 사용)
  /plan       (Path) RViz 표시용 global path
  /local_plan (Path) RViz 표시용 local path (항상 발행)

설계 메모
  - 단일 스레드 executor + 논블로킹 TF 조회(timeout 0)로 교착 상태를 원천 차단.
  - 가장 가까운 경로점은 직전 위치 주변(window)만 검색 → 트랙 반대편 점으로 튀지 않는다.
  - 한 바퀴(경로 전체 길이) 진행하면 정지하고 랩타임을 출력한다.

사용법 (리모, bringup + 라이다 + SLAM/로컬라이제이션을 켠 뒤)
  python3 raceline_pursuit_real.py                          (기본값 = 11/25 실물에서 찾은 값, v_max 1.0)
  python3 raceline_pursuit_real.py --ros-args -p v_max:=0.5 (처음 리모/처음 트랙에서 천천히)
  python3 raceline_pursuit_real.py --ros-args -p scan_topic:=/ydlidar/scan   (라이다 토픽 이름이 다를 때)
시뮬에서 이 파일을 테스트할 때
  python3 raceline_pursuit_real.py --ros-args -p use_sim_time:=true -p output:=twist -p wheelbase:=0.24 -p v_min:=0.25 -p reverse_speed:=0.2 -p a_lat_max:=1.0 -p a_long_max:=0.8 -p a_brake:=1.0 -p a_emerg:=1.5
"""
import math
import csv
import os
import time

import numpy as np
import signal
import sys
import threading
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseStamped
from ackermann_msgs.msg import AckermannDrive
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
REAL_CSV = os.path.join(HERE, 'q1_raceline_real.csv')   # build_raceline_real.py가 이 스크립트와 같은 폴더에 저장


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class RacelinePursuit(Node):
    def __init__(self):
        # 실물은 시스템 시계(use_sim_time=false). 시뮬에서 테스트할 때만 -p use_sim_time:=true
        super().__init__('raceline_pursuit')
        p = self.declare_parameter
        # 경로 / 차량
        self.csv_path = p('csv_path', '').value or REAL_CSV
        self.output = p('output', 'ackermann').value        # ackermann: /limo/ack_cmd | twist: /cmd_vel | both: 둘 다 (리모마다 듣는 토픽이 달라서, 12/04)
        self.ack_topic = p('ack_topic', '/limo/ack_cmd').value
        self.scan_topic = p('scan_topic', '/scan').value    # 라이다 launch를 켠 뒤 ros2 topic list로 확인해서 맞출 것
        self.odom_frame = p('odom_frame', 'odom').value         # SLAM이 map→(이 프레임)을 낸다
        self.jump_dist = p('jump_dist', 1.0).value              # SLAM 위치가 한 번에 이보다 많이 바뀌면 무시 [m]
        self.jump_yaw = p('jump_yaw', 0.5).value                # 〃 방향 [rad]
        self.mo_good = None
        self.n_jump = 0
        self.jump_accept = p('jump_accept', 1.0).value          # [12/12] 바뀐 위치가 이만큼[s] 계속되면 진짜로 보고 받아들임
        self.relock_dist = p('relock_dist', 0.8).value          # [12/14] 경로에서 이만큼[m] 넘게 떨어지면 경로 전체에서 다시 찾음
        self.n_relock = 0
        # [12/14] 위치추정(localizer)이 '위치 확실(ok)' 이 아니면 정지: 틀린 위치로 달리면 벽을 장애물로 보고 후진·회전·역주행
        self.loc_gate = p('loc_gate', True).value
        self.loc_state, self.loc_t, self.loc_paused = None, None, False
        # [12/14] 역주행 감지: 차 방향이 경로 방향과 wrong_way_deg 넘게 반대인 채로 wrong_way_time[s] 이면 정지 (전진 중일 때만)
        self.wrong_way_deg = p('wrong_way_deg', 120.0).value
        self.wrong_way_time = p('wrong_way_time', 1.0).value
        self.wrong_since = None
        self.n_locstop = 0
        self.jump_since = None
        self.scan_timeout = p('scan_timeout', 0.5).value    # 이 시간 동안 라이다가 안 오면 정지 [s]
        self.wheelbase = p('wheelbase', 0.20).value         # LIMO 축거 200 mm (시뮬은 0.24)
        self.max_steer = p('max_steer', 0.40).value        # 실제 한계 0.42보다 살짝 안쪽
        # [조향 보정] 리모마다 명령보다 덜/더 꺾인다 (12/04 다른 팀 실측: PRO 0.40 명령 → 실제 약 0.29, 배율 0.725).
        #   실제 조향 = steer_scale × (명령 − steer_trim)  →  명령 = 원하는 조향 / steer_scale + steer_trim
        #   calib_steer.py(./team6.sh calib)로 재서 넣는다. 기본값 1.0 / 0.0 = 보정 없음(예전과 같음)
        # [12/07 기본값] 팀 PRO(172.20.10.9) calib 실측: 명령 0.3/0.5 → 배율 0.41, 쏠림 +0.0237. 다른 리모는 calib 로 재서 extra 로 덮어쓸 것
        self.steer_scale = p('steer_scale', 0.41).value
        self.steer_trim = p('steer_trim', 0.0237).value
        self.steer_cmd_max = p('steer_cmd_max', 0.51).value   # 보내는 조향 명령 상한 (PRO 드라이버: ÷1.215 후 ±0.42 → 약 0.51)
        if self.steer_scale <= 0.0:
            raise SystemExit('steer_scale 은 0보다 커야 함')
        reach = (self.steer_cmd_max - abs(self.steer_trim)) * self.steer_scale   # 명령 상한으로 낼 수 있는 실제 조향
        if reach < self.max_steer:
            self.get_logger().warn(f'조향 보정: 명령 상한 {self.steer_cmd_max} 로는 실제 {reach:.2f} rad 까지만 → max_steer {self.max_steer} → {reach:.2f}')
            self.max_steer = reach
        # 속도
        self.v_max = p('v_max', 1.0).value                 # 직선 최고 속도 (11/25 실물 LIMO2 PRO 1.0까지 확인)
        self.v_min = p('v_min', 0.12).value
        self.a_lat_max = p('a_lat_max', 0.5).value         # 코너 감속 기준 횡가속도 [m/s^2]
        self.a_long_max = p('a_long_max', 0.6).value       # 가속 한계 (감속은 a_brake/a_emerg)
        # Pure Pursuit
        self.ld_min = p('lookahead_min', 0.6).value
        self.ld_gain = p('lookahead_gain', 0.6).value      # Ld = ld_min + gain * v
        self.ld_max = p('lookahead_max', 9.0).value        # Ld 상한 [m] (다른 팀 값: min 0.35, gain 0.55, max 0.85)
        # 로컬 플래너 (항상 동작)
        self.local_len = p('local_length', 2.0).value           # local path 길이 [m] (11/25 실물: 3.0은 먼 장애물에 너무 일찍 반응)
        self.d_max = p('offset_max', 0.6).value                 # 좌우 오프셋 후보 범위 [m]
        self.d_step = p('offset_step', 0.1).value               # 오프셋 간격 [m]
        self.trans_min = p('transition_min', 1.8).value         # 오프셋 바꾸는 최소 거리 [m]
        self.w_offset = p('w_offset', 1.0).value                # 비용: raceline에서 벗어난 정도
        self.w_change = p('w_change', 0.5).value                # 비용: 직전 선택과의 차이 (흔들림 억제)
        self.w_clear = p('w_clear', 1.2).value                  # 비용: 장애물과 가까움
        self.clear_pref = p('clear_pref', 0.25).value           # 이 여유보다 가까우면 비용이 붙는다 [m]
        # 차체 사각형 (base_link = 앞뒤 바퀴 정중앙). LIMO 길이 ~0.32 m, 폭 ~0.213 m
        self.half_len = p('half_length', 0.16).value
        self.half_wid = p('half_width', 0.11).value
        self.margin = p('safety_margin', 0.03).value            # 사각형 바깥 여유
        # [12/06] 출발 구간 완화: 이미 벽·장애물에 margin 보다 붙어 있으면 모든 후보(전진·후진)가 '막힘'이 되어
        #   벽 옆에서 영원히 멈췄다 (가짜 차 재현). 처음 start_relax[m] 동안은 '지금보다 가까워지지만 않으면' 허용.
        self.start_relax = p('start_relax', 0.4).value
        self.front_ext = p('front_ext', 0.07).value             # 앞 범퍼로 늘어난 길이 [m] (12/03: 앞쪽만 약 7 cm). 사각형을 앞으로만 늘림
        self.motion_comp = p('motion_comp', True).value         # 라이다 찍은 순간 → 지금 위치로 점 옮기기 (돌 때 벽/장애물 구분 어긋남 방지)
        self.v_avoid = p('v_avoid', 0.8).value                   # 보조 조향 궤적(급회피)일 때 최고 속도 (11/25 실물 0.6 → 12/02 시뮬 공격 설정으로 0.8)
        # [D] 속도
        self.v_gap_min = p('v_gap_min', 0.15).value             # 장애물 옆 간격이 safety_margin뿐일 때 속도 [m/s]
        self.gap_full = p('gap_full', 0.20).value               # 장애물 옆 간격이 이 이상이면 장애물 때문에 감속 안 함 [m]
        self.a_brake = p('a_brake', 0.8).value                  # 미리 감속할 때 쓰는 감속도 [m/s^2] (실물 브레이크 잘 듦)
        self.use_gap_speed = p('use_gap_speed', False).value    # 장애물 옆을 지날 때 감속 (11/25 실물: 끄는 게 빠르고 안전 문제 없음)
        # [레이싱] 늦은 브레이크 / 급회피 / 후진 최소화
        self.stop_gap = p('stop_gap', 0.20).value               # 막힌 경로를 따라갈 때 이만큼 앞에서 설 수 있는 속도까지만 줄인다 [m]
        self.steer_trigger = p('steer_trigger', 2.0).value      # 막힌 곳이 이보다 가까우면 급회피(조향 궤적) 후보를 쓴다 [m]
        self.steer_hold = p('steer_hold', 0.7).value            # 급회피 중엔 막힌 곳이 steer_trigger+이 값보다 멀어져야 끝냄 [m]
        self.reverse_dist = p('reverse_dist', 0.10).value       # 앞 장애물이 이보다 가까울 때만 후진 [m]
        self.wait_max = p('wait_max', 3.0).value                # 막혀서 기다리다 이 시간이 지나면 그때는 후진 [s]
        self.ttc_stop_time = p('ttc_stop_time', 1.5).value      # TTC 브레이크로 이 시간 넘게 0 이면 '걸린 것' → 후진 복구 [s]
        self.w_block = p('w_block', 2.0).value                  # 비용: 끝까지 안 비어 있는 경로 (안 비어 있는 길이 1 m당)
        self.w_side = p('w_side', 0.6).value                    # 비용: 피하는 방향을 반대쪽으로 바꿈 (F1 '한 번만 움직이기')
        # [베르스타펜] A: 코너 안에서는 억지로 S자 급회피를 시작하지 않고 따라가다가 출구/직선에서 추월
        self.corner_follow = p('corner_follow', False).value
        self.corner_trigger = p('corner_trigger', 0.8).value    # 코너 안에서의 steer_trigger [m]
        # [베르스타펜] B: 장애물(벽 제외) 옆은 차폭 하나 남기듯 여유를 더 두고 지나감 (속도는 안 줄임)
        self.pass_margin = p('pass_margin', 0.03).value        # 장애물 옆에 이만큼 더 띄우는 걸 선호 [m] (비용, 막지는 않음)
        # [12/16] 콘은 라이다 높이에선 가늘지만(몸통) 바닥 받침이 더 넓다 → 지도에 없는 물체의 점 둘레에 점을 더해 이만큼[m] 크게 본다 (벽은 그대로)
        self.obs_inflate = p('obs_inflate', 0.07).value
        self.thin_max = p('thin_max', 0.16).value               # 폭이 이보다 좁은 덩어리만 콘으로 본다 [m] (상대 차까지 크게 보면 추월 길이 막힘)
        # [12/16] 막다른 홈 막기: 레이싱 라인에서 이만큼[m] 넘게 떨어진 빈 공간은 가상 벽 (급회피하다 홈에 들어가 후진만 반복하던 문제). 0 = 끔
        self.pocket_dist = p('pocket_dist', 0.95).value
        self.pocket_pts = np.empty((0, 2))
        self.w_pass = p('w_pass', 0.5).value                    # 그 비용 크기
        self.w_merge = p('w_merge', 1.0).value                  # 옆에 차가 있는 쪽으로 차선 옮기기 비용 (추월 마무리)
        # [베르스타펜] C: 급회피 중이라도 옆이 넉넉하면 v_avoid에 묶이지 않고 코너 한계 속도까지
        self.steer_fast = p('steer_fast', True).value
        self.w_inside = p('w_inside', 0.5).value                # 비용: 다가오는 코너의 바깥쪽으로 추월 (F1처럼 안쪽 선호)
        # [A] 벽 지도
        self.wall_map_path = p('wall_map', '').value or os.path.join(HERE, 'maps', 'q1_grid.npz')
        self.use_wall_map = p('use_wall_map', True).value
        self.wall_tol = p('wall_tol', 0.12).value               # 지도 벽에서 이 거리 안의 라이다 점은 벽으로 본다 [m]
        # [추적] 다른 리모 (움직이는 장애물)
        self.use_tracking = p('use_tracking', False).value     # 시뮬에서 멈춘 장애물을 움직인다고 착각한 적이 있어 기본 끔
        self.cluster_gap = p('cluster_gap', 0.25).value         # 이웃 점 사이가 이보다 멀면 다른 덩어리 [m]
        self.track_gate = p('track_gate', 0.4).value            # 이전 프레임 덩어리와 이어 붙일 최대 거리 [m]
        self.v_moving = p('v_moving', 0.15).value               # 이보다 빠르면 움직이는 장애물로 본다 [m/s]
        self.track_horizon = p('track_horizon', 1.5).value      # 예측 최대 시간 [s]
        self.v_obj_max = p('v_obj_max', 1.2).value              # 이보다 빠른 측정은 잡음(덩어리 끊김)으로 본다 [m/s]
        self.moving_frames = p('moving_frames', 4).value        # 이만큼 연속으로 일정하게 움직여야 '움직이는 장애물'
        # [TTC] 비상 브레이크
        self.use_ttc = p('use_ttc', True).value
        self.a_emerg = p('a_emerg', 1.2).value                  # 비상 감속도 [m/s^2] (실물 1.0 m/s에서 브레이크 잘 듦)
        # [B] 비켜 가는 모양 여러 개
        self.trans_scales = list(p('trans_scales', [1.0]).value)   # 옆으로 옮기는 길이 배수 (예: [1.0, 1.6, 2.4]. 시뮬에서 이득 없고 계산 2배 → 기본 끔)
        self.local_len_max = p('local_length_max', 2.0).value   # 속도에 따라 늘리는 local path 최대 길이 [m] (local_length와 같으면 끔)
        self.w_speed = p('w_speed', 0.0).value                  # 비용: 그 경로로 낼 수 있는 속도가 낮을수록 (0이면 끔)
        self.dwa_dist = p('dwa_dist', 1.6).value                # 보조 후보(조향 궤적) 예측 거리 [m]
        self.rejoin_clear = p('rejoin_clear', 0.5).value        # 복귀점: 장애물에서 이만큼 떨어진 경로점
        self.rejoin_extra = p('rejoin_extra', 0.8).value        # 그 점에서 경로를 따라 더 앞으로
        self.recovery_time = p('recovery_time', 3.0).value      # 막혔을 때 후진 시간 [s] (12/07: 1.5 → 3.0, 약 36 cm. 좁은 U턴에서 앞뒤 반복이 줄어듦)
        self.reverse_speed = p('reverse_speed', 0.12).value     # 후진 속도 [m/s]
        self.escape_speed = p('escape_speed', 0.12).value       # [12/09] 앞뒤 모두 막혔을 때 전진 탈출 속도 [m/s]
        self.n_escape = 0
        # 기타
        self.laps = p('laps', 1).value                     # 0이면 무한 반복
        self.lap_done, self.lap_mark = 0, None             # laps:=0 일 때 바퀴마다 랩타임 출력용
        self.finish_extra = p('finish_extra', 0.45).value  # 출발선을 차 중심이 지난 뒤 더 갈 거리 (뒷바퀴까지 통과)
        self.rate = p('control_rate', 20.0).value

        self._load_path()
        self._load_wall_map()

        qos_latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.cmd_pub = self.tw_pub = None
        if self.output in ('ackermann', 'both'):
            self.cmd_pub = self.create_publisher(AckermannDrive, self.ack_topic, 10)
        if self.output in ('twist', 'both'):
            self.tw_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', qos_latched)
        self.local_pub = self.create_publisher(Path, '/local_plan', 10)
        self.create_subscription(LaserScan, self.scan_topic, self._on_scan, qos_profile_sensor_data)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.scan_pts = None          # base_link 기준 라이다 점 (N,2)
        self.last_scan = None         # 마지막 라이다 수신 시각 (끊기면 정지)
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
        self.raceline_blocked = False # 레이싱 라인(d=0) 후보가 막혔나
        self.v_cmd = 0.0              # 마지막으로 보낸 속도 (가속 제한용)
        self.min_gap = 9.0            # 주행 중 차체와 장애물 점 최소 간격 (완주 로그용)
        self.loop_ms = []             # 제어 한 번에 걸린 시간 [ms] (완주 로그용)
        self.tracks = []              # [추적] [{'c': 중심(2,), 'v': 속도(2,), 'age': 프레임 수}]
        self.track_time = None
        self.scan_seq = 0             # 라이다 받은 횟수 (새 스캔일 때만 추적 갱신)
        self.track_seq = -1
        self.n_moving_log = 0         # 로그: 움직이는 장애물을 본 횟수
        self.ttc_count = 0            # 로그: TTC 브레이크가 속도를 줄인 횟수
        self.ttc_zero = False         # 이번 주기에 TTC 가 속도를 0으로 만들었나
        self.ttc_zero_since = None    # TTC 로 0 이 계속된 시작 시각
        self.kind_prev = 'offset'     # 로그: 직전 경로 종류 (offset / steer)
        self.blocked_since = None     # 모든 후보가 막힌 시각 (기다림 → wait_max 뒤 후진)
        self.s_free = None            # 이번 주기 선택 경로가 막힌 거리 (끝까지 비었으면 None)
        self.n_late = 0               # 로그: 늦은 브레이크(막힌 경로 따라가며 감속)를 쓴 주기 수
        self.n_steer = 0              # 로그: 급회피(조향 궤적) 주기 수
        self.n_wait = 0               # 로그: 후진 대신 기다린 횟수
        self.n_reverse = 0            # 로그: 후진 횟수

        # [12/12 대회 규정] 조교 '출발' 과 동시에 키보드로 출발: 준비(위치·라이다 OK) 뒤 정지 명령만 내며 기다리다가
        #   Enter(이 프로그램을 터미널에서 직접 켰을 때) 또는 /team6/go 신호가 오면 다음 제어 주기(최대 50 ms)에 바로 출발
        self.wait_go = p('wait_go', False).value
        self.go = not self.wait_go
        self.go_t = None
        self.ready_said = False
        self.ms_log_t = time.time()
        if self.wait_go:
            from std_msgs.msg import Empty
            self.create_subscription(Empty, '/team6/go', lambda _m: self._go('신호 /team6/go'), 10)
            threading.Thread(target=self._wait_enter, daemon=True).start()
        if self.loc_gate:
            from std_msgs.msg import String
            self.create_subscription(String, '/team6/loc', self._on_loc, 10)
        self.create_timer(1.0 / self.rate, self._control)
        self.create_timer(1.0, self._publish_plan)
        self.get_logger().info(
            f'경로 {self.n}점, 길이 {self.total_len:.1f} m, v_max {self.v_max} m/s, '
            f'로컬 플래너 상시 동작 (오프셋 ±{self.d_max} m), 출력 {self.output}'
            + {'ackermann': f' → {self.ack_topic}', 'twist': ' → /cmd_vel'}.get(self.output, f' → {self.ack_topic} + /cmd_vel')
            + f', 라이다 {self.scan_topic}')

    # ------------------------------------------------------------------ 경로
    def _load_path(self):
        if not os.path.exists(self.csv_path):
            raise SystemExit(f'경로 파일이 없습니다: {self.csv_path}\n'
                             '먼저 build_raceline_real.py로 매핑하며 경로를 만드세요 (또는 -p csv_path:=파일).')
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

    # ------------------------------------------------------------------ [A] 벽 지도
    def _load_wall_map(self):
        """Q1 지도에서 '벽 근처' 칸을 미리 표시해 둔다. 지도에 없던 라이다 점만 장애물로 보기 위함."""
        self.wall = None
        self.occ_map = None      # 후진 검사용: 매핑 때 본 벽 칸 (PRO 라이다는 뒤 140°를 못 봄 → 지도로 안다)
        self.pose_now = None
        if not self.use_wall_map:
            self.get_logger().info('벽 지도 끔 → 모든 라이다 점을 장애물로 취급')
            return
        if not os.path.exists(self.wall_map_path):
            self.get_logger().warn(f'벽 지도 없음({self.wall_map_path}) → 모든 라이다 점을 장애물로 취급 (기존 방식)')
            return
        z = np.load(self.wall_map_path)
        occ, free = z['occ'].astype(bool), z['free'].astype(bool)
        self.wall_res, self.wall_ox, self.wall_oy = float(z['res']), float(z['ox']), float(z['oy'])
        h, w = occ.shape
        r = int(math.ceil(self.wall_tol / self.wall_res))
        pad = np.pad(occ, r)
        near = np.zeros_like(occ)
        for dy in range(-r, r + 1):              # 벽 칸을 wall_tol만큼 두껍게 (위치추정 오차 흡수)
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    near |= pad[r + dy:r + dy + h, r + dx:r + dx + w]
        self.wall = near | ~(occ | free)         # 벽 근처 + 매핑 때 못 본 곳(트랙 밖)
        self.occ_map = occ
        if self.pocket_dist > 0.0:
            rr, cc = np.nonzero(free)
            even = (rr + cc) % 2 == 0                 # 계산량 줄이기 (한 칸 걸러)
            rr, cc = rr[even], cc[even]
            q = np.column_stack([self.wall_ox + (cc + 0.5) * self.wall_res, self.wall_oy + (rr + 0.5) * self.wall_res])
            dl = np.concatenate([np.hypot(b[:, None, 0] - self.xy[None, :, 0], b[:, None, 1] - self.xy[None, :, 1]).min(axis=1)
                                 for b in np.array_split(q, max(1, len(q) // 2000))]) if len(q) else np.zeros(0)
            self.pocket_pts = q[(dl > self.pocket_dist) & (dl < self.pocket_dist + 1.5 * self.wall_res)]
        self.get_logger().info(f'벽 지도 사용: {self.wall_map_path} ({w}x{h}, 벽 여유 {self.wall_tol:.2f} m)')

    def _is_wall(self, pm):
        """map 좌표 점들이 지도의 벽(근처)인지. 지도 밖은 벽으로 본다. 벽 지도가 없으면 전부 False(=장애물)."""
        out = np.zeros(len(pm), dtype=bool)
        if self.wall is None or not len(pm):
            return out
        c = np.floor((pm[:, 0] - self.wall_ox) / self.wall_res).astype(int)
        r = np.floor((pm[:, 1] - self.wall_oy) / self.wall_res).astype(int)
        h, w = self.wall.shape
        ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        out[:] = True
        out[ok] = self.wall[r[ok], c[ok]]
        return out

    def _thin(self, pm, is_obs):
        """장애물 점 중 폭이 좁은 덩어리(콘)에 속한 점. 12 cm 안에 이어진 점끼리 한 덩어리."""
        out = np.zeros(len(pm), dtype=bool)
        ids = np.nonzero(is_obs)[0]
        q = pm[ids]
        near = np.hypot(q[:, None, 0] - q[None, :, 0], q[:, None, 1] - q[None, :, 1]) < 0.12
        left = np.ones(len(ids), dtype=bool)
        while left.any():
            grp = np.zeros(len(ids), dtype=bool)
            grp[int(np.argmax(left))] = True
            while True:
                g2 = near[grp].any(axis=0)
                if (g2 == grp).all():
                    break
                grp = g2
            left &= ~grp
            if np.hypot(*np.ptp(q[grp], axis=0)) < self.thin_max:
                out[ids[grp]] = True
        return out

    def _obstacles(self, x, y, yaw):
        """라이다 점 → (base_link 점, map 점, 장애물인가). 가까운 점만, 최대 300개."""
        ob = self.scan_pts if self.scan_pts is not None else np.empty((0, 2))
        scan_odom = getattr(self, 'scan_odom', None)
        if self.motion_comp and len(ob) and scan_odom is not None:
            # 라이다는 최대 0.1 s 전에 찍힘 → 그동안 돈 만큼 점이 어긋나 벽이 '장애물'로 보임 (1 rad/s 로 돌면 2 m 앞에서 약 20 cm)
            now = self._lookup(self.odom_frame, 'base_link')
            if now is not None:
                x0, y0, t0 = scan_odom
                c0, s0 = math.cos(t0), math.sin(t0)
                gx, gy = x0 + c0 * ob[:, 0] - s0 * ob[:, 1], y0 + s0 * ob[:, 0] + c0 * ob[:, 1]
                dx, dy = gx - now[0], gy - now[1]
                c1, s1 = math.cos(now[2]), math.sin(now[2])
                ob = np.column_stack([c1 * dx + s1 * dy, -s1 * dx + c1 * dy])
        if len(ob):
            ob = ob[np.hypot(ob[:, 0], ob[:, 1]) < max(self.local_len_max, self.local_len, self.dwa_dist) + 0.8]
            if len(ob) > 300:
                ob = ob[::int(math.ceil(len(ob) / 300))]
        c, s = math.cos(yaw), math.sin(yaw)
        pm = np.column_stack([x + c * ob[:, 0] - s * ob[:, 1], y + s * ob[:, 0] + c * ob[:, 1]])
        is_obs = ~self._is_wall(pm)
        thin = self._thin(pm, is_obs) if self.obs_inflate > 0.0 and is_obs.any() else None
        if thin is not None and thin.any():
            a = np.arange(6) * math.pi / 3
            ring = self.obs_inflate * np.column_stack([np.cos(a), np.sin(a)])
            extra = (ob[thin][:, None, :] + ring[None]).reshape(-1, 2)
            if len(extra) > 72:
                extra = extra[::int(math.ceil(len(extra) / 72))]
            ob = np.vstack([ob, extra])
            pm = np.vstack([pm, np.column_stack([x + c * extra[:, 0] - s * extra[:, 1], y + s * extra[:, 0] + c * extra[:, 1]])])
            is_obs = np.concatenate([is_obs, np.ones(len(extra), dtype=bool)])
        if len(self.pocket_pts) and np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y).min() < self.pocket_dist - 0.10:
            q = self.pocket_pts[np.hypot(self.pocket_pts[:, 0] - x, self.pocket_pts[:, 1] - y) < 2.0]   # 이미 홈 안이면 안 씀 (나와야 하니까)
            dx, dy = q[:, 0] - x, q[:, 1] - y
            ob = np.vstack([ob, np.column_stack([c * dx + s * dy, -s * dx + c * dy])])
            pm = np.vstack([pm, q])
            is_obs = np.concatenate([is_obs, np.zeros(len(q), dtype=bool)])
        return ob, pm, is_obs

    # ------------------------------------------------------------------ [추적] 다른 리모
    def _track(self, ob, pm, is_obs):
        """장애물 점(지도에 없던 점)을 덩어리로 묶고 이전 프레임과 이어 붙여 속도를 추정한다.
        반환: 점마다 속도 (N,2) [m/s] (벽 점과 멈춘 덩어리는 0)."""
        vel = np.zeros((len(pm), 2))
        idx = np.where(is_obs)[0]
        if not self.use_tracking or len(idx) == 0:
            if self.scan_seq != self.track_seq:
                self.tracks = []
            return vel
        # 새 라이다 스캔일 때만 갱신 (같은 스캔을 다시 쓰면 로봇이 움직인 만큼 가짜 속도가 생긴다)
        fresh = self.scan_seq != self.track_seq
        # odom 기준(라이다 찍은 순간 위치)으로 계산. 없으면 예전처럼 map 기준
        so = getattr(self, 'scan_odom', None)
        if so is not None:
            now_t = self.scan_stamp
            cc, ss = math.cos(so[2]), math.sin(so[2])
            q = np.column_stack([so[0] + cc * ob[idx, 0] - ss * ob[idx, 1], so[1] + ss * ob[idx, 0] + cc * ob[idx, 1]])
        else:
            now_t = self.get_clock().now().nanoseconds * 1e-9
            q = pm[idx]
        dt = (now_t - self.track_time) if (fresh and self.track_time is not None) else 0.0
        if fresh:
            self.track_seq = self.scan_seq
            self.track_time = now_t
        # 라이다 점은 각도 순서 → 이웃 점이 cluster_gap보다 멀면 끊는다
        cut = np.where(np.hypot(*(np.diff(q, axis=0)).T) > self.cluster_gap)[0] + 1
        groups = np.split(np.arange(len(idx)), cut)
        new_tracks = []
        used = set()
        for g in groups:
            if len(g) < 3:                 # 점 1~2개짜리는 잡음 → 멈춘 장애물로만 취급
                continue
            c = q[g].mean(axis=0)
            best, bd = None, self.track_gate
            for k, tr in enumerate(self.tracks):
                d = float(np.hypot(*(c - tr['c'])))
                if k not in used and d < bd:
                    best, bd = k, d
            if best is not None:
                tr = self.tracks[best]
                used.add(best)
                if fresh and dt > 1e-3:
                    # 이동량 = 지금 점마다 이전 프레임의 가장 가까운 점까지 벡터의 중앙값
                    # (중심 이동은 지나가면서 새 면이 보이기만 해도 생기므로 쓰지 않는다)
                    prev = tr['pts']
                    dd = q[g][:, None, :] - prev[None, :, :]
                    nn = np.argmin(np.hypot(dd[..., 0], dd[..., 1]), axis=1)
                    meas = np.median(dd[np.arange(len(g)), nn], axis=0) / dt
                    v = meas if tr['age'] == 0 else 0.6 * tr['v'] + 0.4 * meas   # 지수 평균 (흔들림 억제)
                    # 일관성: 측정 속도가 적당하고(v_moving~v_obj_max) 평균과 방향이 비슷해야 연속 카운트 +1
                    sm, sv = float(np.hypot(*meas)), float(np.hypot(*v))
                    cosang = float(np.dot(meas, v)) / max(sm * sv, 1e-6)
                    ok = self.v_moving < sm < self.v_obj_max and cosang > 0.7
                    if sm >= self.v_obj_max:     # 덩어리가 끊기거나 합쳐진 것 → 속도 초기화
                        v = np.zeros(2)
                    nt = {'c': c, 'v': v, 'age': tr['age'] + 1, 'run': tr.get('run', 0) + 1 if ok else 0, 'pts': q[g]}
                else:
                    nt = tr                                                # 같은 스캔 → 그대로
            else:
                nt = {'c': c, 'v': np.zeros(2), 'age': 0, 'run': 0, 'pts': q[g]}
            new_tracks.append(nt)
            spd = float(np.hypot(*nt['v']))
            if nt.get('run', 0) >= self.moving_frames and spd > self.v_moving and len(g) <= 60:   # 큰 덩어리(벽 조각)는 제외
                v_out = nt['v']
                if so is not None and self.mo_good is not None:    # odom 기준 속도 → map 기준으로 회전
                    cm, sm_ = math.cos(self.mo_good[2]), math.sin(self.mo_good[2])
                    v_out = np.array([cm * v_out[0] - sm_ * v_out[1], sm_ * v_out[0] + cm * v_out[1]])
                vel[idx[g]] = v_out
                self.n_moving_log += 1
                self.get_logger().info(f'움직이는 장애물 ({spd:.2f} m/s, 중심 {c[0]:.1f},{c[1]:.1f})',
                                       throttle_duration_sec=1.0)
        if fresh:
            self.tracks = new_tracks
        return vel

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
            self.get_logger().warn(f'TF {msg.header.frame_id}→base_link 없음 (라이다 프레임 TF 확인)',
                                   throttle_duration_sec=3.0)
            return
        r = np.asarray(msg.ranges, dtype=float)
        ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 4.0))
        r, ang = r[ok], ang[ok]
        lx, ly = r * np.cos(ang), r * np.sin(ang)
        ox, oy, oyaw = tf
        c, s = math.cos(oyaw), math.sin(oyaw)
        pts = np.column_stack([ox + c * lx - s * ly, oy + s * lx + c * ly])
        # 차체(범퍼 포함) 안에 찍힌 점은 자기 몸이라 버린다 (안 버리면 항상 '충돌'로 보여 못 움직임)
        own = (pts[:, 0] > -self.half_len - 0.01) & (pts[:, 0] < self.half_len + self.front_ext + 0.01) \
            & (np.abs(pts[:, 1]) < self.half_wid + 0.01)
        self.scan_pts = pts[~own]
        self.last_scan = self.get_clock().now()
        self.scan_seq += 1
        # [추적] 라이다를 찍은 순간의 odom 위치 (SLAM 보정·계산 시각 차이로 멈춘 물체가 움직여 보이는 것 방지)
        st = Time.from_msg(msg.header.stamp)
        try:
            tr = self.tf_buffer.lookup_transform(self.odom_frame, 'base_link', st, timeout=Duration(seconds=0.0))
        except Exception:
            tr = None
        if tr is not None:
            self.scan_odom = (tr.transform.translation.x, tr.transform.translation.y, yaw_from_quat(tr.transform.rotation))
        else:
            self.scan_odom = self._lookup(self.odom_frame, 'base_link')
        self.scan_stamp = st.nanoseconds * 1e-9

    # ------------------------------------------------------------------ 경로 진행
    def _update_index(self, x, y):
        if self.idx is None:      # 처음엔 전체에서 검색
            self.idx = int(np.argmin(np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)))
            return 0.0
        ids = (self.idx + np.arange(-5, 40)) % self.n   # 직전 위치 주변만 검색
        d = np.hypot(self.xy[ids, 0] - x, self.xy[ids, 1] - y)
        if float(d.min()) > self.relock_dist:
            # [12/14] 차를 손으로 멀리 옮기면(또는 위치추정이 조금씩 따라잡아 '튐'으로 안 잡히면) 주변 검색 범위 밖이라
            # 옛날 자리 근처 경로를 계속 따라가던 문제 → 경로 전체에서 다시 찾는다 (차가 보는 방향과 같은 쪽 경로만)
            self.idx = self._relock(x, y)
            self.n_relock += 1
            self.get_logger().warn(f'경로에서 {float(d.min()):.2f} m 벗어남 → 경로 전체에서 다시 찾음 (경로 점 {self.idx})')
            return 0.0
        new = int(ids[int(np.argmin(d))])
        step = (new - self.idx) % self.n
        if step > self.n // 2:    # 뒤로 간 경우 (거의 없음)
            step = 0
            new = self.idx
        advanced = float(sum(self.seg[(self.idx + i) % self.n] for i in range(step)))
        self.idx = new
        return advanced

    def _relock(self, x, y):
        """경로 전체에서 가장 가까운 점. 차 방향(pose_now)을 알면 진행 방향이 차와 90° 안쪽인 점만 (반대편 직선 방지)."""
        d = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        if self.pose_now is not None:
            t = np.roll(self.xy, -1, axis=0) - np.roll(self.xy, 1, axis=0)
            same = np.cos(np.arctan2(t[:, 1], t[:, 0]) - self.pose_now[2]) > 0.0
            if same.any():
                d = np.where(same, d, np.inf)
        return int(np.argmin(d))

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

    def _pose(self):
        """map→base_link = (SLAM의 map→odom) ∘ (바퀴+IMU의 odom→base_link).
        [위치 튐 막기] SLAM이 잘못된 루프 클로징 등으로 map→odom을 한 번에 jump_dist(1.0 m) / jump_yaw(0.5 rad) 넘게 바꾸면
        그 값은 버리고 직전의 map→odom을 계속 쓴다 (odom으로 이어서 달림). SLAM이 다시 원래 근처로 돌아오면 자동으로 다시 씀.
        (시뮬 2바퀴 트래픽에서 SLAM 위치가 실제와 6 m 어긋나 트랙 밖으로 나간 일이 있었음)"""
        mo = self._lookup('map', self.odom_frame)
        ob = self._lookup(self.odom_frame, 'base_link')
        if mo is None or ob is None:
            return self._lookup('map', 'base_link')
        # [12/12] 출발 전(대기 중)엔 필터 안 함: 손으로 차를 고쳐 놓으면 map→odom 이 진짜로 바뀐다
        #   (예전: 대기 중 15 cm·20° 옮기자 '튐'으로 보고 계속 무시 → 엉뚱한 위치로 출발)
        # [12/14] 위치추정이 길을 잃어 정지했던 동안(loc_paused)도 필터 안 함: 다시 찾은 위치는 크게 바뀌는 게 정상
        if self.mo_good is not None and getattr(self, 'go', True) and not getattr(self, 'loc_paused', False):
            dd = math.hypot(mo[0] - self.mo_good[0], mo[1] - self.mo_good[1])
            dy = abs(math.atan2(math.sin(mo[2] - self.mo_good[2]), math.cos(mo[2] - self.mo_good[2])))
            if dd > self.jump_dist or dy > self.jump_yaw:
                now = time.time()
                if self.jump_since is None:
                    self.jump_since = now
                if now - self.jump_since > self.jump_accept:
                    # 순간 튐이 아니라 계속 그 위치 → 위치추정을 믿고 받아들임, 경로 위 위치도 새로 찾기
                    self.get_logger().warn(f'위치가 {dd:.2f} m / {math.degrees(dy):.0f}° 바뀐 채 {self.jump_accept:.0f} s 유지 → 새 위치로')
                    self.jump_since = None
                    self.idx = None
                else:
                    self.n_jump += 1
                    self.get_logger().warn(f'SLAM 위치가 갑자기 {dd:.2f} m / {math.degrees(dy):.0f}° 튐 → 무시하고 odom으로 이어서 주행',
                                           throttle_duration_sec=2.0)
                    mo = self.mo_good
            else:
                self.jump_since = None
        self.mo_good = mo
        c, s = math.cos(mo[2]), math.sin(mo[2])
        return (mo[0] + c * ob[0] - s * ob[1], mo[1] + s * ob[0] + c * ob[1],
                math.atan2(math.sin(mo[2] + ob[2]), math.cos(mo[2] + ob[2])))

    def _on_loc(self, m):
        self.loc_state, self.loc_t = m.data, time.time()

    def _loc_ok(self):
        """localizer 를 안 쓰는 모드(SLAM 매핑 등)는 /team6/loc 이 안 오니 항상 OK. 한 번이라도 왔으면 그때부터 검사."""
        if not self.loc_gate or self.loc_t is None:
            return True, ''
        if time.time() - self.loc_t > 1.0:
            return False, '위치추정 상태가 1초 넘게 안 옴'
        if not self.loc_state.startswith('ok'):
            return False, f'위치추정 상태 {self.loc_state}'
        return True, ''

    def _wait_enter(self):
        line = sys.stdin.readline()          # 끝(EOF)이면 '' → 출발 안 함 (launch 로 켜져 입력이 없을 때 저절로 출발하지 않게)
        if line != '':
            self._go('Enter')

    def _go(self, why):
        if not self.go:
            self.go_t = time.perf_counter()
            self.go_why = why
            self.go = True

    # ------------------------------------------------------------------ 제어
    def _control(self):
        if self.finished:
            return
        pose = self._pose()
        if pose is None:
            if self.start_time is not None:     # 달리다가 위치를 잃으면 바로 정지 (마지막 명령으로 계속 달리지 않게)
                self._stop()
                self.get_logger().warn('위치(map→base_link) 끊김 → 정지 대기', throttle_duration_sec=2.0)
            else:
                self.get_logger().info('map→base_link TF 대기 중...', throttle_duration_sec=2.0)
            return
        x, y, yaw = pose
        self.pose_now = pose
        # 안전: 라이다가 없거나 끊겼으면 움직이지 않는다 (실물)
        if self.last_scan is None or (self.get_clock().now() - self.last_scan) > Duration(seconds=self.scan_timeout):
            self.get_logger().warn(f'{self.scan_topic} 라이다 수신 없음 → 정지 대기', throttle_duration_sec=2.0)
            self._stop()
            return
        if not self.go:                     # 출발 대기: 정지 명령만 (부정출발 방지)
            self._stop()
            if not self.ready_said:
                self.ready_said = True
                print('\n[출발 대기] 준비 완료 (위치·라이다 OK). 조교님 "출발" 에 맞춰 Enter  (멈추기/취소: Ctrl+C)', flush=True)
            return
        ok, why = self._loc_ok()
        if not ok:
            # 위치가 불확실 → 정지 (후진·탈출 복구도 취소). localizer 가 다시 찾으면 저절로 이어서 출발
            self._stop()
            self.recovery_until, self.blocked_since, self.stuck_ref, self.ttc_zero_since = None, None, None, None
            if not self.loc_paused:
                self.loc_paused = True
                self.n_locstop += 1
            self.get_logger().warn(f'{why} → 위치를 다시 찾을 때까지 정지', throttle_duration_sec=1.0)
            return
        if self.loc_paused:
            self.loc_paused = False
            if self.idx is not None:
                self.idx = self._relock(x, y)          # 위치가 크게 바뀌었을 수 있으니 경로 위 자리도 다시
            self.get_logger().info(f'위치 다시 확실 → 이어서 주행 (경로 점 {self.idx})')
        self.progress += self._update_index(x, y)
        # 역주행 감지 (복구 후진 중은 제외)
        if self.recovery_until is None and self.v_cmd >= 0.0:
            t = self.xy[(self.idx + 1) % self.n] - self.xy[self.idx - 1]
            if math.cos(math.atan2(t[1], t[0]) - yaw) < math.cos(math.radians(self.wrong_way_deg)):
                if self.wrong_since is None:
                    self.wrong_since = time.time()
                elif time.time() - self.wrong_since > self.wrong_way_time:
                    self._stop()
                    self.get_logger().warn('역주행 방향 감지 (차가 경로 반대 방향) → 정지. '
                                           'Ctrl+C → 차를 진행 방향으로 놓고 Enter(준비) → Enter(출발)', throttle_duration_sec=2.0)
                    return
            else:
                self.wrong_since = None
        if self.start_time is None:
            self.start_time = self.get_clock().now()
            dt = f' ({self.go_why} 후 {(time.perf_counter() - self.go_t) * 1000:.0f} ms)' if self.go_t else ''
            self.get_logger().info(f'출발! 시작 인덱스 {self.idx}{dt}')
        if time.time() - self.ms_log_t > 30.0 and self.loop_ms:     # RViz 등으로 리모가 느려지는지 볼 수 있게
            ms = np.array(self.loop_ms[-600:])
            self.get_logger().info(f'제어 계산 최근 평균 {ms.mean():.1f} ms / 최대 {ms.max():.1f} ms (주기 {1000.0 / self.rate:.0f} ms'
                                   + (', 느림!' if ms.mean() > 0.5 * 1000.0 / self.rate else ', 여유 있음') + ')')
            self.ms_log_t = time.time()

        if self.laps == 0 and self.total_len > 0:      # 계속 돌 때: 한 바퀴 지날 때마다 랩타임만 출력
            n_lap = int(self.progress // self.total_len)
            if n_lap > self.lap_done:
                now = self.get_clock().now()
                t_prev = self.lap_mark if self.lap_mark is not None else self.start_time
                self.get_logger().info(f'{n_lap}바퀴 완료, 이번 바퀴 {(now - t_prev).nanoseconds / 1e9:.1f} s '
                                       f'(멈추려면 Ctrl+C 또는 ./team6.sh stop)')
                self.lap_mark, self.lap_done = now, n_lap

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
                fwd = getattr(self, 'recovery_v', -1.0) > 0
                if (self._forward_free(self.recovery_steer)[0] >= 0.05 if fwd
                        else self._reverse_clear(self.recovery_steer, 0.08)):   # 가는 쪽 바로 앞 5~8 cm 만 계속 확인
                    self._send(self.recovery_v if fwd else -self.reverse_speed, self.recovery_steer)
                else:                                   # 막힘 → 복구 중단
                    self.recovery_until = None
                    self._send(0.0, 0.0)
                return
            self.recovery_until = None
            self.get_logger().info('후진 복구 끝 → 로컬 경로 다시 생성')

        t0 = time.perf_counter()
        dec = self._decide(x, y, yaw)
        self.loop_ms.append((time.perf_counter() - t0) * 1000.0)
        # 끼임 감시: 전진 명령을 내는데 2.5초 동안 5 cm도 못 움직였으면 막힌 것으로 본다
        now = self.get_clock().now()
        stuck = False
        if (self.stuck_ref is None or math.hypot(x - self.stuck_ref[1], y - self.stuck_ref[2]) > 0.05
                or dec is None or dec[0] < 0.05):      # 멈추라고 한 동안은 끼임 감시 안 함
            self.stuck_ref = (now, x, y)
        elif dec is not None and (now - self.stuck_ref[0]) > Duration(seconds=2.5):
            self.get_logger().warn('전진 명령인데 움직이지 않음 (장애물에 걸림)')
            self.stuck_ref = (now, x, y)
            dec = None
            stuck = True          # 실제로 걸려서 못 움직임 → 기다려도 소용없으니 바로 후진
        # TTC 브레이크만 계속 0 을 내는 경우 (플래너는 '길 있음', TTC 는 '바로 닿음'): 속도 0 이라 위 끼임 감시가 안 걸려
        # 영원히 멈춰 있었다 (12/04 PRO) → ttc_stop_time 넘게 계속되면 걸린 것으로 보고 후진 복구로 넘긴다.
        if dec is not None and self.ttc_zero:
            if self.ttc_zero_since is None:
                self.ttc_zero_since = now
            elif (now - self.ttc_zero_since) > Duration(seconds=self.ttc_stop_time):
                self.get_logger().warn(f'TTC 브레이크로 {self.ttc_stop_time:.1f} s 넘게 멈춤 → 걸린 것으로 보고 후진 복구')
                self.ttc_zero_since = None
                dec = None
                stuck = True
        else:
            self.ttc_zero_since = None
        if dec is None:
            # [레이싱] 후진은 시간 손해가 커서 최소화: 앞 장애물이 reverse_dist(10 cm) 안이거나
            # wait_max 동안 기다려도 안 풀릴 때만 후진. 그 전엔 멈춰서 기다린다 (다른 리모가 비킬 수 있음).
            if self.blocked_since is None:
                self.blocked_since = now
            front = self._front_clearance()
            waited = (now - self.blocked_since).nanoseconds * 1e-9
            if not stuck and front > self.reverse_dist and waited < self.wait_max:
                if waited < 1.0 / self.rate + 1e-3:
                    self.n_wait += 1
                self.get_logger().warn(f'앞이 막힘 (앞 장애물 {front * 100:.0f} cm) → 후진 대신 정지 대기 {waited:.1f} s',
                                       throttle_duration_sec=1.0)
                self._send(0.0, 0.0)
                return
            self.blocked_since = None
            self.n_reverse += 1
            self.recovery_steer = self._choose_reverse_steer(x, y, yaw)
            self.recovery_v = -self.reverse_speed
            if self.recovery_steer is None:
                # [12/09] 앞뒤 모두 막힘: 예전엔 정지 대기만 → 좁은 U턴 한가운데서 영원히 멈춤 (12/07 실차, 12/09 가짜 차 재현).
                #   지금보다 벽에 더 가까워지지 않는 범위에서 가장 멀리 갈 수 있는 조향으로 조금 전진 → 후진과 번갈아 여러 번 꺾어 돎
                esc = self._forward_escape(x, y, yaw)
                if esc is None:
                    self.get_logger().warn('앞뒤 모두 막힘 → 정지 대기', throttle_duration_sec=1.0)
                    self._send(0.0, 0.0)
                    return
                self.recovery_steer, go = esc
                self.recovery_v = self.escape_speed
                self.n_escape += 1
                self.get_logger().warn(f'앞뒤 모두 막힘 → 전진 탈출 {go * 100:.0f} cm (조향 {self.recovery_steer:+.2f})')
                self.recovery_until = self.get_clock().now() + Duration(seconds=go / self.escape_speed)
                self._send(self.escape_speed, self.recovery_steer)
                return
            self.get_logger().warn(f'로컬 경로 없음 → 후진 복구 (조향 {self.recovery_steer:+.2f})')
            self.recovery_until = self.get_clock().now() + Duration(seconds=getattr(self, 'recovery_dur', self.recovery_time))
            self._send(-self.reverse_speed, self.recovery_steer)
            return
        v, steer, kind, d_sel = dec
        self.blocked_since = None
        if kind == 'steer':
            self.n_steer += 1
        if kind != self.kind_prev:
            self.get_logger().info('급회피: 조향 궤적 후보 사용' if kind == 'steer' else '급회피 끝 → 오프셋 경로')
            self.kind_prev = kind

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
        self.ttc_zero = False
        ob, pm, is_obs = self._obstacles(x, y, yaw)
        if len(ob):     # 차체와 가장 가까운 장애물 점 (기록용)
            here = self._box_clearance(np.zeros(1), np.zeros(1), np.zeros(1), ob[is_obs]) if is_obs.any() else 9.0
            self.min_gap = min(self.min_gap, here)
        vel = self._track(ob, pm, is_obs)
        res = self._local_plan(x, y, yaw, ob, pm, is_obs, vel)
        if res is None:
            return None
        kind, a, d_sel, info = res
        if kind == 'steer':
            # 보조 조향 궤적: 좁은 곳을 빠져나가는 중이라 천천히
            clear = info
            scale = min(1.0, max(0.0, (clear - self.margin) / (self.clear_pref - self.margin)))
            v_slow = min(v_target, self.v_avoid) * (0.6 + 0.4 * scale)
            steer = a
            if self.steer_fast:
                # C: 옆 여유가 clear_pref보다 10 cm 이상 넉넉하면 raceline 속도까지, 단 지금 조향의 횡가속도 한계 안
                wide = min(1.0, max(0.0, (clear - self.clear_pref) / 0.10))
                v_turn = math.sqrt(self.a_lat_max * self.wheelbase / max(math.tan(abs(steer)), 1e-3))
                v_slow = max(v_slow, min(v_target, v_turn, v_slow + (v_target - v_slow) * wide))
            v_target = max(self.v_min, v_slow)
            v = max(self.v_min, v_target * (1.0 - 0.3 * abs(steer) / self.max_steer))
        else:
            # [D] local path를 따라 미리 본 허용 속도 (곡률, 장애물 옆 간격)
            v_target = min(v_target, self._preview_speed(a[:len(info)], info))
            if self.s_free is not None:
                # [레이싱] 늦은 브레이크: 막힌 지점 stop_gap 앞에서 a_brake로 설 수 있는 속도까지만
                # 급회피를 시작하는 지점(steer_trigger)에는 v_avoid로 도착, 그 안쪽은 stop_gap 앞에서 정지 가능
                v_late = min(math.sqrt(2.0 * self.a_brake * max(self.s_free - self.stop_gap, 0.0)),
                             math.sqrt(self.v_avoid ** 2 + 2.0 * self.a_brake * max(self.s_free - self.steer_trigger, 0.0)))
                if v_late < v_target:
                    self.n_late += 1
                    self.get_logger().info(f'앞 {self.s_free:.1f} m에서 막힘 → 늦은 브레이크 {v_late:.2f} m/s',
                                           throttle_duration_sec=1.0)
                v_target = max(min(v_target, v_late), 0.0)
            steer, v = self._pure_pursuit(a, x, y, yaw, v_target)
            if v_target <= 0.0:
                v = 0.0
        # [TTC] 지금 명령대로 가면 어디서 닿나 → 그 전에 멈출 수 있는 속도로 제한
        if self.use_ttc and len(pm):
            v_safe = self._ttc_speed(x, y, yaw, v, steer, pm, vel)
            self.ttc_zero = v_safe < 0.05
            if v_safe < v:
                self.ttc_count += 1
                self.get_logger().warn(f'TTC 브레이크: {v:.2f} → {v_safe:.2f} m/s', throttle_duration_sec=1.0)
                v = v_safe
        # [D] 가속만 제한 (감속은 바로 반영)
        v = min(v, max(self.v_cmd, 0.0) + self.a_long_max / self.rate)
        return v, steer, kind, d_sel

    def _ttc_speed(self, x, y, yaw, v, steer, pm, vel):
        """[TTC] 지금 (v, steer)로 굴린 궤적에서 차체가 점에 처음 닿는 거리 s_c (여유 0) → 멈출 수 있는 속도.
        움직이는 점은 그 거리에 도달하는 시각의 위치로 옮겨서 본다."""
        horizon = v * v / (2.0 * self.a_emerg) + 0.3          # 정지거리 + 여유
        s = np.arange(0.05, horizon + 1e-6, 0.05)
        k = math.tan(steer) / self.wheelbase
        th = yaw + k * s
        if abs(k) > 1e-6:
            tx = x + (np.sin(th) - math.sin(yaw)) / k
            ty = y - (np.cos(th) - math.cos(yaw)) / k
        else:
            tx, ty = x + s * math.cos(yaw), y + s * math.sin(yaw)
        tt = np.minimum(s / max(v, 0.2), self.track_horizon)
        d = self._box_dist(tx, ty, th, pm, vel, tt).min(axis=1)
        hit = np.where(d < 0.0)[0]
        if len(hit) == 0:
            return v
        s_c = float(s[hit[0]])
        return math.sqrt(2.0 * self.a_emerg * max(s_c - 0.05, 0.0))

    def _local_plan(self, x, y, yaw, ob, pm, is_obs, vel=None):
        """로컬 경로 생성 (매 주기). 반환 ('offset', 경로(M,2), d, 자세별 장애물 간격(M,)) / ('steer', 조향, 0, 여유) / None.
        1순위 후보: raceline 오프셋 경로. d(s)는 현재 횡오프셋 d0에서 목표 d_t까지 부드럽게(smoothstep) 옮긴 뒤 유지.
        충돌 검사와 경로 비용(여유)은 벽+장애물 모든 점 (벽에 붙지 않게, 기존과 같음).
        [A] 속도 제한(장애물 옆 간격)에만 장애물 점만 쓴다 → 벽 옆에서 쓸데없이 감속하지 않음.
        끝까지 안전한 오프셋 후보가 없을 때만 2순위 후보(S자 조향 궤적, 복귀 목표는 raceline 위)를 쓴다."""
        targets = np.round(np.arange(-self.d_max, self.d_max + 1e-6, self.d_step), 3)
        # [B] 보는 거리: 빠를수록 길게 (local_length ~ local_length_max)
        length = min(self.local_len_max, max(self.local_len, 1.0 + 2.5 * max(self.v_cmd, 0.0)))
        ref, tang, nrm, d0 = self._reference(x, y, length)
        sl = np.arange(len(ref)) * 0.1
        heading = np.arctan2(tang[:, 1], tang[:, 0])
        n_obs = int(is_obs.sum())
        far = np.full(len(ref), 5.0)
        moving = vel is not None and len(vel) and bool(np.any(vel != 0.0))
        # [추적] 각 자세에 도착하는 예상 시각 (움직이는 점을 그 시각 위치로 옮겨 검사)
        tt = np.minimum(sl / max(self.v_cmd, 0.3), self.track_horizon) if moving else None

        # [레이싱] 다가오는 코너의 안쪽 방향 (+1 왼쪽 / -1 오른쪽 / 0 직선). F1처럼 추월은 코너 안쪽을 선호
        cross_t = tang[:-1, 0] * tang[1:, 1] - tang[:-1, 1] * tang[1:, 0]
        k_ahead = float(cross_t.sum()) / max(sl[-1], 1e-6) if len(cross_t) else 0.0
        inside = 0.0 if abs(k_ahead) < 0.3 else math.copysign(1.0, k_ahead)

        # [베르스타펜] 추월 마무리: 차 옆(앞 0.3 m ~ 뒤 0.5 m, 옆 0.5 m 안)에 장애물이 있으면 그쪽으로 차선을 옮기지 않는다
        # (경로 계획은 장애물이 멈춰 있다고 보므로, 나란히 가는 상대 앞으로 일찍 끼어들면 상대가 따라와서 닿을 수 있음)
        side_l = side_r = False
        if self.w_merge > 0.0 and n_obs:
            so = ob[is_obs]
            near = (so[:, 0] > -0.5) & (so[:, 0] < 0.3) & (np.abs(so[:, 1]) < 0.5) & (np.abs(so[:, 1]) > 0.10)
            side_l, side_r = bool((near & (so[:, 1] > 0)).any()), bool((near & (so[:, 1] < 0)).any())

        def evaluate(use_motion):
            """후보마다 (끝까지 비었나, 비용, 경로, d, 자세별 장애물 간격, 막힌 거리) 중 최선.
            끝까지 빈 후보가 있으면 그중 비용 최소. 없으면 '가장 멀리까지 빈' 후보(비용에 w_block)."""
            best = None
            for d_t in targets:
                # 옮기는 양이 클수록 길게 (smoothstep 최대 곡률 6·Δd/T² ≤ 1.5 → LIMO가 돌 수 있게)
                base = max(self.trans_min, math.sqrt(4.0 * abs(d_t - d0)))
                scales = self.trans_scales if abs(d_t - d0) > 0.05 else [1.0]   # 옮길 게 없으면 모양 1개
                for sc in scales:
                    trans = base * sc
                    r = np.clip(sl / trans, 0.0, 1.0)
                    d = d0 + (d_t - d0) * (3 * r ** 2 - 2 * r ** 3)       # smoothstep
                    path = ref + nrm * d[:, None]
                    gap, gap_all = far, far
                    s_free, full = float(sl[-1]), True
                    if len(pm):
                        # 지금 차 위치부터 전부 검사 (옆에 붙은 장애물도 보이게)
                        if use_motion:
                            dist = self._box_dist(path[:, 0], path[:, 1], heading, pm, vel, tt)
                        else:
                            dist = self._box_dist(path[:, 0], path[:, 1], heading, pm)  # (자세, 점)
                        dmin = dist.min(axis=1)
                        # 닿는 기준은 벽·장애물 모두 margin. pass_margin은 아래 비용으로만 (B: 넓은 틈이 있으면 그쪽, 틈이 하나뿐이면 그대로 통과)
                        blocked = dmin < self._margins(sl[:len(dmin)], float(dmin[0]))
                        if d_t == 0.0 and sc == scales[0]:
                            self.raceline_blocked = bool(blocked.any())
                        if blocked.any():
                            # [레이싱] 예전: 어디든 막히면 후보 버림 → 2 m 앞 장애물에도 0.25 m/s 보조 모드로 떨어졌다.
                            # 지금: 막힌 지점 앞까지만 쓰고, 그 앞 stop_gap에서 설 수 있는 속도로만 줄인다 (늦은 브레이크).
                            kb = int(np.argmax(blocked))
                            if kb < 2:
                                continue
                            s_free, full = float(sl[kb]), False
                            dist, dmin = dist[:kb], dmin[:kb]
                        gap_all = dmin                                                  # 벽 포함 (경로 비용용)
                        if n_obs:
                            gap = dist[:, is_obs].min(axis=1)                         # 자세별 장애물 간격 (속도 제한용, 벽 제외)
                        else:
                            gap = far[:len(dmin)]
                    clear = float(gap_all.min())
                    cost = (self.w_offset * abs(d_t) + self.w_change * abs(d_t - self.d_prev)
                            + self.w_clear * max(0.0, self.clear_pref - clear) / self.clear_pref)
                    # [베르스타펜] B: 장애물 옆을 margin+pass_margin보다 가깝게 지나는 만큼 비용 (막지는 않음)
                    if self.pass_margin > 0.0 and n_obs:
                        cost += self.w_pass * max(0.0, self.margin + self.pass_margin - float(gap.min())) / self.pass_margin
                    # 추월 마무리: 옆 차가 있는 쪽(왼쪽 = d 증가)으로 옮기는 후보에 비용
                    if (side_l and d_t - self.d_prev > 0.05) or (side_r and d_t - self.d_prev < -0.05):
                        cost += self.w_merge
                    # [레이싱] F1 '한 번만 움직이기': 피하던 방향을 반대쪽으로 바꾸지 않게 (지그재그 방지)
                    if self.d_prev * d_t < -1e-6:
                        cost += self.w_side
                    # [레이싱] 코너 안쪽 추월 선호 (바깥쪽으로 비키는 만큼 비용)
                    if inside != 0.0:
                        cost += self.w_inside * max(0.0, -inside * d_t)
                    if not full:
                        cost += self.w_block * (float(sl[-1]) - s_free)
                    if self.w_speed > 0.0:        # [B] 이 경로로 낼 수 있는 속도가 낮으면 비용
                        cost += self.w_speed * (1.0 - min(self._preview_speed(path[:len(gap)], gap), self.v_max) / self.v_max)
                    key = (0 if full else 1, cost)
                    if best is None or key < best[0]:
                        best = (key, path, float(d_t), gap, s_free, full)
            return best

        best = evaluate(moving)
        if moving and (best is None or not best[5]):
            # 움직이는 리모 예측 때문에 막혔으면 지금 위치 기준으로도 보고 더 나은 쪽
            b2 = evaluate(False)
            if b2 is not None and (best is None or b2[0] < best[0]):
                best = b2
        self.s_free = None
        # [레이싱] 한 번 급회피를 시작하면 앞이 확실히 트일 때까지 밀고 간다 (급회피↔오프셋을 오가다 멈추면 뒤차에 받힘)
        trig = (self.corner_trigger if (self.corner_follow and inside != 0.0) else self.steer_trigger)
        trig += self.steer_hold if self.kind_prev == 'steer' else 0.0
        if best is None or (not best[5] and best[4] < trig):
            # 막힌 곳이 코앞(steer_trigger 안) → 급회피 후보: 조향 궤적 (복귀 목표는 막힌 구간 뒤 raceline 위)
            res = self._steer_candidates(x, y, yaw, ob, is_obs)
            if res is not None:
                steer, traj, clear = res
                self.d_prev = 0.0
                self._publish_local(traj)
                return 'steer', steer, 0.0, clear
            if best is None or best[4] <= self.stop_gap:
                return None
        _, path, d_sel, gap, s_free, full = best
        if not full:
            self.s_free = s_free
        self.d_prev = d_sel
        self._publish_local(path)
        return 'offset', path, d_sel, gap

    def _preview_speed(self, path, gap):
        """[D] local path 위 각 지점(0.1 m 간격)의 허용 속도 = min(곡률 제한, 장애물 옆 간격 제한).
        지금 낼 수 있는 속도 = 그 지점까지 a_brake로 감속해서 맞출 수 있는 속도 중 최솟값."""
        n = len(path)
        k = np.zeros(n)
        j = np.arange(3, n - 3)
        if len(j):
            a, b, c = path[j - 3], path[j], path[j + 3]
            ab, bc, ac = np.hypot(*(b - a).T), np.hypot(*(c - b).T), np.hypot(*(c - a).T)
            cross = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
            k[j] = 2 * np.abs(cross) / np.maximum(ab * bc * ac, 1e-9)
        v_curv = np.sqrt(self.a_lat_max / np.maximum(k, 1e-6))
        if self.use_gap_speed:
            ratio = np.clip((gap - self.margin) / (self.gap_full - self.margin), 0.0, 1.0)
            v_gap = self.v_gap_min + (self.v_max - self.v_gap_min) * ratio
            v_curv = np.minimum(v_curv, v_gap)
        v_allow = np.minimum(v_curv, self.v_max)
        s = np.arange(n) * 0.1
        return float(np.min(np.sqrt(v_allow ** 2 + 2.0 * self.a_brake * s)))

    def _steer_candidates(self, x, y, yaw, ob, is_obs):
        """보조 후보: 조향 11×11 S자 궤적을 차체 사각형으로 충돌 검사하고, 막힌 raceline 구간 뒤의
        복귀 목표에 가장 잘 가는 궤적을 고른다. 반환 (첫 조향, 궤적(map 좌표), 여유) 또는 None."""
        sel = np.hypot(ob[:, 0], ob[:, 1]) < self.dwa_dist + 0.8 if len(ob) else np.zeros(0, dtype=bool)
        obs = ob[sel]
        goal = self._rejoin_target(x, y, yaw, ob[sel & is_obs] if len(ob) else ob)   # [A] 복귀점은 장애물만 보고
        steers = np.linspace(-self.max_steer, self.max_steer, 11)
        here = self._box_clearance(np.zeros(1), np.zeros(1), np.zeros(1), obs) if len(obs) else 5.0
        best = None
        # 1.6 m 궤적이 전부 막히면 더 짧은 궤적으로 다시 찾는다 (좁은 코너에서 조금씩 전진)
        for dist in (self.dwa_dist, 1.0, 0.6):
            d1 = min(0.5, dist / 2)
            for s1 in steers:
                for s2 in steers:
                    tx, ty, th = self._rollout(s1, s2, d1, 0.1, dist)
                    if len(obs):
                        pc = self._box_clearance(tx, ty, th, obs, per_pose=True)
                        if (pc < self._margins(np.arange(1, len(pc) + 1) * 0.1, here)).any():
                            continue
                        clear = float(pc.min())
                    else:
                        clear = 5.0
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

    def _pure_pursuit(self, local, x, y, yaw, v_target):
        ld = min(self.ld_min + self.ld_gain * v_target, self.ld_max)
        # local path 위에서 로봇과 가장 가까운 점부터 ld만큼 앞의 점
        # (12/06 가짜 차 시험: 뒷바퀴축 기준·명령 지연 보상은 오히려 벽 여유가 줄어 넣지 않음)
        i0 = int(np.argmin(np.hypot(local[:, 0] - x, local[:, 1] - y)))
        j = min(i0 + int(round(ld / 0.1)), len(local) - 1)
        gx, gy = local[j]
        dx, dy = gx - x, gy - y
        lx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
        ly = math.sin(-yaw) * dx + math.cos(-yaw) * dy
        alpha = math.atan2(ly, lx)
        steer = math.atan2(2.0 * self.wheelbase * math.sin(alpha), max(math.hypot(lx, ly), 1e-3))
        steer = max(-self.max_steer, min(self.max_steer, steer))
        # [D] 지금 조향으로 도는 곡률의 횡가속도 한계 (예전: 핸들 각도에 비례해 최대 50% 감속 → 코너 이중 감속)
        k_cmd = abs(math.tan(steer)) / self.wheelbase
        v = min(v_target, math.sqrt(self.a_lat_max / max(k_cmd, 1e-6)))
        # 늦은 브레이크가 v_min 보다 낮게 원하면 그대로 (예전: 항상 v_min 이상 → 막힌 곳으로 0.12 m/s 로 다가감)
        return steer, (max(self.v_min, v) if v_target >= self.v_min else max(v, 0.0))

    def _rollout(self, s1, s2, d1, ds, dist):
        """앞 d1[m]는 조향 s1, 나머지는 s2로 가는 궤적 (base_link 기준 x, y, heading).
        dist가 음수면 후진 궤적."""
        sign = -1.0 if dist < 0 else 1.0
        n = max(1, int(abs(dist) / ds))
        ds = sign * ds
        k = np.where(np.arange(n) * abs(ds) < d1, math.tan(s1), math.tan(s2)) / self.wheelbase
        th = np.cumsum(k * ds)
        return np.cumsum(np.cos(th) * ds), np.cumsum(np.sin(th) * ds), th

    def _box_dist(self, tx, ty, th, obs, vel=None, tt=None):
        """궤적 자세(P)마다 차체 사각형과 점(N) 사이 거리 (P,N) [m]. 음수면 사각형 안(충돌).
        vel(N,2)·tt(P,)가 있으면 점을 자세별 도착 시각 위치(점 + 속도·시각)로 옮겨서 잰다."""
        dx = obs[None, :, 0] - tx[:, None]
        dy = obs[None, :, 1] - ty[:, None]
        if vel is not None and tt is not None:
            dx = dx + vel[None, :, 0] * tt[:, None]
            dy = dy + vel[None, :, 1] * tt[:, None]
        c, s = np.cos(th)[:, None], np.sin(th)[:, None]
        off = 0.5 * self.front_ext                       # 범퍼 때문에 사각형 중심이 앞으로 off 만큼
        lx = np.abs(c * dx + s * dy - off) - (self.half_len + off)   # 차체 좌표로 옮긴 뒤 사각형 밖으로 얼마나 떨어졌나
        ly = np.abs(-s * dx + c * dy) - self.half_wid
        outside = np.hypot(np.maximum(lx, 0), np.maximum(ly, 0))
        inside = np.minimum(np.maximum(lx, ly), 0)
        return outside + inside

    def _margins(self, s, here):
        """경로 위 거리 s[m]별 필요한 여유. 처음 start_relax 동안은 지금 여유(here)보다 0.5 cm 이상 가까워지지만 않으면 됨."""
        relaxed = min(self.margin, max(here - 0.005, 0.0))
        return np.where(np.asarray(s) < self.start_relax, relaxed, self.margin)

    def _box_clearance(self, tx, ty, th, obs, per_pose=False):
        """궤적 위 각 자세에서 차체 사각형과 장애물 점 사이 최소 여유[m]. 음수면 사각형 안(충돌).
        per_pose=True면 자세별 여유 배열을 돌려준다."""
        d = self._box_dist(tx, ty, th, obs)
        return d.min(axis=1) if per_pose else float(d.min())

    def _front_clearance(self):
        """차체 앞쪽(앞 범퍼 너머, 차폭 안) 라이다 점까지 거리 [m]. 없으면 9."""
        obs = self.scan_pts if self.scan_pts is not None else np.empty((0, 2))
        if not len(obs):
            return 9.0
        front = self.half_len + self.front_ext           # 범퍼 앞끝
        sel = (obs[:, 0] > front - 0.02) & (np.abs(obs[:, 1]) < self.half_wid + 0.05)
        if not sel.any():
            return 9.0
        return float(np.min(obs[sel, 0]) - front)

    def _reverse_clear(self, steer, dist=0.35):
        """조향 steer로 dist[m] 후진했을 때 뒤쪽이 비어 있나 (base_link 기준으로 검사)."""
        obs = self.scan_pts if self.scan_pts is not None else np.empty((0, 2))
        if not len(obs):
            return True
        tx, ty, th = self._rollout(steer, steer, 1.0, 0.05, -dist)
        here = self._box_clearance(np.zeros(1), np.zeros(1), np.zeros(1), obs)
        pc = self._box_clearance(tx, ty, th, obs, per_pose=True)
        if not (pc >= self._margins(np.arange(1, len(pc) + 1) * 0.05, here)).all():
            return False
        # [12/06] 라이다가 못 보는 뒤쪽은 매핑 때 저장한 벽 지도로 검사 (예전: 안 보이면 '비었다'고 보고 후진)
        if self.occ_map is not None and self.pose_now is not None:
            x, y, yaw = self.pose_now
            c, s = math.cos(yaw), math.sin(yaw)
            m = self.margin
            ex = np.linspace(-self.half_len - m, 0.0, 6)            # 차 뒤 절반 테두리 (+ 여유)
            ey = np.linspace(-self.half_wid - m, self.half_wid + m, 5)
            bx = np.r_[ex, ex, np.full(5, -self.half_len - m)]
            by = np.r_[np.full(6, self.half_wid + m), np.full(6, -self.half_wid - m), ey]
            # 지금 자세(0)도 같이 검사해서, 지금보다 벽 칸에 더 많이 걸리는 후진만 거절 (옆벽에 붙은 채 빠져나오는 건 허용)
            px, py, pt = np.r_[0.0, tx], np.r_[0.0, ty], np.r_[0.0, th]
            ct, st = np.cos(pt)[:, None], np.sin(pt)[:, None]
            qx, qy = px[:, None] + ct * bx - st * by, py[:, None] + st * bx + ct * by
            mx, my = x + c * qx - s * qy, y + s * qx + c * qy
            col = np.floor((mx - self.wall_ox) / self.wall_res).astype(int)
            row = np.floor((my - self.wall_oy) / self.wall_res).astype(int)
            h, w = self.occ_map.shape
            ok = (row >= 0) & (row < h) & (col >= 0) & (col < w)
            hit = np.zeros(row.shape, bool)
            hit[ok] = self.occ_map[row[ok], col[ok]]
            n_hit = hit.sum(axis=1)
            if (n_hit[1:] > n_hit[0]).any():
                return False
        return True

    def _choose_reverse_steer(self, x, y, yaw):
        """후진하면서 앞머리가 global path 1.5 m 앞 점 쪽으로 돌도록 조향을 고른다.
        (후진할 땐 핸들을 반대로 꺾어야 앞머리가 그쪽으로 돈다) 뒤가 다 막혔으면 None."""
        (gx, gy), _ = self._point_ahead(1.5)
        gyb = math.sin(-yaw) * (gx - x) + math.cos(-yaw) * (gy - y)   # 목표의 로봇 기준 좌우 위치
        want = -math.copysign(1.0, gyb) if abs(gyb) > 0.05 else 0.0
        # [12/06] 실제로 후진할 거리(속도 × 시간)로 검사하고, 안 되면 절반만 후진 (예전: 항상 0.35 m 로 검사 →
        #   뒤 20 cm 안에 벽이 있으면 18 cm 후진도 못 하고 '앞뒤 모두 막힘'으로 멈춤)
        plan = self.reverse_speed * self.recovery_time
        for dist in (plan, 0.5 * plan, min(0.08, plan)):     # [12/09] 8 cm 도 시도 (벽에 바짝 붙은 U턴 안)
            for steer in (want * self.max_steer, want * 0.5 * self.max_steer, 0.0,
                          -want * 0.5 * self.max_steer):
                if self._reverse_clear(steer, dist + 0.03):
                    self.recovery_dur = dist / max(self.reverse_speed, 1e-3)
                    return steer
        return None

    def _forward_free(self, steer, dist=0.4):
        """조향 steer 로 앞으로 가면 처음 막히는 곳까지 거리 [m] (지금보다 벽에 더 가까워지지 않는 한 OK), 지금 여유"""
        obs = self.scan_pts if self.scan_pts is not None else np.empty((0, 2))
        if not len(obs):
            return 0.0, 0.0
        here = float(self._box_clearance(np.zeros(1), np.zeros(1), np.zeros(1), obs))
        tx, ty, th = self._rollout(steer, steer, 1.0, 0.05, dist)
        pc = self._box_clearance(tx, ty, th, obs, per_pose=True)
        ok = pc >= np.minimum(self.margin, max(here - 0.005, 0.0))
        n = len(ok) if ok.all() else int(np.argmin(ok))
        return n * 0.05, here

    def _forward_escape(self, x, y, yaw):
        """앞뒤 모두 막혔을 때 전진할 조향과 거리. 갈 수 있는 거리가 가장 긴 조향 (비슷하면 경로 쪽). 8 cm 도 못 가면 None"""
        (gx, gy), _ = self._point_ahead(1.0)
        gyb = math.sin(-yaw) * (gx - x) + math.cos(-yaw) * (gy - y)
        best = None
        for steer in np.linspace(-self.max_steer, self.max_steer, 9):
            free, _ = self._forward_free(float(steer))
            val = free + 0.03 * (1.0 if steer * gyb > 0 else 0.0)      # 경로 쪽으로 꺾는 걸 조금 선호
            if best is None or val > best[0]:
                best = (val, float(steer), free)
        if best is None or best[2] < 0.08:
            return None
        return best[1], min(best[2] - 0.03, 0.25)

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

    def _steer_cmd(self, steer):
        """원하는 실제 조향 → 보낼 명령 (조향 보정). 정지 명령(0)에는 trim 을 넣지 않는다."""
        if steer == 0.0 and self.v_cmd == 0.0:
            return 0.0
        s = steer / self.steer_scale + self.steer_trim
        return max(-self.steer_cmd_max, min(self.steer_cmd_max, s))

    def _send(self, v, steer):
        self.v_cmd = float(v)
        steer = self._steer_cmd(float(steer))
        if self.cmd_pub is not None:
            cmd = AckermannDrive()
            cmd.speed = float(v)
            cmd.steering_angle = float(steer)     # 후진(v<0)일 때도 steer 그대로 (시뮬 어댑터와 같은 규칙)
            self.cmd_pub.publish(cmd)
        if self.tw_pub is not None:               # 같은 명령을 Twist 로 (리모가 /cmd_vel 을 듣는 경우)
            cmd = Twist()
            cmd.linear.x = float(v)
            cmd.angular.z = float(v * math.tan(steer) / self.wheelbase)
            self.tw_pub.publish(cmd)

    def _stop(self):
        self._send(0.0, 0.0)

    def _finish(self):
        self.finished = True
        for _ in range(5):
            self._stop()
        now = self.get_clock().now()
        lap_c = (self.cross_time - self.start_time).nanoseconds / 1e9
        lap_f = (now - self.start_time).nanoseconds / 1e9
        self.get_logger().info(f'완주! 진행 거리 {self.progress:.1f} m, 랩타임 {lap_c:.1f} s '
                               f'(차 중심 출발선 통과) / {lap_f:.1f} s (차 전체 통과)')
        if self.loop_ms:
            ms = np.array(self.loop_ms)
            self.get_logger().info(f'장애물 최소 간격(라이다 기준) {self.min_gap * 100:.1f} cm, 제어 계산 평균 {ms.mean():.1f} ms '
                                   f'/ 최대 {ms.max():.1f} ms (주기 {1000.0 / self.rate:.0f} ms), '
                                   f'TTC 감속 {self.ttc_count}회, 움직이는 장애물 감지 {self.n_moving_log}회')
            self.get_logger().info(f'늦은 브레이크 {self.n_late / self.rate:.1f} s, 급회피 {self.n_steer / self.rate:.1f} s, '
                                   f'후진 대신 대기 {self.n_wait}회, 후진 {self.n_reverse}회, 전진 탈출 {self.n_escape}회, SLAM 튐 무시 {self.n_jump}회, 경로 다시 찾음 {self.n_relock}회, 위치 불확실 정지 {self.n_locstop}회')


def main():
    # rclpy 기본 Ctrl+C 처리는 먼저 ROS를 꺼 버려서 정지 명령을 못 보냄 → 직접 처리해서 꺼지기 전에 정지 명령을 보낸다.
    # SSH가 끊길 때(SIGHUP)와 launch가 끌 때(SIGTERM)도 같은 식으로 멈춘다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RacelinePursuit()

    def _hard_exit():
        # 안전장치: 종료 신호 뒤 2초 안에 안 꺼지면(신호가 어딘가에서 묻힘) 정지 명령을 보내고 강제 종료.
        # 12/06 가짜 차 시험에서 timeout 의 SIGTERM 뒤에도 48분 동안 계속 달린 일이 한 번 있었음 (재현은 안 됨)
        try:
            node.finished = True          # 주행 루프(_control)가 더는 명령을 안 내게 먼저 막고
            time.sleep(0.1)
            for _ in range(5):            # 그다음 정지 명령 (섞이지 않게)
                node._stop()
                time.sleep(0.02)
        finally:
            os._exit(0)

    def _quit(*_):
        if not getattr(_quit, 'armed', False):
            _quit.armed = True
            t = threading.Timer(2.0, _hard_exit)
            t.daemon = True
            t.start()
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _quit)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        if rclpy.ok():
            for _ in range(5):
                node._stop()
                time.sleep(0.02)
            node.get_logger().info('종료 → 정지 명령 보냄')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
