#!/usr/bin/env python3
"""조향 보정값 측정: 일정한 조향으로 짧게 돌아서 '실제로 몇 rad 꺾였는지' 재고 steer_scale / steer_trim 을 알려준다.

원리: 실제 곡률 κ = (방향 변화) / (이동 거리)  →  실제 조향 = atan(축거 × κ)
      위치·방향은 SLAM 의 map→base_link 로 잰다 (라이다로 보정된 값이라 리모 드라이버 odom 버그와 상관없음).
      왼쪽·오른쪽을 각각 재서  실제 = scale × (명령 − trim)  을 푼다.

사용 (map 또는 start 로 SLAM 이 켜져 있고, 주행은 꺼진 상태에서):
  ./team6.sh calib                       # 기본: 조향 0.30, 속도 0.25 m/s, 4초씩 왼쪽 → 오른쪽
  ./team6.sh calib --steer 0.45          # 최대 근처도 재 볼 때
  (직접) python3 calib_steer.py --output ackermann|twist|both

필요한 공간: 차 앞쪽으로 1.5 m, 옆으로 1 m 정도 빈 곳. 앞 0.35 m 안에 물체가 보이면 바로 멈춘다.
Ctrl+C = 정지 명령 보내고 끝.
"""
import argparse
import math
import signal
import sys
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

try:
    from ackermann_msgs.msg import AckermannDrive
except ImportError:        # ackermann_msgs 가 없으면 → twist 만
    AckermannDrive = None


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Calib:
    def __init__(self, a):
        self.a = a
        self.n = rclpy.create_node('calib_steer')
        self.ack = self.tw = None
        if a.output in ('ackermann', 'both') and AckermannDrive is not None:
            self.ack = self.n.create_publisher(AckermannDrive, '/limo/ack_cmd', 10)
        if a.output in ('twist', 'both'):
            self.tw = self.n.create_publisher(Twist, '/cmd_vel', 10)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self.n)
        self.front = None
        self.n.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, m):
        r = np.asarray(m.ranges, float)
        ang = m.angle_min + np.arange(r.size) * m.angle_increment
        ok = np.isfinite(r) & (r > 0.15) & (np.abs(ang) < math.radians(25))   # 0.15 m 안 = 자기 차체(범퍼)
        self.front = float(r[ok].min()) if ok.any() else 9.0

    def send(self, v, steer):
        if self.ack is not None:
            m = AckermannDrive()
            m.speed, m.steering_angle = float(v), float(steer)
            self.ack.publish(m)
        if self.tw is not None:
            m = Twist()
            m.linear.x = float(v)
            m.angular.z = float(v * math.tan(steer) / self.a.wheelbase)
            self.tw.publish(m)

    def stop(self):
        for _ in range(10):
            self.send(0.0, 0.0)
            time.sleep(0.03)

    def pose(self):
        for frame in (self.a.frame, 'odom'):
            try:
                t = self.buf.lookup_transform(frame, 'base_link', Time(), timeout=Duration(seconds=0.0))
                return frame, t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
            except Exception:   # noqa: BLE001
                continue
        return None

    def spin(self, sec):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def run(self, steer):
        """steer 명령으로 a.time 초 주행 → 실제 조향(rad) 또는 None."""
        a = self.a
        pts = []
        t0 = time.monotonic()
        nxt = t0
        while True:
            now = time.monotonic()
            if now - t0 > a.time:
                break
            rclpy.spin_once(self.n, timeout_sec=0.005)
            if now < nxt:
                continue
            nxt = now + 0.05                                  # 20 Hz
            if self.front is not None and self.front < a.stop_dist:
                self.stop()
                print(f'  ! 앞 {self.front:.2f} m 에 물체 → 정지. 넓은 곳으로 옮겨서 다시', flush=True)
                return None
            self.send(a.speed, steer)
            if now - t0 >= a.settle:                          # 조향·속도가 자리 잡은 뒤부터 기록
                p = self.pose()
                if p is not None:
                    pts.append(p)
        self.stop()
        self.spin(0.8)
        if len(pts) < 10:
            print('  ! 위치(TF)를 거의 못 받음 → SLAM(map) 이 켜져 있는지 확인', flush=True)
            return None
        frame = pts[-1][0]
        P = np.array([p[1:] for p in pts if p[0] == frame])
        ds = np.hypot(*np.diff(P[:, :2], axis=0).T).sum()
        dyaw = np.unwrap(P[:, 2])[-1] - np.unwrap(P[:, 2])[0]
        if ds < 0.3:
            print(f'  ! {ds:.2f} m 밖에 안 움직임 → 차가 안 움직였거나(control_mode 1?) 위치가 안 바뀜', flush=True)
            return None
        kappa = dyaw / ds
        actual = math.atan(a.wheelbase * kappa)
        print(f'  명령 {steer:+.3f} rad → 이동 {ds:.2f} m, 방향 {math.degrees(dyaw):+.0f}°, '
              f'회전반경 {abs(1 / kappa) if abs(kappa) > 1e-3 else float("inf"):.2f} m, 실제 조향 {actual:+.3f} rad '
              f'(배율 {actual / steer:.3f}, 기준 {frame})', flush=True)
        return actual


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--steer', type=float, default=0.30, help='측정할 조향 명령 [rad]')
    ap.add_argument('--speed', type=float, default=0.25, help='측정 속도 [m/s]')
    ap.add_argument('--time', type=float, default=4.0, help='한 번 주행 시간 [s]')
    ap.add_argument('--settle', type=float, default=1.0, help='처음 이 시간은 기록 안 함 [s]')
    ap.add_argument('--output', default='both', choices=['both', 'ackermann', 'twist'])
    ap.add_argument('--wheelbase', type=float, default=0.20)
    ap.add_argument('--frame', default='map', help='위치 기준 프레임 (SLAM 이 꺼져 있으면 odom 으로 대신 잼)')
    ap.add_argument('--stop-dist', type=float, default=0.35)
    ap.add_argument('--yes', action='store_true', help='Enter 확인 없이 바로 (시험용)')
    ap.add_argument('--save', default='', help='결과를 이 파일에 저장 (team6.sh 가 리모별로 자동 적용). 이상한 값이면 저장 안 함')
    a = ap.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    c = Calib(a)
    res = {}
    try:
        c.spin(1.5)
        p = c.pose()
        if p is None:
            print('[X] map→base_link / odom→base_link 둘 다 없음 → bringup 과 SLAM(map) 을 먼저 켜세요')
            return
        if p[0] != a.frame:
            print(f'[!] {a.frame} 프레임이 없어 {p[0]} 로 잽니다 (바퀴 odom 이라 덜 정확)')
        print(f'[조향 측정] 명령 ±{a.steer} rad, {a.speed} m/s, {a.time} s씩. 출력 {a.output}. '
              f'앞쪽 1.5 m·옆 1 m 를 비우고, 한 명은 리모컨(비상정지) 대기.', flush=True)
        for name, s in (('왼쪽', +a.steer), ('오른쪽', -a.steer)):
            if not a.yes:
                input(f'\n[{name}] 차를 빈 곳에 두고 Enter (그만: Ctrl+C) : ')
            print(f'[{name}] 주행 중...', flush=True)
            r = c.run(s)
            if r is None:
                return
            res[name] = (s, r)
    except (KeyboardInterrupt, EOFError):
        print('\n중단', flush=True)
    finally:
        c.stop()
        c.n.destroy_node()
        rclpy.try_shutdown()

    if len(res) == 2:
        (cl, al), (cr, ar) = res['왼쪽'], res['오른쪽']
        scale = (al - ar) / (cl - cr)                       # 실제 = scale × (명령 − trim)
        trim = cl - al / scale if scale > 1e-3 else 0.0
        trim = (trim + (cr - ar / scale)) / 2 if scale > 1e-3 else 0.0
        print('\n================ 결과 ================')
        print(f' steer_scale = {scale:.3f}   (1보다 작으면 명령보다 덜 꺾임)')
        print(f' steer_trim  = {trim:+.4f} rad (+ 면 직진할 때 오른쪽으로 쏠림 → 왼쪽으로 보정)')
        ok = 0.25 < scale < 1.6 and abs(trim) < 0.15        # 12/07 팀 PRO 실측 0.38~0.42 도 정상 범위
        if not ok:
            print(' [!] 배율이 너무 이상함 → 미끄러졌거나 SLAM 이 튀었을 수 있음. 한 번 더 재 보세요')
        if a.save:
            if ok:
                with open(a.save, 'w') as f:
                    f.write(f'steer_scale {scale:.3f}\nsteer_trim {trim:+.4f}\n'
                            f'measured {time.strftime("%Y-%m-%d %H:%M")} steer {a.steer} speed {a.speed}\n')
                print(f' 저장: {a.save} → 이 리모에서 start/drive/race 가 자동으로 씀')
            else:
                print(' 이상한 값이라 저장 안 함 (기존 값·기본값 그대로)')
        print(' 주행에 넣기 (보정이 들어간 주행 코드에서):')
        print(f'   start extra:="-p steer_scale:={scale:.3f} -p steer_trim:={trim:+.4f}"')
        print('=====================================')


if __name__ == '__main__':
    main()
