#!/usr/bin/env python3
"""주행 중 글로벌 패스(레이싱 라인)를 얼마나 잘 따라가는지 숫자로 본다. 주행은 건드리지 않음(보기만).

  ./team6.sh track            (또는 python3 track_check.py [경로 csv])
  start / drive 로 달리는 동안 다른 터미널에서 켜 둔다. Ctrl+C 로 끄면 전체 요약.

매 1초:  경로 이탈 +4.2 cm (왼쪽) | 최근 1초 최대 6.1 cm | 방향 차이 +3° | 진행 37%
바퀴마다: 평균·최대 이탈, 5 cm / 10 cm 안에 있던 비율, 가장 많이 벗어난 곳(지도 좌표)

주의: 차 위치는 SLAM 이 계산한 map→base_link 다. SLAM 이 틀리면 숫자도 틀린다 →
      RViz 에서 라이다 점이 지도 벽과 겹치는지 같이 볼 것.
"""
import csv
import math
import os
import signal
import sys
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))


def load_path(p):
    pts = []
    with open(p) as f:
        for row in csv.reader(f):
            if row and not row[0].strip().startswith('#'):
                pts.append((float(row[0]), float(row[1])))
    xy = np.array(pts)
    if len(xy) > 1 and np.hypot(*(xy[0] - xy[-1])) < 1e-3:
        xy = xy[:-1]
    return xy


class Checker:
    def __init__(self, xy):
        self.a = xy
        self.b = np.roll(xy, -1, axis=0)
        self.seg = self.b - self.a
        self.len2 = np.maximum((self.seg ** 2).sum(axis=1), 1e-12)
        self.s = np.concatenate([[0.0], np.cumsum(np.sqrt(self.len2))])
        self.total = float(self.s[-1])

    def query(self, x, y, yaw):
        """(부호 있는 이탈 m, + = 경로 왼쪽), 방향 차이 rad, 경로상 거리 s, 가장 가까운 점"""
        p = np.array([x, y])
        t = np.clip(((p - self.a) * self.seg).sum(axis=1) / self.len2, 0.0, 1.0)
        q = self.a + self.seg * t[:, None]
        d = np.hypot(*(p - q).T)
        i = int(np.argmin(d))
        tx, ty = self.seg[i] / math.sqrt(self.len2[i])
        side = tx * (y - q[i, 1]) - ty * (x - q[i, 0])
        e = math.copysign(float(d[i]), side)
        dh = math.atan2(math.sin(yaw - math.atan2(ty, tx)), math.cos(yaw - math.atan2(ty, tx)))
        return e, dh, float(self.s[i] + t[i] * math.sqrt(self.len2[i])), q[i]


def summary(title, E, P):
    if not E:
        return
    a = np.abs(np.array(E)) * 100
    k = int(np.argmax(a))
    print(f'  [{title}] 평균 {a.mean():.1f} cm · 최대 {a.max():.1f} cm · 5 cm 안 {np.mean(a <= 5) * 100:.0f}% · '
          f'10 cm 안 {np.mean(a <= 10) * 100:.0f}% · 가장 많이 벗어난 곳 (x={P[k][0]:.2f}, y={P[k][1]:.2f}) '
          f'{"왼쪽" if E[k] > 0 else "오른쪽"}으로 {a[k]:.1f} cm', flush=True)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else os.path.join(HERE, 'q1_raceline_real.csv')
    if not os.path.exists(path):
        sys.exit(f'경로 파일이 없음: {path} (먼저 매핑)')
    ck = Checker(load_path(path))
    rclpy.init()
    signal.signal(signal.SIGINT, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    n = rclpy.create_node('track_check')
    buf = Buffer()
    TransformListener(buf, n)
    print(f'[track] 경로 {path} ({ck.total:.1f} m). 주행 중 경로 이탈을 1초마다 표시 (+ = 경로 왼쪽). Ctrl+C = 요약',
          flush=True)
    allE, allP, lapE, lapP = [], [], [], []
    win, last_print, last_s, lap = [], time.time(), None, 1
    moving_ref = None
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.1)
            try:
                t = buf.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.0))
            except Exception:      # noqa: BLE001
                if time.time() - last_print > 2.0:
                    print('  map→base_link 대기 중 (SLAM 켜져 있나요?)', flush=True)
                    last_print = time.time()
                continue
            if (n.get_clock().now() - Time.from_msg(t.header.stamp)) > Duration(seconds=1.0):
                continue                                   # 오래된 위치는 안 씀
            q = t.transform.rotation
            x, y = t.transform.translation.x, t.transform.translation.y
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            # 멈춰 있을 때는 기록 안 함 (출발 전·정지 대기가 평균을 흐리지 않게)
            if moving_ref is not None and math.hypot(x - moving_ref[0], y - moving_ref[1]) < 0.02:
                continue
            moving_ref = (x, y)
            e, dh, s, near = ck.query(x, y, yaw)
            win.append(e)
            allE.append(e); allP.append((x, y)); lapE.append(e); lapP.append((x, y))
            if last_s is not None and last_s > 0.8 * ck.total and s < 0.2 * ck.total:   # 출발선 지남
                summary(f'{lap}바퀴', lapE, lapP)
                lap += 1
                lapE, lapP = [], []
            last_s = s
            if time.time() - last_print >= 1.0 and win:
                m = max(win, key=abs)
                print(f'  경로 이탈 {e * 100:+5.1f} cm ({"왼쪽" if e > 0 else "오른쪽"}) | 최근 1초 최대 {abs(m) * 100:4.1f} cm '
                      f'| 방향 차이 {math.degrees(dh):+4.0f}° | 진행 {s / ck.total * 100:3.0f}%', flush=True)
                win, last_print = [], time.time()
    except KeyboardInterrupt:
        pass
    finally:
        print()
        summary(f'{lap}바퀴(진행 중)', lapE, lapP)
        summary('전체', allE, allP)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
