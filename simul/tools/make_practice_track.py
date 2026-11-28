#!/usr/bin/env python3
"""연습용 Q1/Q2 world 한 쌍 생성기 (시험 스크립트 아님).

경유점을 주기적 스플라인으로 이어 중심선을 만들고, 좌우로 HALF_W만큼 떨어진 곳에 얇은 벽 상자를 세운다.
출발은 시뮬 기본 스폰 (0, 1), 동쪽. Q2 world는 같은 트랙에 장애물 상자를 더한 것.

usage: python3 make_practice_track.py <이름>   → worlds/roboracer/<이름>_q1.world, <이름>_q2.world (+ 미리보기)
"""
import math
import sys

import numpy as np
from scipy.interpolate import splprep, splev

WORLD_DIR = '/home/seehoon/Documents/ws_limo_humble/src/limo_ros2/limo_car/worlds/roboracer'
WALL_T, WALL_H, SEG = 0.1, 0.6, 0.3
THICK, OB_H = 0.3, 0.6

TRACKS = {
    # 오른쪽 헤어핀 → 위쪽 S자 → 왼쪽 둥근 코너 → 아래 직선
    'practice2': dict(
        half_w=0.75,
        waypoints=[(0, 1), (3, 1), (5.5, 1.3), (7.0, 2.5), (7.0, 4.2), (5.8, 5.2), (4.0, 5.0), (3.0, 4.0),
                   (1.5, 3.6), (0.0, 4.3), (-1.5, 5.4), (-3.5, 5.5), (-5.0, 4.6), (-5.3, 3.0), (-4.5, 1.7),
                   (-2.5, 1.0)],
        # s: 중심선 거리, c: 중심선에서 왼쪽(+) 오프셋, w: 가로 길이
        obstacles=[dict(s=4.0, c=0.25, w=0.6), dict(s=14.5, c=-0.25, w=0.55), dict(s=24.0, c=0.2, w=0.6)],
    ),
    # 긴 직선 → 오른쪽 위로 크게 꺾는 코너 → 가운데 깊은 V자 골짜기 → 왼쪽 위 큰 언덕 → 왼쪽 수직 구간 → 출발
    'practice3': dict(
        half_w=0.7,
        waypoints=[(0, 1), (4, 1), (7.5, 0.8), (9.2, 1.8), (9.5, 4.0), (8.5, 6.0), (6.5, 6.6), (5.0, 5.5),
                   (4.3, 4.4), (2.6, 3.9), (0.9, 4.9), (0.0, 6.8), (-2.2, 7.6), (-4.6, 7.0), (-6.2, 5.4),
                   (-6.6, 3.2), (-5.6, 1.3), (-3.5, 0.5), (-1.5, 0.7)],
        obstacles=[dict(s=5.5, c=-0.2, w=0.55), dict(s=21.5, c=0.2, w=0.55), dict(s=33.0, c=-0.2, w=0.55)],
    ),
}


def centerline(waypoints, step=0.05):
    p = np.array(waypoints + [waypoints[0]], dtype=float)
    tck, _ = splprep([p[:, 0], p[:, 1]], s=0.3, per=True)
    x, y = splev(np.linspace(0, 1, 4000, endpoint=False), tck)
    xy = np.column_stack([x, y])
    closed = np.vstack([xy, xy[:1]])
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(closed, axis=0).T))])
    t = np.arange(0, s[-1], step)
    return np.column_stack([np.interp(t, s, closed[:, 0]), np.interp(t, s, closed[:, 1])]), s[-1]


def box_xml(name, pose, size, color='0.13 0.22 0.32 1'):
    geo = f'<geometry><box><size>{size}</size></box></geometry>'
    return (f'<collision name="{name}"><pose>{pose}</pose>{geo}</collision>',
            f'<visual name="{name}_visual"><pose>{pose}</pose>{geo}<cast_shadows>false</cast_shadows>'
            f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse><specular>0 0 0 1</specular></material></visual>')


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else 'practice2'
    cfg = TRACKS[name]
    hw = cfg['half_w']
    c, length = centerline(cfg['waypoints'])
    d = np.roll(c, -1, axis=0) - np.roll(c, 1, axis=0)
    d /= np.hypot(d[:, 0], d[:, 1])[:, None]
    n = np.column_stack([-d[:, 1], d[:, 0]])
    a, b, e = np.roll(c, 1, axis=0), c, np.roll(c, -1, axis=0)
    cross = (b[:, 0] - a[:, 0]) * (e[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (e[:, 0] - a[:, 0])
    k = 2 * np.abs(cross) / (np.hypot(*(b - a).T) * np.hypot(*(e - b).T) * np.hypot(*(e - a).T))
    print(f'트랙 길이 {length:.1f} m, 폭 {2 * hw:.2f} m, 중심선 최소 회전반경 {1 / k.max():.2f} m')
    assert 1 / k.max() > hw + 0.3, '코너가 너무 급해서 안쪽 벽이 꼬여요'
    i0 = int(np.argmin(np.hypot(c[:, 0], c[:, 1] - 1)))
    print(f'출발점 근처 중심선 ({c[i0, 0]:.2f}, {c[i0, 1]:.2f}), 방향 {math.degrees(math.atan2(d[i0, 1], d[i0, 0])):.0f}°')

    walls = []
    for side in (1, -1):
        bnd = c + side * hw * n
        cl = np.vstack([bnd, bnd[:1]])
        sb = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(cl, axis=0).T))])
        t = np.arange(0, sb[-1], SEG)
        walls.append(np.column_stack([np.interp(t, sb, cl[:, 0]), np.interp(t, sb, cl[:, 1])]))
    allp = np.vstack(walls)
    dmin = np.array([np.min(np.hypot(c[:, 0] - p[0], c[:, 1] - p[1])) for p in allp])
    bad = allp[dmin < hw - 0.15]
    print(f'다른 통로를 침범한 벽 점 {len(bad)}개 (0개여야 OK)')
    if len(bad):
        raise SystemExit('트랙끼리 겹쳐요. 경유점을 조정하세요.')

    lo, hi = allp.min(axis=0) - 1.5, allp.max(axis=0) + 1.5
    ctr, size = (lo + hi) / 2, hi - lo
    coll, vis = [], []
    cx_, vx_ = box_xml('floor', f'{ctr[0]:.3f} {ctr[1]:.3f} -0.05 0 0 0', f'{size[0]:.3f} {size[1]:.3f} 0.1',
                       '0.48 0.48 0.48 1')
    coll.append(cx_)
    vis.append(vx_)
    kk = 0
    for q in walls:
        for p1, p2 in zip(q, np.roll(q, -1, axis=0)):
            m = (p1 + p2) / 2
            L = float(np.hypot(*(p2 - p1))) + 0.03
            yaw = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
            cx_, vx_ = box_xml(f'wall_{kk:04d}', f'{m[0]:.4f} {m[1]:.4f} {WALL_H / 2} 0 0 {yaw:.4f}',
                               f'{L:.4f} {WALL_T} {WALL_H}')
            coll.append(cx_)
            vis.append(vx_)
            kk += 1

    def world(wname, extra=''):
        return f'''<?xml version='1.0' encoding='utf-8'?>
<sdf version="1.6">
  <world name="{wname}">
    <gravity>0 0 -9.8</gravity>
    <physics type="ode"><real_time_update_rate>250</real_time_update_rate><max_step_size>0.004</max_step_size></physics>
    <scene><ambient>0.85 0.85 0.85 1</ambient><background>0.65 0.68 0.72 1</background><shadows>false</shadows></scene>
    <model name="{wname}_map">
      <static>true</static>
      <link name="map">
{chr(10).join(coll)}
{chr(10).join(vis)}
      </link>
    </model>
{extra}  </world>
</sdf>
'''

    # Q2 장애물
    s_cum = np.arange(len(c)) * 0.05
    blocks, boxes = [], []
    for j, ob in enumerate(cfg['obstacles'], 1):
        i = int(np.argmin(np.abs(s_cum - ob['s'])))
        th = math.atan2(d[i, 1], d[i, 0])
        bx, by = c[i, 0] + n[i, 0] * ob['c'], c[i, 1] + n[i, 1] * ob['c']
        gl, gr = hw - (ob['c'] + ob['w'] / 2), hw + (ob['c'] - ob['w'] / 2)
        print(f'장애물 #{j} s={ob["s"]} 중심=({bx:.2f}, {by:.2f}) | 왼쪽 틈 {gl:.2f} m, 오른쪽 틈 {gr:.2f} m')
        geo = f'<geometry><box><size>{THICK} {ob["w"]} {OB_H}</size></box></geometry>'
        blocks.append(f'''    <model name="obstacle_{j}"><static>true</static><pose>{bx:.4f} {by:.4f} {OB_H / 2} 0 0 {th:.4f}</pose>
      <link name="obstacle_link"><collision name="c">{geo}</collision><visual name="v">{geo}<cast_shadows>false</cast_shadows>
        <material><ambient>0.13 0.22 0.32 1</ambient><diffuse>0.13 0.22 0.32 1</diffuse><specular>0 0 0 1</specular></material></visual></link>
    </model>
''')
        boxes.append((bx, by, th, ob['w']))

    q1, q2 = f'{WORLD_DIR}/{name}_q1.world', f'{WORLD_DIR}/{name}_q2.world'
    open(q1, 'w').write(world(f'{name}_q1'))
    open(q2, 'w').write(world(f'{name}_q2', ''.join(blocks)))
    print('→', q1)
    print('→', q2)

    from PIL import Image, ImageDraw
    sc = 40
    W, H = int(size[0] * sc), int(size[1] * sc)
    im = Image.new('RGB', (W, H), (235, 235, 235))
    dr = ImageDraw.Draw(im)

    def px(p):
        return ((p[0] - lo[0]) * sc, H - (p[1] - lo[1]) * sc)
    for q in walls:
        pts = [px(p) for p in q]
        dr.line(pts + [pts[0]], fill=(30, 50, 80), width=4)
    s0 = px((0, 1))
    dr.ellipse([s0[0] - 8, s0[1] - 8, s0[0] + 8, s0[1] + 8], outline=(0, 120, 255), width=3)
    im.save(q1.replace('.world', '_preview.png'))
    for bx, by, th, w in boxes:
        co, si = math.cos(th), math.sin(th)
        cor = [(bx + co * u - si * v, by + si * u + co * v) for u, v in
               [(-THICK / 2, -w / 2), (THICK / 2, -w / 2), (THICK / 2, w / 2), (-THICK / 2, w / 2)]]
        dr.polygon([px(q) for q in cor], fill=(220, 40, 40))
    im.save(q2.replace('.world', '_preview.png'))


if __name__ == '__main__':
    main()
