#!/usr/bin/env python3
"""[시험용] 조교님이 준 지도(pgm + yaml)로 글로벌 패스와 벽 지도를 만든다. 매핑(한 바퀴 teleop) 없음.

  python3 given_map.py [지도.yaml]        (yaml 을 안 주면 real/given_map/ 안의 .yaml 하나를 씀)

만드는 것 (주행 코드가 읽는 파일, 매핑 때와 같은 이름):
  q1_raceline_real.csv   글로벌 패스 (트랙 중앙 → 코너가 급하면 최소 곡률 라인, build_raceline_real 과 같은 방법)
  maps/q1_grid.npz       벽 지도 (위치추정 localizer.py 와 주행 코드의 벽/장애물 구분이 씀)
  q1_raceline_real.png   그림 (확인용)

방법: 지도에서 '확실히 빈 칸'(흰색)을 트랙으로 보고, 그 가운데 뼈대(skeleton)를 뽑아 한 바퀴 고리를 찾는다.
     그 고리를 매핑 때의 '한 바퀴 기록' 대신 build() 에 넣는다 → 중앙 보정, 레이싱 라인, 벽 거리 검사는 기존 그대로.
[12/15] 주행 방향: 조교님 공지대로 시계방향(위에서 봤을 때)으로 저장한다. --dir any 면 예전처럼 차가 보는 방향으로 localizer.py 가 맞춘다.
"""
import argparse
import glob
import math
import os
import sys
from collections import deque

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_raceline_real as B      # noqa: E402  (build, Grid, 저장 경로)

GIVEN_DIR = os.path.join(HERE, 'given_map')
GRID_NPZ = os.path.join(HERE, 'maps', 'q1_grid.npz')


# ---------------------------------------------------------------------- 지도 읽기 (map_server 형식)
def read_pgm(path):
    data = open(path, 'rb').read()
    if data[:2] not in (b'P5', b'P2'):
        try:
            import cv2
            img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            if img is not None:
                return img.astype(np.float64), 255.0
        except ImportError:
            pass
        raise SystemExit(f'[X] {path}: pgm(P5/P2) 가 아님')
    # 머리말: 매직, 폭, 높이, 최대값 (# 주석 가능)
    toks, i = [], 2
    while len(toks) < 3:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        toks.append(int(data[i:j]))
        i = j
    w, h, mx = toks
    i += 1                                              # 최대값 뒤 공백 한 칸
    if data[:2] == b'P5':
        dt = np.uint8 if mx < 256 else np.dtype('>u2')
        img = np.frombuffer(data, dtype=dt, count=w * h, offset=i).reshape(h, w)
    else:
        img = np.array(data[i:].split(), dtype=np.int64)[:w * h].reshape(h, w)
    return img.astype(np.float64), float(mx)


def find_image(yaml_path, name):
    """yaml 의 image: 파일. [12/15] 이름이 안 맞으면(파일 이름만 바꿔 준 경우 등) 같은 폴더에서 찾는다"""
    d = os.path.dirname(os.path.abspath(yaml_path))
    stem = os.path.splitext(yaml_path)[0]
    for q in (os.path.join(d, name), os.path.join(d, os.path.basename(name)), stem + '.pgm', stem + '.png'):
        if os.path.isfile(q):
            return q
    others = [q for q in glob.glob(os.path.join(d, '*.pgm')) if os.path.basename(q) != 'practice_map.pgm']
    if len(others) == 1:
        print(f'[!] yaml 의 image({name}) 가 없어서 {others[0]} 를 씀')
        return others[0]
    raise SystemExit(f'[X] 지도 그림({name})이 yaml 옆에 없음 → pgm 도 같은 폴더에 복사')


def load_map(yaml_path):
    """→ occ, free (행 0 = 지도 아래쪽, RViz/OccupancyGrid 와 같은 방향), res, ox, oy"""
    m = yaml.safe_load(open(yaml_path))
    img_path = find_image(yaml_path, str(m['image']))
    img, mx = read_pgm(img_path)
    res = float(m['resolution'])
    ox, oy, oth = (list(map(float, m.get('origin', [0, 0, 0]))) + [0.0])[:3]
    if abs(oth) > 1e-6:
        print(f'[!] yaml origin 의 회전 {oth} 은 무시 (map_server 도 대부분 0)')
    p = img / mx if int(m.get('negate', 0)) else (mx - img) / mx      # 1 = 벽일 확률
    occ_t, free_t = float(m.get('occupied_thresh', 0.65)), float(m.get('free_thresh', 0.196))
    occ, free = p > occ_t, p < free_t
    # [12/12] trinary 지도의 205 = '모르는 칸'(안 본 곳). free_thresh 가 0.25(nav2 map_saver 기본)면 205(=0.196)가
    #   빈 칸으로 읽혀서 벽 바깥까지 트랙이 됨 (실차 연습 지도에서 경로가 바깥벽 밖을 돎) → 설정과 상관없이 모르는 칸으로
    if str(m.get('mode', 'trinary')).lower() == 'trinary' and mx == 255:
        unknown = img == 205
        if unknown.any():
            free &= ~unknown
            occ &= ~unknown
    return occ[::-1].copy(), free[::-1].copy(), res, ox, oy


class GivenGrid(B.Grid):
    """build_raceline_real.Grid 와 같은 모양 (OccupancyGrid 메시지 대신 배열에서)."""

    def __init__(self, occ, free, res, ox, oy):        # noqa: D107  (부모 __init__ 안 부름)
        self.occ, self.free, self.res, self.ox, self.oy = occ, free, res, ox, oy
        self.h, self.w = occ.shape


# ---------------------------------------------------------------------- 트랙 가운데 고리 찾기
N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def shift(a, dr, dc):
    out = np.zeros_like(a)
    h, w = a.shape
    out[max(dr, 0):h + min(dr, 0), max(dc, 0):w + min(dc, 0)] = a[max(-dr, 0):h + min(-dr, 0), max(-dc, 0):w + min(-dc, 0)]
    return out


def components(mask):
    """4-연결 덩어리 번호 (scipy 가 있으면 그걸, 없으면 BFS)"""
    try:
        from scipy import ndimage
        lab, n = ndimage.label(mask)
        return lab, n
    except ImportError:
        lab = np.zeros(mask.shape, np.int32)
        n = 0
        h, w = mask.shape
        for r0, c0 in zip(*np.nonzero(mask)):
            if lab[r0, c0]:
                continue
            n += 1
            lab[r0, c0] = n
            q = deque([(r0, c0)])
            while q:
                r, c = q.popleft()
                for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < h and 0 <= cc < w and mask[rr, cc] and not lab[rr, cc]:
                        lab[rr, cc] = n
                        q.append((rr, cc))
        return lab, n


def zhang_suen(mask):
    """세선화(뼈대). 한 칸 두께 선만 남긴다."""
    img = mask.astype(np.uint8).copy()
    while True:
        changed = False
        for step in (0, 1):
            P = [shift(img, dr, dc) for dr, dc in ((-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1))]
            Bn = sum(P)
            A = sum(((P[k] == 0) & (P[(k + 1) % 8] == 1)).astype(np.uint8) for k in range(8))
            if step == 0:
                c1, c2 = P[0] * P[2] * P[4], P[2] * P[4] * P[6]
            else:
                c1, c2 = P[0] * P[2] * P[6], P[0] * P[4] * P[6]
            rm = (img == 1) & (Bn >= 2) & (Bn <= 6) & (A == 1) & (c1 == 0) & (c2 == 0)
            if rm.any():
                img[rm] = 0
                changed = True
        if not changed:
            return img.astype(bool)


def prune(sk):
    """끝점(이웃 1개 이하)을 계속 지워 곁가지를 없앤다 → 고리만 남음"""
    sk = sk.copy()
    while True:
        nb = sum(shift(sk.astype(np.uint8), dr, dc) for dr, dc in N8)
        rm = sk & (nb <= 1)
        if not rm.any():
            return sk
        sk[rm] = False


def ring_path(sk, a):
    """뼈대 고리 위 점 a 에서 시작해 한 바퀴 도는 순서 (a 주변을 잠깐 끊고 양쪽 끝을 BFS 로 잇는다)"""
    h, w = sk.shape
    ar, ac = a
    rr, cc = np.nonzero(sk)
    near = (np.abs(rr - ar) <= 3) & (np.abs(cc - ac) <= 3)
    cut = set(zip(rr[near], cc[near]))
    rest = sk.copy()
    for r, c in cut:
        rest[r, c] = False
    ends = [(r, c) for r, c in zip(rr[~near], cc[~near])
            if any((r + dr, c + dc) in cut for dr, dc in N8)]
    if len(ends) < 2:
        return None
    # 끊은 곳 양쪽 끝 = 서로 다른 방향. 첫 끝에서 BFS → 나머지 끝 중 가장 멀리 돌아 닿는 쪽이 아니라 '첫 끝과 다른 쪽'
    src = ends[0]
    far_side = [e for e in ends if max(abs(e[0] - src[0]), abs(e[1] - src[1])) > 2]
    if not far_side:
        return None
    prev = {src: None}
    q = deque([src])
    goal = None
    targets = set(far_side)
    while q:
        p = q.popleft()
        if p in targets:
            goal = p
            break
        for dr, dc in N8:
            nx = (p[0] + dr, p[1] + dc)
            if 0 <= nx[0] < h and 0 <= nx[1] < w and rest[nx] and nx not in prev:
                prev[nx] = p
                q.append(nx)
    if goal is None:
        return None
    out = []
    p = goal
    while p is not None:
        out.append(p)
        p = prev[p]
    return [a] + out[::-1] if out else None


def erode8(m):
    out = m.copy()
    for dr, dc in N8:
        out &= shift(m, dr, dc)
    return out


def outer_loop(region, res, o):
    """[12/12] 가장 바깥 한 바퀴: 트랙 뼈대(가운데 선) 중 바깥 고리만.
    블록이 여러 개(예: 블록 2개 + 사이 통로)면 뼈대에 고리가 여러 개라 예전 방식은 작은 고리를 고를 수 있었다 (12/12 실차 연습 지도).
    뼈대로 둘러싸인 안쪽을 메운 뒤, 바깥(메운 덩어리 밖)에 닿은 뼈대 칸만 남기면 바깥 고리. 블록이 하나면 예전과 같은 고리."""
    sk = prune(zhang_suen(region))
    if sk.sum() < 20:
        return None, 0
    lab, n = components(~sk)                      # 뼈대가 나눈 영역들 (4-연결)
    border = set(np.unique(np.r_[lab[0], lab[-1], lab[:, 0], lab[:, -1]]).tolist())
    inside = [k for k in range(1, n + 1) if k not in border]
    outside = np.isin(lab, list(border - {0}))
    touch = np.zeros_like(sk)
    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        touch |= shift(outside, dr, dc)
    B = prune(sk & touch)
    if B.sum() < 20:
        return None, len(inside)
    nb = sum(shift(B.astype(np.uint8), dr, dc) for dr, dc in N8)
    rr, cc = np.nonzero(B & (nb == 2))
    if len(rr) == 0:
        return None, len(inside)
    k = int(np.argmin((rr - o[0]) ** 2 + (cc - o[1]) ** 2))
    path = ring_path(B, (int(rr[k]), int(cc[k])))
    if not path or len(path) < 0.5 * B.sum():
        return None, len(inside)
    return path, len(inside)


def track_loop(occ, free, res, ox, oy, log=print, mode='outer'):
    """트랙 한 바퀴 고리 (지도 좌표 N×2). 지도 원점(조교님 매핑 출발점) 근처 덩어리를 우선.
    mode='outer'(기본): 가운데 블록을 모두 감싸는 가장 바깥 한 바퀴 / 'inner': 뼈대에서 찾은 고리(예전 방식)"""
    lab, n = components(free)
    if n == 0:
        raise SystemExit('[X] 지도에 빈 칸(흰색)이 없음 → yaml 의 free_thresh / negate 확인')
    o = (int(round(-oy / res)), int(round(-ox / res)))               # 지도 원점 (0,0) 의 칸
    sizes = np.bincount(lab.ravel())
    sizes[0] = 0
    pick = None
    if 0 <= o[0] < lab.shape[0] and 0 <= o[1] < lab.shape[1]:
        r0, c0 = o
        win = lab[max(r0 - 10, 0):r0 + 11, max(c0 - 10, 0):c0 + 11]
        cand = [k for k in np.unique(win) if k and sizes[k] > 0.2 * sizes.max()]
        if cand:
            pick = max(cand, key=lambda k: sizes[k])
    if pick is None:
        pick = int(np.argmax(sizes))
    region = lab == pick
    log(f'트랙 영역: {region.sum() * res * res:.1f} m² (빈 칸 덩어리 {n}개 중 {"원점 근처" if pick != int(np.argmax(sizes)) else "가장 큰 것"})')
    if mode == 'outer':
        path, nh = outer_loop(region, res, o)
        if path:
            pts = np.array([(ox + (c + 0.5) * res, oy + (r + 0.5) * res) for r, c in path])
            log(f'바깥 한 바퀴 고리 (뼈대가 둘러싼 칸 {nh}곳 바깥), 길이 약 {np.hypot(*np.diff(pts, axis=0).T).sum():.1f} m '
                '(블록 하나만 도는 경로를 원하면 --loop inner)')
            return pts
        log('바깥 고리를 못 찾음 → 뼈대 방식으로')
    sk = prune(zhang_suen(region))
    if sk.sum() < 20:
        raise SystemExit('[X] 트랙 가운데 고리를 못 찾음 (막힌 고리 모양의 트랙이 아님?) → 지도 그림 확인')
    # 고리 위 시작점: 지도 원점에서 가장 가까운 뼈대 점 (이웃이 정확히 2개인 점)
    nb = sum(shift(sk.astype(np.uint8), dr, dc) for dr, dc in N8)
    rr, cc = np.nonzero(sk & (nb == 2))
    if len(rr) == 0:
        rr, cc = np.nonzero(sk)
    k = int(np.argmin((rr - o[0]) ** 2 + (cc - o[1]) ** 2))
    best = None
    for kk in [k] + list(np.random.default_rng(0).choice(len(rr), min(8, len(rr)), replace=False)):
        path = ring_path(sk, (int(rr[kk]), int(cc[kk])))
        if path and (best is None or len(path) > len(best)):
            best = path
            if len(best) > 0.5 * sk.sum():
                break
    if not best or len(best) < 20:
        raise SystemExit('[X] 트랙 고리 순서를 못 정함 → 지도 그림 확인')
    pts = np.array([(ox + (c + 0.5) * res, oy + (r + 0.5) * res) for r, c in best])
    log(f'트랙 가운데 고리: {len(pts)}칸, 길이 약 {np.hypot(*np.diff(pts, axis=0).T).sum():.1f} m')
    return pts


def find_yaml(arg):
    """[12/15] 조교님 지도를 고른다. 연습 지도(practice_map)는 다른 지도가 하나도 없을 때만.
    여러 개면 '이 컴퓨터에 들어온 시각(ctime)' 이 가장 최근인 것. 수정 시각(mtime)은 USB 에서 복사할 때 옛 시각이 유지될 수 있어 안 씀."""
    if arg:
        return arg
    ys = [y for e in ('yaml', 'yml') for y in glob.glob(os.path.join(GIVEN_DIR, '**', '*.' + e), recursive=True)]
    real = [y for y in ys if os.path.splitext(os.path.basename(y))[0] != 'practice_map']
    ys = sorted(real or ys, key=os.path.getctime)
    if not ys:
        raise SystemExit(f'[X] {GIVEN_DIR} 에 지도 yaml 이 없음 → USB 의 pgm·yaml 을 이 폴더에 복사')
    return ys[-1]


def line_quality(xy, occ_xy):
    """경로 → (최대 곡률, 벽까지 최소 거리). build() 의 경고와 같은 기준의 곡률"""
    k = float(B.smooth1d(B.curvature(xy), 3).max())
    d = min(float(np.hypot(occ_xy[:, 0] - x, occ_xy[:, 1] - y).min()) for x, y in xy)
    return k, d


def build_best(loop, g, kmax, keep, out, log):
    """[12/15] 경로 만들기. 기본 keep 으로 만든 경로에 차가 못 도는 코너가 있으면 keep 을 바꿔 가며 다시 만들어 고른다.
    (최소 곡률 계산이 트랙 모양에 따라 특정 keep 에서만 실패해 급한 중앙선으로 떨어지는 일이 있음)
    고르는 순서: 곡률 한계를 지키는 것 중 벽에서 가장 먼 것 → 없으면 가장 덜 급한 것"""
    rr, cc = np.nonzero(g.occ)
    occ_xy = np.column_stack([g.ox + (cc + 0.5) * g.res, g.oy + (rr + 0.5) * g.res])
    best = None
    for n, kp in enumerate([keep, 0.30, 0.28, 0.22, 0.20, 0.18, 0.16]):
        if n and kp == keep:
            continue
        kind = B.build(loop, g, log if n == 0 else (lambda s: None), kmax=kmax, keep=kp)
        data = np.loadtxt(out, delimiter=',', ndmin=2)
        k, d = line_quality(data[:, :2], occ_xy)
        ok = k <= kmax and d >= 0.14                     # 0.14 = 차 반폭 0.11 + 여유 0.03
        if n:
            log(f'  다시 시도 (벽 여유 목표 {kp:.2f} m): 최대 곡률 {k:.2f}, 벽까지 {d:.2f} m' + (' ← OK' if ok else ''))
        key = (1, d) if ok else (0, -k)
        if best is None or key > best[0]:
            best = (key, data, kind, k, d)
        if n == 0:
            if ok:
                break
            log('코너가 너무 급하거나 벽에 붙음 → 벽 여유를 바꿔 가며 다시 만드는 중...')
    _, data, kind, k, d = best
    if k <= kmax:
        log(f'고른 경로: 최대 곡률 {k:.2f} (한계 {kmax:.2f} 안), 벽까지 최소 {d:.2f} m')
    else:
        log(f'[!] 가장 나은 경로도 최대 곡률 {k:.2f} > 차 한계 {kmax:.2f} → 그 코너는 크게 돌거나 후진할 수 있음. 속도를 낮춰요')
    return data, kind


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('yaml', nargs='?')
    ap.add_argument('--keep', type=float, default=0.25, help='최소 곡률 라인이 벽에서 남길 거리 [m]')
    ap.add_argument('--kmax', type=float, default=1.6)
    ap.add_argument('--loop', default='outer', choices=['outer', 'inner'],
                    help='outer = 가운데 블록을 모두 감싸는 바깥 한 바퀴(기본), inner = 뼈대 고리(예전)')
    ap.add_argument('--dir', default='cw', choices=['cw', 'ccw', 'any'],
                    help='주행 방향: cw = 시계방향(기본, 12/15 공지), ccw = 반시계, any = 차가 보는 방향')
    ap.add_argument('--out', default=B.OUT_CSV)
    ap.add_argument('--grid', default=GRID_NPZ)
    a = ap.parse_args()
    yp = find_yaml(a.yaml)
    print(f'[지도] {yp}')
    occ, free, res, ox, oy = load_map(yp)
    print(f'[지도] {occ.shape[1]}×{occ.shape[0]} 칸, 해상도 {res} m, 원점 ({ox:.2f}, {oy:.2f}), 벽 {occ.sum()} 칸 · 빈 칸 {free.sum()} 칸')
    g = GivenGrid(occ, free, res, ox, oy)
    os.makedirs(os.path.dirname(a.grid), exist_ok=True)
    np.savez_compressed(a.grid, occ=occ, free=free, res=res, ox=ox, oy=oy, direction=a.dir)
    print(f'[저장] 벽 지도 {a.grid}')
    loop = track_loop(occ, free, res, ox, oy, mode=a.loop)
    B.OUT_CSV = a.out
    B.OUT_PNG = os.path.splitext(a.out)[0] + '.png'
    os.environ.setdefault('RACELINE_OPT_DIR', '/nonexistent')     # 리모엔 최적화 도구 없음 → 바로 리모용 계산
    B.OPT_DIR = '/nonexistent'
    data, kind = build_best(loop, g, a.kmax, a.keep, a.out, lambda s: print('[경로] ' + s))
    x, y = data[:, 0], data[:, 1]
    ccw = float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)) > 0        # 부호 있는 넓이 > 0 = 반시계
    if a.dir != 'any' and ccw != (a.dir == 'ccw'):
        data = data[::-1]
    np.savetxt(a.out, data, fmt='%.4f', delimiter=',')
    B._preview(g, loop, data[:, :2])
    say = {'cw': '시계방향', 'ccw': '반시계방향', 'any': '처음 위치를 찾을 때 차가 보는 방향'}[a.dir]
    print(f'[OK] 글로벌 패스 저장: {a.out} ({kind}). 주행 방향: {say}')


if __name__ == '__main__':
    main()
