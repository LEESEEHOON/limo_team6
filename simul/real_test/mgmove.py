# 로봇 궤적과 mover 궤적(시간 맞춤) 사이 차체-차체 최소 거리
import sys, math, numpy as np
tr = np.loadtxt(sys.argv[1], delimiter=',', ndmin=2); mv = np.loadtxt(sys.argv[2], delimiter=',', ndmin=2)
gx, gy = np.meshgrid(np.linspace(-0.16, 0.16, 17), np.linspace(-0.107, 0.107, 11)); gx, gy = gx.ravel(), gy.ravel()
# 3번째 인자(선택): 이 시각(완주) 이후는 안 잼 (완주 후 멈춘 우리를 상대가 뒤에서 받는 건 레이스와 무관)
t_end = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
best = 9.0
for t, x, y, yaw in tr[:, :4]:
    if t > t_end: break
    k = int(np.argmin(np.abs(mv[:, 0] - t)))
    if abs(mv[k, 0] - t) > 0.15: continue
    _, mx, my, myaw = mv[k, :4]
    c, s = math.cos(yaw), math.sin(yaw); px, py = x + c*gx - s*gy, y + s*gx + c*gy
    cb, sb = math.cos(myaw), math.sin(myaw)
    lx = cb*(px-mx) + sb*(py-my); ly = -sb*(px-mx) + cb*(py-my)
    best = min(best, float(np.min(np.hypot(np.maximum(np.abs(lx)-0.16, 0), np.maximum(np.abs(ly)-0.11, 0)))))
print(f'mover_min_gap_cm={best*100:.1f}')
