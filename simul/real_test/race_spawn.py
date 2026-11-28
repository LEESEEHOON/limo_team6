# 레이싱 라인에서 (0,1) 출발점 기준 s[m] 앞, 오프셋 off[m] 지점의 "x y yaw" 출력
import sys, math, numpy as np
rl = np.loadtxt(sys.argv[1], delimiter=',', comments='#')[:, :2]
s_ahead, off = float(sys.argv[2]), float(sys.argv[3])
seg = np.hypot(*np.diff(np.vstack([rl, rl[:1]]), axis=0).T)
i = int(np.argmin(np.hypot(rl[:, 0], rl[:, 1] - 1.0))); acc = 0.0
s_ahead %= seg.sum()          # 음수면 출발점 뒤쪽
while acc < s_ahead:
    acc += seg[i]; i = (i + 1) % len(rl)
j = (i + 1) % len(rl); th = math.atan2(rl[j, 1] - rl[i, 1], rl[j, 0] - rl[i, 0])
print(f'{rl[i,0] - math.sin(th) * off:.3f} {rl[i,1] + math.cos(th) * off:.3f} {th:.3f}')
