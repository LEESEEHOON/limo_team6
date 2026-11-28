# usage: mg.py traj.csv world.world → 차체(0.32x0.214)와 world 장애물 상자 최소 거리
import sys, re, math, numpy as np
tr = np.loadtxt(sys.argv[1], delimiter=",", ndmin=2)
src = open(sys.argv[2]).read()
gx, gy = np.meshgrid(np.linspace(-0.16, 0.16, 17), np.linspace(-0.107, 0.107, 11)); gx, gy = gx.ravel(), gy.ravel()
best = 9.0; mdls = re.findall(r'<model name="[^"]*obstacle[^"]*">.*?</model>', src, re.S)
for mdl in mdls:
    p = [float(v) for v in re.search(r'<pose>([^<]+)</pose>', mdl).group(1).split()]
    sx, sy = [float(v) for v in re.search(r'<size>([^<]+)</size>', mdl).group(1).split()][:2]
    for _, x, y, yaw in tr:
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = x + c * gx - s * gy, y + s * gx + c * gy
        cb, sb = math.cos(p[5]), math.sin(p[5])
        lx = cb * (px - p[0]) + sb * (py - p[1]); ly = -sb * (px - p[0]) + cb * (py - p[1])
        best = min(best, float(np.min(np.hypot(np.maximum(np.abs(lx) - sx / 2, 0), np.maximum(np.abs(ly) - sy / 2, 0)))))
print(f'obstacles={len(mdls)} min_gap_cm={best*100:.1f}' if mdls else 'obstacles=0')
