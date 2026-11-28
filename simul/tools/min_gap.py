import sys, re, math, numpy as np
WS = '/home/seehoon/Documents/ws_limo_humble'
for tag, world in [('hobs1', 'ifac_roboracer_obstacles_1'), ('hcorner', 'test_corner'), ('hslalom', 'test_slalom')]:
    tr = np.loadtxt(f'{WS}/.qtest/traj_{tag}.csv', delimiter=',')
    src = open(f'{WS}/src/limo_ros2/limo_car/worlds/roboracer/{world}.world').read()
    gx, gy = np.meshgrid(np.linspace(-0.16, 0.16, 17), np.linspace(-0.107, 0.107, 11))
    gx, gy = gx.ravel(), gy.ravel()
    best = 9
    for mdl in re.findall(r'<model name="[^"]*obstacle[^"]*">.*?</model>', src, re.S):
        p = [float(v) for v in re.search(r'<pose>([^<]+)</pose>', mdl).group(1).split()]
        sx, sy = [float(v) for v in re.search(r'<size>([^<]+)</size>', mdl).group(1).split()][:2]
        for _, x, y, yaw in tr:
            c, s = math.cos(yaw), math.sin(yaw)
            px, py = x + c * gx - s * gy, y + s * gx + c * gy          # 차체 점들 (map)
            cb, sb = math.cos(p[5]), math.sin(p[5])
            lx = cb * (px - p[0]) + sb * (py - p[1]); ly = -sb * (px - p[0]) + cb * (py - p[1])
            dx = np.maximum(np.abs(lx) - sx / 2, 0); dy = np.maximum(np.abs(ly) - sy / 2, 0)
            best = min(best, float(np.min(np.hypot(dx, dy))))
    print(f'{world}: 차체와 장애물 최소 거리 {best * 100:.1f} cm')
