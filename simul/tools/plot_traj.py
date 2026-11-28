#!/usr/bin/env python3
"""보고서 그림: 맵 + 레이싱 라인 + 실제 주행 궤적(+ 회피 local path, 장애물). usage: plot_traj.py tag world title"""
import sys, re, math, yaml, numpy as np
sys.path.insert(0, '/home/seehoon/Documents/ws_limo_humble/src/limo_ros2/limo_slam/scripts')
from extract_centerline import read_pgm
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
WS = '/home/seehoon/Documents/ws_limo_humble'
tag, world, title = sys.argv[1], sys.argv[2], sys.argv[3]
M = f'{WS}/src/limo_ros2/limo_slam/maps/roboracer_map'
m = yaml.safe_load(open(M + '.yaml')); res, (ox, oy) = m['resolution'], m['origin'][:2]
w, h, p = read_pgm(M + '.pgm')
rl = np.loadtxt(f'{WS}/src/limo_ros2/limo_slam/raceline_tool/Raceline-Optimization/outputs/roboracer/traj_race_cl_limo.csv', delimiter=',')
tr = np.loadtxt(f'{WS}/.qtest/traj_{tag}.csv', delimiter=',')
fig, ax = plt.subplots(figsize=(7.6, 2.9), dpi=220)
ax.imshow(p, cmap='gray', vmin=0, vmax=255, extent=[ox, ox + w * res, oy, oy + h * res])
ax.plot(np.r_[rl[:, 0], rl[0, 0]], np.r_[rl[:, 1], rl[0, 1]], '-', color='#2ca02c', lw=1.6, label='Global path (raceline)')
try:
    lines = [l for l in open(f'{WS}/.qtest/traj_{tag}_local.csv') if l.strip()]
    for line in lines:
        q = np.array([[float(v) for v in s.split(',')] for s in line.strip().split(';')])
        ax.plot(q[:, 0], q[:, 1], '-', color='#ff7f0e', lw=0.5, alpha=0.35)
    if lines:
        ax.plot([], [], '-', color='#ff7f0e', label='Local path (DWA)')
except FileNotFoundError:
    pass
sc = ax.scatter(tr[:, 1], tr[:, 2], c=tr[:, 0] - tr[0, 0], s=0.8, cmap='turbo', label='Driven trajectory')
src = open(f'{WS}/src/limo_ros2/limo_car/worlds/roboracer/{world}.world').read()
for mdl in re.findall(r'<model name="[^"]*obstacle[^"]*">.*?</model>', src, re.S):
    pose = [float(v) for v in re.search(r'<pose>([^<]+)</pose>', mdl).group(1).split()]
    sx, sy = [float(v) for v in re.search(r'<size>([^<]+)</size>', mdl).group(1).split()][:2]
    c, s = math.cos(pose[5]), math.sin(pose[5])
    cor = [(pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy) for dx, dy in [(-sx/2, -sy/2), (sx/2, -sy/2), (sx/2, sy/2), (-sx/2, sy/2)]]
    ax.add_patch(Polygon(cor, color='#d62728'))
if 'obstacle' in src:
    ax.plot([], [], 's', color='#d62728', label='Obstacle')
ax.plot(tr[0, 1], tr[0, 2], 'k*', ms=7, label='Start/Finish')
cb = fig.colorbar(sc, ax=ax, fraction=0.025, pad=0.01); cb.set_label('sim time [s]', fontsize=6); cb.ax.tick_params(labelsize=5)
ax.set_xlim(ox + 0.3, ox + w * res - 0.3); ax.set_ylim(oy + 0.2, oy + h * res - 0.2)
ax.set_aspect('equal'); ax.set_xlabel('x [m]', fontsize=7); ax.set_ylabel('y [m]', fontsize=7); ax.tick_params(labelsize=6)
ax.legend(loc='upper left', fontsize=5, ncol=5, framealpha=0.9, markerscale=0.7)
fig.tight_layout(pad=0.2); fig.savefig(f'{WS}/.qtest/fig/traj_{tag}.png'); print('saved')
