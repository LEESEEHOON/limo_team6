import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
plt.rcParams['font.family'] = 'DejaVu Sans'
fig, ax = plt.subplots(figsize=(11, 3.3), dpi=150); ax.axis('off'); ax.set_xlim(0, 11); ax.set_ylim(0, 3.3)
def box(x, y, w, h, t, c):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.04', fc=c, ec='#333', lw=1))
    ax.text(x + w / 2, y + h / 2, t, ha='center', va='center', fontsize=8.5)
def arr(x1, y1, x2, y2, t=''):
    ax.annotate('', (x2, y2), (x1, y1), arrowprops=dict(arrowstyle='->', lw=1.2))
    if t: ax.text((x1 + x2) / 2, (y1 + y2) / 2 + 0.08, t, ha='center', va='bottom', fontsize=7, color='#444')
box(0.1, 2.3, 1.9, 0.8, 'Gazebo\n2D LiDAR /scan\nodom', '#e8eef7')
box(0.1, 0.4, 1.9, 0.8, 'Saved map\n(roboracer_map\n.posegraph)', '#e8eef7')
box(2.6, 1.3, 1.9, 0.9, 'slam_toolbox\nlocalization\n(map->base_link)', '#fff2cc')
box(2.6, 2.45, 1.9, 0.7, 'Offline: Raceline-\nOptimization (mincurv)', '#e2f0d9')
box(5.1, 2.45, 1.9, 0.7, 'Global path\n(raceline CSV, 44.7 m)', '#e2f0d9')
box(5.1, 0.9, 2.3, 1.2, 'raceline_pursuit.py\n- obstacle check (2.5 m)\n- Pure Pursuit (normal)\n- DWA local path (avoid)\n- reverse recovery', '#fde9d9')
box(8.0, 1.1, 1.3, 0.8, 'ackermann_\ntwist_adapter\n(TA)', '#ededed')
box(9.7, 1.1, 1.2, 0.8, 'LIMO\n(Ackermann)', '#e8eef7')
arr(2.0, 2.6, 2.6, 1.95); ax.text(2.25, 2.95, '/scan, odom', fontsize=7, color='#444'); arr(2.0, 0.8, 2.6, 1.5, 'map')
arr(4.5, 2.8, 5.1, 2.8); arr(6.05, 2.45, 6.05, 2.1)
arr(4.5, 1.6, 5.1, 1.6, 'TF pose'); arr(2.0, 2.45, 5.1, 1.9); ax.text(4.75, 2.12, '/scan', fontsize=7, color='#444')
ax.text(3.1, 2.1, '', fontsize=7)
arr(7.4, 1.5, 8.0, 1.5, '/cmd_vel'); arr(9.3, 1.5, 9.7, 1.5)
ax.text(8.65, 0.85, 'v, yaw rate -> steer', ha='center', fontsize=7, color='#444')
fig.tight_layout(); fig.savefig('/home/seehoon/Documents/ws_limo_humble/.qtest/fig/arch.png')
