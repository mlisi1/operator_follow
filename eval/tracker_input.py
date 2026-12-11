#!/usr/bin/env python3
"""Export detector candidates + GLIM poses as text for tracker_offline.
usage: tracker_input.py <source_bag> <candidates_bag> <out.txt> [--depth=front,back|none] [--depth-dedup=0.8] [--depth-any]
       (--depth-any: also depth people without vest colour; default needs colour, as operator_tracker_node)
       [--drop-lidar=t0,t1]  (bag-relative seconds: remove all lidar candidates then, to test depth redundancy)
       [--odom=/glim_ros/odom] [--imu=0.222,0.026]  (new stack: --odom=/glim_ros/odometry/local --imu=0,0, child base_link)
Depth candidates (flag 64) of the chosen cameras, when recorded, are added to the nearest lidar scan (within 0.1 s),
moved with the robot pose, and dropped when a lidar or earlier depth candidate lies within depth-dedup metres
(same person). Same rule as operator_tracker_node."""
import sys, numpy as np
from bagio import reader, stamp
args = [a for a in sys.argv[1:] if not a.startswith('--')]; opts = [a for a in sys.argv[1:] if a.startswith('--')]
src, cand, out = args
CAMS = next((o.split('=')[1] for o in opts if o.startswith('--depth=')), 'front,back')
CAMS = [] if CAMS == 'none' else CAMS.split(',')
DROP = next((tuple(map(float, o.split('=')[1].split(','))) for o in opts if o.startswith('--drop-lidar=')), None)
ANY = '--depth-any' in opts
DEDUP = float(next((o.split('=')[1] for o in opts if o.startswith('--depth-dedup=')), 0.8))
IMU = np.array([float(v) for v in next((o.split('=')[1] for o in opts if o.startswith('--imu=')), '0.222,0.026').split(',')]); G = []
ODOM = next((o.split('=')[1] for o in opts if o.startswith('--odom=')), '/glim_ros/odom')
for _, m, _ in reader(src, [ODOM]):
    q, p = m.pose.pose.orientation, m.pose.pose.position
    yaw = np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); c, s = np.cos(yaw), np.sin(yaw)
    G.append((stamp(m), p.x - c*IMU[0] + s*IMU[1], p.y - s*IMU[0] - c*IMU[1], yaw))
G = np.array(G); G = G[np.argsort(G[:, 0])]; yaw = np.unwrap(G[:, 3])
n = skipped = 0; col = {}
from rosbag2_py import Info
T0 = Info().read_metadata(src, 'mcap').starting_time.nanoseconds / 1e9
for _, m, _ in reader(cand, ['/hivis_color_detector/colors']): col[round(stamp(m), 4)] = list(m.color)
SRC = []  # per camera: (stamps, [(t, [(x, y, range, height, flags, colour)])]) in base_link at t
for cam in CAMS:
    rc, L = {}, []
    for _, m, _ in reader(cand, [f'/{cam}_depth/colors']): rc[round(stamp(m), 4)] = list(m.color)
    for _, m, _ in reader(cand, [f'/{cam}_depth/candidates']):
        cc = rc.get(round(stamp(m), 4), [0]*len(m.candidates))
        if len(cc) != len(m.candidates): cc = [0]*len(m.candidates)
        L.append((stamp(m), [(c.position.x, c.position.y, c.range, c.height, c.flags, k) for c, k in zip(m.candidates, cc) if c.flags & 1]))
    SRC.append((cam, np.array([l[0] for l in L]), L))
def pose(t): return np.interp(t, G[:, 0], G[:, 1]), np.interp(t, G[:, 0], G[:, 2]), np.interp(t, G[:, 0], yaw)
n_add = {c: 0 for c in CAMS}; n_dup = {c: 0 for c in CAMS}
with open(out, 'w') as f:
    for _, m, _ in reader(cand, ['/reflective_cluster_detector/candidates']):
        t = stamp(m)
        if np.abs(G[:, 0]-t).min() > 0.12 or t < G[0, 0] or t > G[-1, 0]: skipped += 1; continue
        cc = col.get(round(t, 4), [])
        if len(cc) != len(m.candidates): cc = [0]*len(m.candidates); nocol = globals().get('nocol', 0)+1
        rows = [(c.position.x, c.position.y, c.range, c.height, c.flags, k) for c, k in zip(m.candidates, cc)]
        if DROP and DROP[0] <= t - T0 <= DROP[1]: rows = []  # simulated lidar outage
        for cam, RT, L in SRC:
            if not len(RT) or np.abs(RT - t).min() > 0.1: continue
            tr, rr = L[int(np.abs(RT - t).argmin())]
            (xa, ya, wa), (xb, yb, wb) = pose(tr), pose(t); n0 = len(rows)
            for x, y, r, h, fl, k in rr:  # base_link at tr -> world -> base_link at t
                X = xa + np.cos(wa)*x - np.sin(wa)*y - xb; Y = ya + np.sin(wa)*x + np.cos(wa)*y - yb
                bx, by = np.cos(wb)*X + np.sin(wb)*Y, -np.sin(wb)*X + np.cos(wb)*Y
                if any(np.hypot(bx - q[0], by - q[1]) < DEDUP for q in rows[:n0]): n_dup[cam] += 1; continue
                if not ANY and not k: continue  # no vest colour
                rows.append((bx, by, np.hypot(bx, by), h, fl, k)); n_add[cam] += 1
        f.write(f'S {t:.4f} {pose(t)[0]:.4f} {pose(t)[1]:.4f} {pose(t)[2]:.5f} {len(rows)}\n')
        for x, y, r, h, fl, k in rows: f.write(f'{x:.3f} {y:.3f} {r:.3f} {h:.3f} {fl} {k}\n')
        n += 1
print('scans', n, 'skipped', skipped, 'without colour', globals().get('nocol', 0), 'depth added', n_add, 'depth dropped as duplicates', n_dup)
