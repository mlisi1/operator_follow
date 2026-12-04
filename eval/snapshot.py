#!/usr/bin/env python3
"""Render a review snapshot at bag-relative times: top-down VLP16 (reflective points red,
a box around each listed blob) + front and back RGB.
usage: snapshot.py <bag_dir> <out_dir> <t_rel> [<t_rel> ...] [--refl 101] [--span 15]"""
import argparse, os
import numpy as np, cv2
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from bagio import reader, stamp, cloud_to_struct
import rosbag2_py

ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('out'); ap.add_argument('times', type=float, nargs='+')
ap.add_argument('--refl', type=float, default=101); ap.add_argument('--span', type=float, default=15)
a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
info = rosbag2_py.Info().read_metadata(a.bag, 'mcap')
t0 = info.starting_time.timestamp() if hasattr(info.starting_time, 'timestamp') else info.starting_time.nanoseconds / 1e9
name = os.path.basename(os.path.normpath(a.bag)).split('_')[0]
topics = ['/velodyne_points', '/front_camera/camera/color/image_raw/compressed', '/back_camera/camera/color/image_raw/compressed']
for tr in a.times:
    got = {}
    for tp, m, tb in reader(a.bag, topics, start_abs=t0 + tr - 0.3):
        if tp not in got and stamp(m) >= t0 + tr - 0.06:
            got[tp] = m
        if len(got) == 3 or tb > t0 + tr + 1.0: break
    fig = plt.figure(figsize=(18, 7))
    if '/velodyne_points' in got:
        s = cloud_to_struct(got['/velodyne_points'])
        P = np.c_[s['x'], s['y'], s['z'] + 0.6, s['intensity']]; P = P[np.isfinite(P).all(1)]
        ax = fig.add_subplot(1, 3, 1)
        ng = P[:, 2] > -0.25
        ax.scatter(P[~ng, 1], P[~ng, 0], s=0.3, c='0.85'); ax.scatter(P[ng, 1], P[ng, 0], s=0.5, c=P[ng, 2], cmap='viridis', vmin=-0.3, vmax=2.5)
        R = P[(P[:, 3] >= a.refl) & ng]
        ax.scatter(R[:, 1], R[:, 0], s=8, c='r')
        for x, y, z in R[:, :3][::max(1, len(R) // 30)]:
            if abs(x) < a.span and abs(y) < a.span: ax.text(y, x, f'{z:.1f}', fontsize=6, color='r')
        ax.set_xlim(a.span, -a.span); ax.set_ylim(-a.span, a.span); ax.set_aspect('equal'); ax.grid(alpha=.3)
        ax.set_title(f'{name} t={tr:.1f}s  (x fwd up, y left; red=I>={a.refl:.0f}, labels z[m] above ground)', fontsize=8)
    for i, tp in enumerate(topics[1:]):
        ax = fig.add_subplot(1, 3, 2 + i)
        if tp in got:
            img = cv2.imdecode(np.frombuffer(bytes(got[tp].data), np.uint8), cv2.IMREAD_COLOR)
            ax.imshow(img[:, :, ::-1])
        ax.set_title(tp.split('/')[1]); ax.axis('off')
    fig.tight_layout(); p = os.path.join(a.out, f'{name}_{tr:06.1f}.png'); fig.savefig(p, dpi=70); plt.close(fig); print(p)
