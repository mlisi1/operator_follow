#!/usr/bin/env python3
"""M0 survey: per VLP16 scan, find retroreflective blobs, put them in odom, describe the
surrounding object. Writes <out>/<bag>_blobs.npz and an intensity histogram.

usage: m0_reflector_survey.py <bag_dir> <out_dir> [--refl 101] [--every 1]
"""
import argparse, os
import numpy as np
from scipy.cluster.hierarchy import fcluster, linkage
from bagio import reader, stamp, cloud_to_struct

ap = argparse.ArgumentParser()
ap.add_argument('bag'); ap.add_argument('out')
ap.add_argument('--refl', type=float, default=101.0, help='retroreflector intensity threshold')
ap.add_argument('--every', type=int, default=1)
ap.add_argument('--lidar_xyz', type=float, nargs=3, default=[0.03, 0.029, 0.6], help='base_link->velodyne')
ap.add_argument('--ground_z', type=float, default=-0.40, help='ground z in base_link [m]')
a = ap.parse_args()
name = os.path.basename(os.path.normpath(a.bag))
os.makedirs(a.out, exist_ok=True)

poses = []  # (t, x, y, yaw) odom->base_link
hist = np.zeros(256, np.int64)
hist_by_range = np.zeros((6, 256), np.int64)  # 0-5,5-10,10-15,15-20,20-30,30+
rows, scans = [], []
k = 0
pending = []


def pose_at(t):
    P = np.asarray(poses)
    i = np.searchsorted(P[:, 0], t)
    if i <= 0 or i >= len(P):
        return None
    w = (t - P[i - 1, 0]) / (P[i, 0] - P[i - 1, 0])
    x, y = P[i - 1, 1:3] * (1 - w) + P[i, 1:3] * w
    dyaw = np.arctan2(np.sin(P[i, 3] - P[i - 1, 3]), np.cos(P[i, 3] - P[i - 1, 3]))
    return x, y, P[i - 1, 3] + w * dyaw


def process(t, pc):
    pose = pose_at(t)
    if pose is None:
        return False
    px, py, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    xb = pc[:, 0] + a.lidar_xyz[0]; yb = pc[:, 1] + a.lidar_xyz[1]; zb = pc[:, 2] + a.lidar_xyz[2]
    I = pc[:, 3]
    r = np.hypot(xb, yb)
    ng = zb > a.ground_z + 0.15
    refl = (I >= a.refl) & ng & (r > 1.0) & (r < 40)
    scans.append((t, px, py, yaw, refl.sum()))
    if refl.sum() == 0:
        return True
    R = np.c_[xb[refl], yb[refl], zb[refl]]
    lab = np.ones(len(R), int) if len(R) == 1 else fcluster(linkage(R[:, :2], 'single'), 0.6, 'distance')
    for l in np.unique(lab):
        m = lab == l
        cx, cy = R[m, 0].mean(), R[m, 1].mean()
        # surrounding object: non-ground points within 0.6 m (xy) of the reflective centroid
        near = ng & (np.hypot(xb - cx, yb - cy) < 0.6)
        zn = zb[near]
        xy = np.c_[xb[near], yb[near]]
        width = 0.0
        if near.sum() > 2:
            d = xy - xy.mean(0)
            ev = np.linalg.eigvalsh(np.cov(d.T))
            width = 4 * np.sqrt(max(ev[-1], 0))  # ~ extent along the major axis
        rows.append([t, px + c * cx - s * cy, py + s * cx + c * cy, np.hypot(cx, cy), m.sum(),
                     R[m, 2].min() - a.ground_z, R[m, 2].max() - a.ground_z, np.median(I[refl][m]),
                     near.sum(), (zn.max() - a.ground_z) if near.sum() else 0, (zn.min() - a.ground_z) if near.sum() else 0,
                     width, len(np.unique(pc[refl][m][:, 4])) if pc.shape[1] > 4 else 0, cx, cy])
    return True


for tp, m, tb in reader(a.bag, ['/tf', '/velodyne_points']):
    if tp == '/tf':
        for tr in m.transforms:
            if tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_link':
                q = tr.transform.rotation
                poses.append((stamp(tr), tr.transform.translation.x, tr.transform.translation.y,
                              np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
        continue
    k += 1
    if k % a.every:
        continue
    s = cloud_to_struct(m)
    pc = np.c_[s['x'], s['y'], s['z'], s['intensity'], s['ring']].astype(np.float64)
    pc = pc[np.isfinite(pc).all(1)]
    rr = np.hypot(pc[:, 0], pc[:, 1])
    Ii = np.clip(pc[:, 3], 0, 255).astype(int)
    hist += np.bincount(Ii, minlength=256)
    rb = np.minimum(np.digitize(rr, [5, 10, 15, 20, 30]), 5)
    for b in range(6):
        hist_by_range[b] += np.bincount(Ii[rb == b], minlength=256)
    pending.append((stamp(m), pc))
    # process once the pose buffer is ahead of the scan
    while pending and poses and poses[-1][0] > pending[0][0] + 0.1:
        t, p = pending.pop(0)
        process(t, p)
for t, p in pending:
    process(t, p)

cols = 't x y range n_refl zmin zmax I_med n_obj obj_top obj_bot obj_width n_rings bx by'.split()
np.savez(os.path.join(a.out, f'{name}_blobs.npz'), blobs=np.array(rows), cols=cols, scans=np.array(scans),
         hist=hist, hist_by_range=hist_by_range, poses=np.array(poses))
print(name, 'scans', len(scans), 'blobs', len(rows))
