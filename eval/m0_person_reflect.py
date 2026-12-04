#!/usr/bin/env python3
"""M0: do person-sized lidar clusters wearing hi-vis (weak label: projected onto hi-vis
coloured pixels) carry retroreflective returns, at which heights, and up to which range?

usage: m0_person_reflect.py <bag_dir> <out_dir> [--every 2]
Writes <out>/<bag>_clusters.npz with one row per non-ground cluster seen by a camera.
"""
import argparse, os
import numpy as np, cv2, rosbag2_py
from scipy import ndimage
from bagio import reader, stamp, cloud_to_struct, local_ground_height

ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('out')
ap.add_argument('--every', type=int, default=2); ap.add_argument('--max_dt', type=float, default=0.04)
ap.add_argument('--refl', type=float, default=101)
a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
name = os.path.basename(os.path.normpath(a.bag)).split('_')[0]
t0 = rosbag2_py.Info().read_metadata(a.bag, 'mcap').starting_time.nanoseconds / 1e9
LIDAR = np.array([0.03, 0.029, 0.6])
def Ry(d): r = np.radians(d); return np.array([[np.cos(r), 0, np.sin(r)], [0, 1, 0], [-np.sin(r), 0, np.cos(r)]])
def Rz(d): r = np.radians(d); return np.array([[np.cos(r), -np.sin(r), 0], [np.sin(r), np.cos(r), 0], [0, 0, 1]])
OPT = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
CAMS = {'front_camera': dict(t=np.array([0.336, -0.045, 0.278]), R=Ry(-3.3)),
        'back_camera': dict(t=np.array([-0.306, 0.073, 0.278]), R=Ry(-1.0) @ Rz(180))}


def hivis(bgr, cam):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV); H, S, V = [hsv[..., i].astype(int) for i in range(3)]
    y = (H >= 22) & (H <= 38) & (S >= 130) & (V >= 130)
    o = ((H <= 14) | (H >= 172)) & (S >= 150) & (V >= 100)
    if cam == 'back_camera':  # orange flag on the robot hangs into the top of the back image
        o[:200] = False; y[:200] = False
    return cv2.blur(y.astype(np.float32), (5, 5)) > 0.5, cv2.blur(o.astype(np.float32), (5, 5)) > 0.5


rows = []; imgs = {}; caminfo = {}; pending = []; k = 0


def process(m):
    t = stamp(m)
    s = cloud_to_struct(m)
    P = np.c_[s['x'], s['y'], s['z'], s['intensity'], s['ring']].astype(np.float64); P = P[np.isfinite(P).all(1)]
    xb = P[:, :3] + LIDAR; I = P[:, 3]
    hag = local_ground_height(xb); r = np.hypot(xb[:, 0], xb[:, 1])
    keep = (hag > 0.15) & (hag < 2.6) & (r > 0.8) & (r < 30)
    xb, I, hag, r, ring = xb[keep], I[keep], hag[keep], r[keep], P[keep, 4]
    # Euclidean-ish clustering: 8-connected 0.2 m occupancy cells
    cell = 0.2
    ij = np.floor(xb[:, :2] / cell).astype(int); ij -= ij.min(0)
    occ = np.zeros(ij.max(0) + 1, bool); occ[ij[:, 0], ij[:, 1]] = True
    lab, n = ndimage.label(occ, structure=np.ones((3, 3)))
    pl = lab[ij[:, 0], ij[:, 1]]
    # images + projection once per camera
    proj = {}
    for c, E in CAMS.items():
        if c not in imgs or c not in caminfo: continue
        ts, im = min(imgs[c], key=lambda e: abs(e[0] - t))
        if abs(ts - t) > a.max_dt: continue
        bgr = cv2.imdecode(np.frombuffer(bytes(im.data), np.uint8), cv2.IMREAD_COLOR)
        pc = (OPT @ E['R'].T @ (xb - E['t']).T).T
        K, D = caminfo[c]
        uv = np.full((len(xb), 2), -1.0); f = pc[:, 2] > 0.5
        if f.any():
            u, _ = cv2.projectPoints(pc[f], np.zeros(3), np.zeros(3), K, D); uv[f] = u.reshape(-1, 2)
        ok = f & (uv[:, 0] >= 0) & (uv[:, 0] < bgr.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < bgr.shape[0])
        y, o = hivis(bgr, c); ui = uv.astype(int).clip(0)
        ui[:, 0] = ui[:, 0].clip(max=bgr.shape[1] - 1); ui[:, 1] = ui[:, 1].clip(max=bgr.shape[0] - 1)
        proj[c] = (ok, ok & y[ui[:, 1], ui[:, 0]], ok & o[ui[:, 1], ui[:, 0]])
    if not proj: return
    sizes = np.bincount(pl)
    for l in np.nonzero(sizes >= 5)[0]:
        if l == 0: continue
        mm = pl == l
        h = hag[mm]; xy = xb[mm, :2]
        ext = xy.max(0) - xy.min(0)
        if ext.max() > 3.0: continue  # walls, hedges, cars handled as 'big'
        d = xy - xy.mean(0); ev = np.linalg.eigvalsh(np.cov(d.T)) if mm.sum() > 2 else [0, 0]
        width = 4 * np.sqrt(max(ev[-1], 0)); depth = 4 * np.sqrt(max(ev[0], 0))
        rf = mm & (I >= a.refl)
        best = None
        for ci, (c, (ok, yy, oo)) in enumerate(proj.items()):
            nv = (mm & ok).sum()
            if nv >= max(3, 0.5 * mm.sum()):
                fy, fo = (mm & yy).sum() / nv, (mm & oo).sum() / nv
                if best is None or nv > best[1]: best = (0 if c == 'front_camera' else 1, nv, fy, fo)
        if best is None: continue
        rh = hag[rf]
        rows.append([t - t0, best[0], np.median(r[mm]), mm.sum(), h.max(), h.min(), width, depth,
                     best[2], best[3], rf.sum(), len(np.unique(ring[rf])),
                     rh.min() if rf.any() else -1, rh.max() if rf.any() else -1, rf.sum() / mm.sum(),
                     np.median(I[rf]) if rf.any() else 0, len(np.unique(ring[mm])),
                     np.mean(xb[mm, 0]), np.mean(xb[mm, 1])])


topics = ['/velodyne_points'] + [f'/{c}/camera/color/image_raw/compressed' for c in CAMS] + [f'/{c}/camera/color/camera_info' for c in CAMS]
for tp, m, _ in reader(a.bag, topics):
    cam = tp.split('/')[1]
    if tp.endswith('camera_info'):
        caminfo[cam] = (np.array(m.k).reshape(3, 3), np.array(m.d)); continue
    if tp.endswith('compressed'):
        imgs.setdefault(cam, []).append((stamp(m), m)); imgs[cam] = imgs[cam][-30:]
    else:
        k += 1
        if k % a.every == 0: pending.append(m)
    while pending and all(c in imgs and imgs[c][-1][0] > stamp(pending[0]) + a.max_dt for c in CAMS):
        process(pending.pop(0))
for m in pending: process(m)
cols = ('t cam range n height hmin width depth f_yellow f_orange n_refl n_refl_rings refl_hmin refl_hmax '
        'refl_frac I_refl_med n_rings bx by').split()
np.savez(os.path.join(a.out, f'{name}_clusters.npz'), rows=np.array(rows), cols=cols)
print(name, len(rows), 'clusters')
