#!/usr/bin/env python3
"""M0: project VLP16 points into the front/back RGB and compare intensity on hi-vis-coloured
pixels vs everything else. Also saves overlay images for visual checks.

usage: m0_lidar_color.py <bag_dir> <out_dir> [--every 5] [--overlay t1 t2 ...]
"""
import argparse, os
import numpy as np, cv2, rosbag2_py
from bagio import reader, stamp, cloud_to_struct, local_ground_height

ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('out')
ap.add_argument('--every', type=int, default=5); ap.add_argument('--overlay', type=float, nargs='*', default=[])
ap.add_argument('--max_dt', type=float, default=0.04, help='max lidar/image stamp gap [s]')
a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
name = os.path.basename(os.path.normpath(a.bag)).split('_')[0]
t0 = rosbag2_py.Info().read_metadata(a.bag, 'mcap').starting_time.nanoseconds / 1e9

LIDAR = np.array([0.03, 0.029, 0.6])
def Ry(d): r = np.radians(d); return np.array([[np.cos(r), 0, np.sin(r)], [0, 1, 0], [-np.sin(r), 0, np.cos(r)]])
def Rz(d): r = np.radians(d); return np.array([[np.cos(r), -np.sin(r), 0], [np.sin(r), np.cos(r), 0], [0, 0, 1]])
OPT = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])  # body (x fwd,y left,z up) -> optical
# camera pose in base_link: TF mount + pitch correction measured in curb_test (ground_plane_check)
CAMS = {'front_camera': dict(t=np.array([0.336, 0.014 - 0.059, 0.278]), R=Ry(-3.3) @ Rz(0)),
        'back_camera': dict(t=np.array([-0.306, 0.014 + 0.059, 0.278]), R=Ry(-1.0) @ Rz(180))}
CLS = ['other', 'yellow', 'orange']


def hivis_mask(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    H, S, V = hsv[..., 0].astype(int), hsv[..., 1].astype(int), hsv[..., 2].astype(int)
    yellow = (H >= 22) & (H <= 38) & (S >= 130) & (V >= 130)   # fluorescent yellow-green (vest: H~28)
    orange = ((H <= 14) | (H >= 172)) & (S >= 150) & (V >= 100)  # fluorescent orange (suit: H~3-6)
    lab = np.zeros(H.shape, np.uint8); lab[yellow] = 1; lab[orange] = 2
    return lab


hist = {c: np.zeros((3, 256), np.int64) for c in CAMS}  # per class
refl_rows = []  # t, cam, class, range, z
imgs = {}; caminfo = {}; k = 0
topics = ['/velodyne_points'] + [f'/{c}/camera/color/image_raw/compressed' for c in CAMS] + [f'/{c}/camera/color/camera_info' for c in CAMS]
ov_left = sorted(a.overlay)
pending = []


def process(m):
    t = stamp(m)
    global ov_left
    want_ov = bool(ov_left) and t - t0 >= ov_left[0]
    s = cloud_to_struct(m)
    P = np.c_[s['x'], s['y'], s['z'], s['intensity']].astype(np.float64); P = P[np.isfinite(P).all(1)]
    xb = P[:, :3] + LIDAR; I = P[:, 3]
    hag = local_ground_height(xb); ng = hag > 0.15; rng = np.hypot(xb[:, 0], xb[:, 1])
    for c, E in CAMS.items():
        if c not in imgs or c not in caminfo: continue
        ts, im = min(imgs[c], key=lambda e: abs(e[0] - t))
        if abs(ts - t) > a.max_dt: continue
        bgr = cv2.imdecode(np.frombuffer(bytes(im.data), np.uint8), cv2.IMREAD_COLOR)
        pc = (OPT @ E['R'].T @ (xb - E['t']).T).T  # points in optical frame
        front = (pc[:, 2] > 0.5) & ng & (rng < 25)
        K, D = caminfo[c]
        uv, _ = cv2.projectPoints(pc[front], np.zeros(3), np.zeros(3), K, D); uv = uv.reshape(-1, 2)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < bgr.shape[1] - 1) & (uv[:, 1] >= 0) & (uv[:, 1] < bgr.shape[0] - 1)
        idx = np.nonzero(front)[0][ok]; uvi = uv[ok].astype(int)
        lab = hivis_mask(bgr)
        # a point counts as hi-vis only if its 5x5 neighbourhood is mostly hi-vis (tolerates misalignment)
        k5 = cv2.blur((lab == 1).astype(np.float32), (5, 5)), cv2.blur((lab == 2).astype(np.float32), (5, 5))
        cls = np.zeros(len(idx), int)
        cls[k5[0][uvi[:, 1], uvi[:, 0]] > 0.5] = 1; cls[k5[1][uvi[:, 1], uvi[:, 0]] > 0.5] = 2
        Ii = np.clip(I[idx], 0, 255).astype(int)
        for q in range(3): hist[c][q] += np.bincount(Ii[cls == q], minlength=256)
        rf = I[idx] > 100
        for j in np.nonzero(rf)[0]:
            refl_rows.append((t - t0, 0 if c == 'front_camera' else 1, cls[j], rng[idx[j]], hag[idx[j]], I[idx[j]]))
        if want_ov:
            ov = bgr.copy(); ov[lab == 1] = (0, 255, 255); ov[lab == 2] = (0, 128, 255)
            ov = cv2.addWeighted(bgr, 0.6, ov, 0.4, 0)
            for (u, v), ii in zip(uvi, I[idx]):
                cv2.circle(ov, (u, v), 3 if ii > 100 else 2, (0, 0, 255) if ii > 100 else (255, 0, 255), -1)
            cv2.imwrite(os.path.join(a.out, f'ov_{name}_{t - t0:06.1f}_{c}.jpg'), ov)
    if want_ov: ov_left.pop(0)


for tp, m, _ in reader(a.bag, topics):
    cam = tp.split('/')[1]
    if tp.endswith('camera_info'):
        caminfo[cam] = (np.array(m.k).reshape(3, 3), np.array(m.d)); continue
    if tp.endswith('compressed'):
        imgs.setdefault(cam, []).append((stamp(m), m)); imgs[cam] = imgs[cam][-30:]
    else:
        k += 1
        if k % a.every == 0 or (ov_left and stamp(m) - t0 >= ov_left[0] and stamp(m) - t0 < ov_left[0] + 0.15):
            pending.append(m)
    # process scans once both cameras have an image stamped after them (header stamps lag arrival)
    while pending and all(c in imgs and imgs[c][-1][0] > stamp(pending[0]) + a.max_dt for c in CAMS):
        process(pending.pop(0))
for m in pending: process(m)
np.savez(os.path.join(a.out, f'{name}_lidar_color.npz'), **{f'hist_{c}': h for c, h in hist.items()},
         refl=np.array(refl_rows))
for c in CAMS:
    h = hist[c]
    print(f'{name} {c}:')
    for q in range(3):
        n = h[q].sum()
        if n == 0: print(f'   {CLS[q]:7s} n=0'); continue
        print(f'   {CLS[q]:7s} n={n:8d}  frac>100={h[q][101:].sum() / n:.4f}  median I={np.searchsorted(np.cumsum(h[q]), n / 2)}  p90 I={np.searchsorted(np.cumsum(h[q]), 0.9 * n)}')
