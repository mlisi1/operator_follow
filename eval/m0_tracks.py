#!/usr/bin/env python3
"""Link M0 reflective blobs into tracks (nearest neighbour in odom) and summarise them.
usage: m0_tracks.py <blobs.npz> [--gate 1.0] [--maxgap 1.0]"""
import argparse
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument('npz'); ap.add_argument('--gate', type=float, default=1.0)
ap.add_argument('--maxgap', type=float, default=1.0); ap.add_argument('--min_len', type=float, default=1.0)
a = ap.parse_args()
d = np.load(a.npz, allow_pickle=True); B = d['blobs']; C = list(d['cols']); col = {c: i for i, c in enumerate(C)}
t0 = d['scans'][0, 0]
tracks = []  # list of lists of row indices
active = []
for ts in np.unique(B[:, 0]):
    idx = np.nonzero(B[:, 0] == ts)[0]
    active = [tr for tr in active if ts - B[tr[-1], 0] < a.maxgap]
    used = set()
    pairs = sorted(((np.hypot(*(B[i, 1:3] - B[tr[-1], 1:3])), j, i) for j, tr in enumerate(active) for i in idx))
    taken_tr = set()
    for dist, j, i in pairs:
        if dist > a.gate or j in taken_tr or i in used: continue
        active[j].append(i); taken_tr.add(j); used.add(i)
    for i in idx:
        if i not in used:
            tr = [i]; tracks.append(tr); active.append(tr)
print(f'{a.npz}: {len(B)} blobs, {len(tracks)} tracks')
print(' id   t_start  t_end  dur   path  net  speed  rng_min rng_med  zrefl[min-max]  top   width  nrefl  I   nscans')
out = []
for k, tr in enumerate(tracks):
    T = B[tr]; dur = T[-1, 0] - T[0, 0]
    if dur < a.min_len: continue
    xy = T[:, 1:3]
    # smooth over 1 s windows to avoid jitter-inflated path
    path = np.sum(np.hypot(*np.diff(xy[::5], axis=0).T)) if len(xy) > 5 else 0
    net = np.hypot(*(xy[-1] - xy[0]))
    g = lambda c: T[:, col[c]]
    out.append((k, T[0, 0] - t0, T[-1, 0] - t0, dur, path, net, path / max(dur, 1e-3), g('range').min(), np.median(g('range')),
                np.median(g('zmin')), np.median(g('zmax')), np.median(g('obj_top')), np.median(g('obj_width')),
                np.median(g('n_refl')), np.median(g('I_med')), len(tr)))
for o in sorted(out, key=lambda o: -o[4]):
    print('%4d %7.1f %7.1f %5.1f %6.1f %5.1f %5.2f %6.1f %6.1f   %5.2f-%5.2f   %5.2f %5.2f %5.0f %4.0f %5d' % o)
