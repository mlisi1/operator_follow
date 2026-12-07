#!/usr/bin/env python3
"""Run tracker_offline with lock requests; compare with labels.
usage: m2_eval.py <in.txt> <cache.npz> <labels.csv> <pid> <t_lock> [--until t] [zone_x_min=.. ...]
Wrong = FOLLOWING but more than 1.0 m from the labelled person (checked at labelled frames). Such a label with
fewer than 5 lidar points within 0.4 m is reported apart (photo/lidar mismatch in the label)."""
import sys, subprocess, numpy as np
from labels import Labels, lidar_support
inp, cache, lab, pid, tl = sys.argv[1:6]; rest = sys.argv[6:]; until = 1e9
if '--until' in rest: i = rest.index('--until'); until = float(rest[i+1]); del rest[i:i+2]
d = np.load(cache, allow_pickle=True); off = d['stamp'][0]-d['t'][0]; tl = float(tl)
out = []; done = False; ok = True
for ln in open(inp):
    if ln[0] == 'S':
        t = float(ln.split()[1])-off; ok = t <= until
        if t >= tl and not done: out.append(f'L {t+off:.4f}\n'); done = True
    if ok: out.append(ln)
import os; exe = os.environ.get('TRACKER_OFFLINE', os.path.join(os.path.dirname(os.path.abspath(__file__)), '../install/operator_tracker/lib/operator_tracker/tracker_offline'))  # env: compare builds
r = subprocess.run([exe]+rest, input=''.join(out), capture_output=True, text=True)
for l in r.stderr.splitlines():
    a, b = l.split(' ', 1); print(f'  {float(a)-off:7.1f} {b}')
R = [l.split() for l in r.stdout.splitlines()]; T = np.array([float(x[0]) for x in R]); St = [x[1] for x in R]; XY = np.array([[float(x[3]), float(x[4])] for x in R])
from collections import Counter
sel = T-off >= tl; print('  seconds per state', {k: round(v*.1, 1) for k, v in Counter(s for s, q in zip(St, sel) if q).items()})
L = Labels.load(lab); S, V, X, Y = L.track(int(pid)); e = []; e2=[]; nolid = []
for s, x, y in zip(S, X, Y):
    k = int(np.abs(T-s).argmin())
    if abs(T[k]-s) > .06 or St[k] != 'FOLLOWING': continue
    q = np.hypot(*(XY[k]-[x, y]))
    if q > 1 and (lidar_support(d, s, x, y) or 0) < 5: nolid.append((round(s-off, 1), round(q, 1))); continue
    e.append(q); e2.append(s-off)
e = np.array(e)
if nolid: print(f'  left out, label with no lidar points under it (photo/lidar mismatch): {nolid}')
if len(e): print(f'  FOLLOWING at {len(e)} labels: error median {np.median(e):.2f} p95 {np.percentile(e,95):.2f} max {e.max():.2f} m; >1 m: {[(round(t,1),round(q,1)) for t,q in zip(e2,e) if q>1]}')
else: print('  never FOLLOWING at a label')
