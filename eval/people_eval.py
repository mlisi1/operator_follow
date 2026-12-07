#!/usr/bin/env python3
"""All-hi-vis tracking vs labels. usage: people_eval.py <in.txt> <cache.npz> [labels.csv...] [--sheet out.jpg]
Recall: labelled hi-vis people with a CONFIRMED track within 0.8 m, seen in the last 0.5 s. Missed labels with no lidar
points under them (photo/lidar mismatch) are left out and listed. Tracks matching no
label are listed, not called false: not everyone was labelled."""
import sys, os, subprocess, numpy as np
from labels import Labels, lidar_support
a = sys.argv[1:]; sheet = None; opts = [v for v in a if '=' in v]; a = [v for v in a if '=' not in v]
if '--sheet' in a: i = a.index('--sheet'); sheet = a[i+1]; del a[i:i+2]
exe = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../install/operator_tracker/lib/operator_tracker/tracker_offline')
r = subprocess.run([exe, 'people'] + opts, stdin=open(a[0]), capture_output=True, text=True, check=True)
R = np.array([l.split() for l in r.stdout.splitlines()], float); z = np.load(a[1], allow_pickle=True)
d = {k: z[k] for k in ('t', 'stamp', 'pose', 'front', 'back')}; off = d['stamp'][0]-d['t'][0]
C = R[(R[:, 2] == 2) & (R[:, 8] <= .5)]; ids = np.unique(C[:, 1]); print('confirmed tracks', len(ids), '| person-seconds', round(len(C)*.1, 1), '| unsure-only tracks', len(set(R[R[:,2]==1,1])-set(ids)))
BIN = ((0, 6), (6, 10), (10, 15), (15, 25)); used = set()
for fn in a[2:]:
    L = Labels.load(fn); H = {}; seq = {}; nolid = []
    for (s, p), q in sorted(L.rows.items()):
        if not q['visible']: continue
        cl = L.meta['ids'].get(str(p), {}).get('class', '?'); rg = np.hypot(q['x_base'], q['y_base'])
        if rg >= BIN[-1][1]: continue  # beyond the last range bin
        k = C[np.abs(C[:, 0]-s) < .06]; D = np.hypot(k[:, 4]-q['x_odom'], k[:, 5]-q['y_odom']) if len(k) else np.array([9])
        ok = D.min() < .8
        if not ok and (lidar_support(z, s, q['x_odom'], q['y_odom']) or 0) < 5: nolid.append(round(s-off, 1)); continue
        H.setdefault((cl, [b for b in BIN if b[0] <= rg < b[1]][0]), []).append(ok)
        if ok: j = int(k[D.argmin(), 1]); used.add(j); seq.setdefault(p, []).append(j)
    for k in sorted(H): print(f'  {os.path.basename(fn)[:24]:24s} {k[0]:6s} {k[1][0]:2d}-{k[1][1]:2d} m recall {np.mean(H[k]):.2f} ({sum(H[k])}/{len(H[k])})')
    if nolid: print(f'   missed labels left out, no lidar points under them (photo/lidar mismatch): {len(nolid)} {nolid[:12]}')
    for p, q in seq.items(): print('   label', p, 'track ids', [v for i, v in enumerate(q) if i == 0 or q[i-1] != v])
for j in ids:
    q = C[C[:, 1] == j]
    print(f"  track {int(j):5d} {q[0,0]-off:6.1f}-{q[-1,0]-off:6.1f} n={len(q):4d} colour {['?','yellow','orange'][int(q[-1,3])]:6s} range {q[:,6].min():.0f}-{q[:,6].max():.0f} {'labelled' if j in used else ''}")
if sheet:
    import cv2
    from label_review import crop
    from labels import odom_to_base
    rows = []
    for j in ids:
        q = C[C[:, 1] == j]; fr = [(i, q[np.abs(q[:, 0]-d['stamp'][i]).argmin()]) for i in range(len(d['t'])) if np.abs(q[:, 0]-d['stamp'][i]).min() < .06]
        T = []
        for i, w in [fr[k] for k in np.unique(np.linspace(0, len(fr)-1, 7).astype(int))] if fr else []:
            bx, by = odom_to_base(d['pose'][i], w[4], w[5]); c = crop(d, i, bx, by, 120)
            cv2.putText(c, f"#{int(j)} {d['t'][i]:.0f}s {np.hypot(bx,by):.0f}m", (2, 116), 0, .36, (0, 255, 255), 1); T.append(c)
        if T: rows.append(np.hstack(T+[np.zeros((120, 120, 3), np.uint8)]*(7-len(T))))
    for k in range(0, len(rows), 16):
        b = rows[k:k+16]; b += [np.zeros_like(rows[0])]*(16-len(b) if len(rows) > 16 else 0)
        if len(b) > 8: b = [np.hstack([b[i], b[i+8] if i+8 < len(b) else np.zeros_like(b[0])]) for i in range(8)]
        cv2.imwrite(sheet.replace('.jpg', f'_{k//16}.jpg'), np.vstack(b))
