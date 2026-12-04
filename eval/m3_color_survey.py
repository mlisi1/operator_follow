#!/usr/bin/env python3
"""Largest vest-coloured patch near labelled people vs near other person-shaped candidates (cached frames).
usage: m3_color_survey.py <cache.npz> <tracker_in.txt> <labels.csv...>"""
import sys, numpy as np, cv2
from camgeom import project, CAMS
from labels import Labels
YAW_FIX = {'front_camera': 1.2, 'back_camera': 0.8}   # measured: patches lie this far right of the lidar direction [deg]
HUE = {'yellow': ((24, 38, 85, 100),), 'orange': ((0, 13, 120, 70), (174, 180, 120, 70))}  # (h0, h1, smin, vmin)
def masks(hsv):
    out = {}
    for c, rs in HUE.items():
        m = np.zeros(hsv.shape[:2], np.uint8)
        for h0, h1, s, v in rs: m |= cv2.inRange(hsv, (h0, s, v), (h1, 255, 255))
        out[c] = m
    return out
def patch(M, cam, x, y, sc, half=0.40, z0=0.5, z1=2.0, gz=-0.40):
    """{'yellow': area m^2, 'orange': area m^2} of the largest patch whose centre is near the person, or None."""
    H, W = next(iter(M.values())).shape; uv, ok = project(cam, np.array([[x, y, gz+1.1]]), sc)
    if not ok[0]: return None
    f = CAMS[cam]['K'][0, 0]*sc; m = f/np.hypot(x, y); u, v = uv[0]; u += f*np.tan(np.radians(YAW_FIX[cam]))
    a, b, c, e = int(u-.8*m), int(u+.8*m), int(v-(z1-1.1)*m), int(v+(1.1-z0)*m)
    if u-half*m < 0 or u+half*m > W: return None
    a, b, c, e = max(a, 0), min(b, W), max(c, 0), min(e, H)
    if e-c < 4: return None
    out = {}
    for k, img in M.items():
        n, _, st, ce = cv2.connectedComponentsWithStats(img[c:e, a:b]); best = 0.
        for j in range(1, n):
            w, h, ar = st[j, 2]/m, st[j, 3]/m, st[j, 4]/m/m
            if abs(ce[j, 0]+a-u) < half*m and st[j, 4] >= 6 and .10 <= w <= .9 and .10 <= h <= 1.5 and ar/(w*h) > .3: best = max(best, ar)
        out[k] = best
    return out
if __name__ == '__main__':
    z = np.load(sys.argv[1], allow_pickle=True); d = {k: z[k] for k in ('stamp', 't', 'front', 'back')}
    F = []; cur = None
    for l in open(sys.argv[2]):
        a = l.split()
        if a[0] == 'S': cur = [float(a[1]), []]; F.append(cur)
        else: cur[1].append([float(v) for v in a])
    T = np.array([f[0] for f in F]); fs = {round(float(s), 4): i for i, s in enumerate(d['stamp'])}; A = {}
    for fn in sys.argv[3:]:
        L = Labels.load(fn)
        for (s, pid), r in L.rows.items():
            if r['visible']: A.setdefault(fs[s], []).append((L.meta['ids'][str(pid)]['class'], r['x_base'], r['y_base']))
    R = {'yellow': [], 'orange': [], 'other': []}
    for i, lab in A.items():
        Q = [(c, x, y) for c, x, y in lab]
        for c in F[np.abs(T-d['stamp'][i]).argmin()][1]:
            if int(c[4]) & 1 and c[2] < 15 and min(np.hypot(c[0]-x, c[1]-y) for _, x, y in lab) > 1.5: Q.append(('other', c[0], c[1]))
        for cam, key in (('front_camera', 'front'), ('back_camera', 'back')):
            if not len(d[key][i]): continue
            im = cv2.imdecode(np.frombuffer(d[key][i], np.uint8), 1); sc = im.shape[1]/1280; M = masks(cv2.cvtColor(im, cv2.COLOR_BGR2HSV))
            for c, x, y in Q:
                p = patch(M, cam, x, y, sc)
                if p: R[c].append((np.hypot(x, y), p['yellow'], p['orange'], d['t'][i]))
    for c, q in R.items():
        for lo, hi in ((0, 6), (6, 10), (10, 15), (15, 25)):
            a = np.array([r for r in q if lo <= r[0] < hi])
            if len(a): print(f'{c:7s}{lo:3d}-{hi:2d} m n={len(a):4d} ' + ' '.join(f'{n} p10/50/90 {np.percentile(a[:,k],[10,50,90]).round(3)} share>=.02/.05/.1: {[round(float((a[:,k]>=t).mean()),2) for t in (.02,.05,.1)]}' for n, k in (('Y',1),('O',2))))
