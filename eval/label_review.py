#!/usr/bin/env python3
"""Split labels into smooth pieces and draw a camera crop for each, for review. Never edits the labels.
usage: label_review.py <cache.npz> <labels.csv> <out_dir>
A piece is one id with no gap > 1.6 s and no step faster than 2.5 m/s (walking is about 1.5)."""
import sys, os
import numpy as np, cv2
from labels import Labels
from camgeom import project, CAMS

def pieces(L, max_gap=1.6, max_speed=2.5):
    out = []
    for pid in L.ids():
        S, V, X, Y = L.track(pid); cur = []
        for k in range(len(S)):
            if not V[k]:
                if cur: out.append((pid, cur))
                cur = []; continue
            if cur:
                j = cur[-1]; dt = S[k] - S[j]
                if dt > max_gap or np.hypot(X[k]-X[j], Y[k]-Y[j]) / dt > max_speed:
                    out.append((pid, cur)); cur = []
            cur.append(k)
        if cur: out.append((pid, cur))
    return [(p, L.track(p)[0][c]) for p, c in out]

def crop(d, i, x, y, size=150):
    best = None
    for cam, key in (('front_camera', 'front'), ('back_camera', 'back')):
        if not len(d[key][i]): continue
        im = cv2.imdecode(np.frombuffer(d[key][i], np.uint8), 1); sc = im.shape[1] / CAMS[cam]['size'][0]
        uv, ok = project(cam, np.array([[x, y, 0.5]]), sc)
        if not ok[0]: continue
        u, v = uv[0]; h = int(np.clip(330 / np.hypot(x, y), 25, 110))
        pad = cv2.copyMakeBorder(im, h, h, h, h, cv2.BORDER_CONSTANT)
        c = cv2.resize(pad[int(v):int(v)+2*h, int(u):int(u)+2*h], (size, size))
        cv2.line(c, (size//2, 0), (size//2, 18), (0, 255, 0), 2); best = c
    return best if best is not None else np.full((size, size, 3), 60, np.uint8)

if __name__ == '__main__':
    d = np.load(sys.argv[1], allow_pickle=True); L = Labels.load(sys.argv[2]); out = sys.argv[3]; os.makedirs(out, exist_ok=True)
    fs = {round(float(s), 4): i for i, s in enumerate(d['stamp'])}; rows = []
    P = pieces(L); print('pieces', len(P), 'single', sum(len(s) == 1 for _, s in P))
    for n, (pid, S) in enumerate(P):
        if len(S) < 3: continue
        pick = S[np.unique(np.linspace(0, len(S)-1, 8).astype(int))]; tiles = []; tape = 0
        for s in S:
            r = L.rows[(round(float(s), 4), pid)]; p = d['pts'][fs[round(float(s), 4)]]
            tape += (p[np.hypot(p[:,0]-r['x_base'], p[:,1]-r['y_base']) < .5, 3] >= 101).any()
        for s in pick:
            r = L.rows[(round(float(s), 4), pid)]; i = fs[round(float(s), 4)]; c = crop(d, i, r['x_base'], r['y_base'])
            cv2.putText(c, f"{d['t'][i]:.1f}s {np.hypot(r['x_base'], r['y_base']):.0f}m", (3, 145), 0, .42, (0, 255, 255), 1); tiles.append(c)
        tiles += [np.zeros((150,150,3),np.uint8)]*(8-len(tiles)); row = np.hstack(tiles)
        cv2.putText(row, f'P{n} id{pid} n{len(S)} tape{tape}', (3, 32), 0, .5, (255, 255, 255), 2); rows.append(row)
        print(f'P{n} id{pid} {S[0]-d["stamp"][0]+d["t"][0]:.1f}-{S[-1]-d["stamp"][0]+d["t"][0]:.1f} n={len(S)} tape={tape}')
    for k in range(0, len(rows), 7): cv2.imwrite(f'{out}/review_{k//7}.jpg', np.vstack(rows[k:k+7]))
