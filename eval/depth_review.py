#!/usr/bin/env python3
"""Contact sheet of depth person candidates (FLAG_GEOMETRY_OK) on that camera's colour image, to check by eye.
usage: depth_review.py <source_bag> <candidates_bag> <out.jpg> [n=48] [t_from t_to] [--cam=back|front]
Each tile: crop around the candidate (0-2 m high, 1.2 m wide), time, range, colour (Y/O/-)."""
import sys, numpy as np, cv2
from bagio import reader, stamp
from camgeom import project
from rosbag2_py import Info
CAM = next((a.split('=')[1] for a in sys.argv if a.startswith('--cam=')), 'back')
sys.argv = [a for a in sys.argv if not a.startswith('--cam=')]
src, cand, out = sys.argv[1:4]; N = int(sys.argv[4]) if len(sys.argv) > 4 else 48
t0 = Info().read_metadata(src, 'mcap').starting_time.nanoseconds / 1e9
win = (float(sys.argv[5]), float(sys.argv[6])) if len(sys.argv) > 6 else (-1e9, 1e9)
col = {round(stamp(m), 4): list(m.color) for _, m, _ in reader(cand, [f'/{CAM}_depth/colors'])}
C = []
for _, m, _ in reader(cand, [f'/{CAM}_depth/candidates']):
    t = stamp(m)
    if not win[0] <= t - t0 <= win[1]: continue
    cc = col.get(round(t, 4), [0] * len(m.candidates))
    for c, k in zip(m.candidates, cc if len(cc) == len(m.candidates) else [0] * len(m.candidates)):
        if c.flags & 1: C.append((t, c.position.x, c.position.y, c.position.z, c.range, c.height, k))
print('person candidates', len(C), 'in', len({c[0] for c in C}), 'frames; colour yellow', sum(c[6] == 1 for c in C),
      'orange', sum(c[6] == 2 for c in C))
if not C: sys.exit()
pick = [C[i] for i in np.unique(np.linspace(0, len(C) - 1, min(N, len(C))).astype(int))]
tiles = []
for t, x, y, g, r, h, k in pick:
    img = None
    for _, m, _ in reader(src, [f'/{CAM}_camera/camera/color/image_raw/compressed'], t - 0.3):
        if stamp(m) >= t - 0.02: img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR); break
    if img is None: continue
    c, okc = project(f'{CAM}_camera', np.array([[x, y, g + 1.0]]))
    if not okc[0]: continue
    m = 645.0 / r  # pixels per metre at the candidate
    u0, u1 = int(c[0, 0] - .6 * m), int(c[0, 0] + .6 * m); v0, v1 = int(c[0, 1] - 1.0 * m), int(c[0, 1] + 1.0 * m)
    pad = cv2.copyMakeBorder(img, 900, 900, 900, 900, cv2.BORDER_CONSTANT)  # partly outside the image: black
    crop = pad[v0 + 900:v1 + 900, u0 + 900:u1 + 900]
    if crop.size == 0: continue
    tile = cv2.resize(crop, (120, 200))
    cv2.putText(tile, f'{t - t0:.1f}', (2, 14), 0, .45, (255, 255, 255), 1)
    cv2.putText(tile, f'{r:.1f}m {"-YO"[k]}', (2, 194), 0, .45, (255, 255, 255), 1)
    tiles.append(tile)
cols = 12; rows = [tiles[i:i + cols] for i in range(0, len(tiles), cols)]
rows[-1] += [np.zeros_like(tiles[0])] * (cols - len(rows[-1]))
cv2.imwrite(out, np.vstack([np.hstack(r) for r in rows])); print('wrote', out)
