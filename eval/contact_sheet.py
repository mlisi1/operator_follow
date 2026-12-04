#!/usr/bin/env python3
"""Contact sheet of front|back RGB every <step> s for a bag, to find operator segments by eye.
usage: contact_sheet.py <bag_dir> <out_png> [step=5] [t_from=0] [t_to=inf]"""
import sys
import numpy as np, cv2, rosbag2_py
from bagio import reader, stamp
bag, out = sys.argv[1], sys.argv[2]
step = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0
ta = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
tb = float(sys.argv[5]) if len(sys.argv) > 5 else 1e9
info = rosbag2_py.Info().read_metadata(bag, 'mcap'); t0 = info.starting_time.nanoseconds / 1e9
cams = ['/front_camera/camera/color/image_raw/compressed', '/back_camera/camera/color/image_raw/compressed']
nxt = {c: ta for c in cams}; tiles = {}
for tp, m, _ in reader(bag, cams, start_abs=t0 + ta):
    t = stamp(m) - t0
    if t > tb: break
    if t >= nxt[tp]:
        img = cv2.resize(cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR), (400, 225))
        k = round((nxt[tp] - ta) / step); tiles.setdefault(k, {})[tp] = img; nxt[tp] += step
rows = []
for k in sorted(tiles):
    pair = [tiles[k].get(c, np.zeros((225, 400, 3), np.uint8)) for c in cams]
    row = np.hstack([pair[0], np.full((225, 6, 3), 255, np.uint8), pair[1]])
    cv2.putText(row, f'{ta + k * step:.0f}s', (5, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
    rows.append(row)
cols = 3  # rows of pairs arranged in 3 columns
H = [np.hstack(rows[i:i + cols] + [np.zeros_like(rows[0])] * (cols - len(rows[i:i + cols]))) for i in range(0, len(rows), cols)]
cv2.imwrite(out, np.vstack(H)); print(out, len(rows))
