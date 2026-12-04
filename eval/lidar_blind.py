#!/usr/bin/env python3
"""Share of lidar rays with a return, per 5 deg of direction (base_link, 0 = ahead, 90 = left), and the nearest
returns. usage: lidar_blind.py <bag> t1 t2 ..."""
import sys, numpy as np
from bagio import reader, stamp, cloud_to_struct
from rosbag2_py import Info
b = sys.argv[1]; t0 = Info().read_metadata(b, 'mcap').starting_time.nanoseconds/1e9
for tq in map(float, sys.argv[2:]):
    H = []; N = []
    for _, m, _ in reader(b, ['/velodyne_points'], t0+tq):
        if not t0+tq <= stamp(m): continue
        s = cloud_to_struct(m); ok = np.isfinite(s['x']) & (np.hypot(s['x'], s['y']) > .05)
        x, y, r = s['x'][ok], s['y'][ok], np.hypot(s['x'][ok], s['y'][ok]); a = np.degrees(np.arctan2(y, x)) % 360
        bins = (a//5).astype(int); H.append(np.bincount(bins, minlength=72)/(1824*16/72)); N.append([np.sort(r[bins == k])[:5].mean() if (bins == k).any() else np.nan for k in range(72)])
        if len(H) >= 5: break
    H = np.mean(H, 0); N = np.nanmean(N, 0)
    print(f't={tq} return share by 5 deg:'); print('  low (<0.35):', [(k*5, round(float(H[k]), 2)) for k in range(72) if H[k] < .35])
    print('  nearest return <1 m:', [(k*5, round(float(N[k]), 2)) for k in range(72) if N[k] < 1])
    print('  backward 140-250:', [(k*5, round(float(H[k]), 2), round(float(N[k]), 1)) for k in range(28, 50)])
