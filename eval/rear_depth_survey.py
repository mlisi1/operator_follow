#!/usr/bin/env python3
"""Does the back D456 depth see people in the lidar blind wedge (flag/pole, ~150 deg)?
For each time: back colour + aligned depth (nearest header stamp), depth back-projected to base_link, points
above the ground in the wedge sector, and an overlay image (colour | depth, wedge edges drawn).
usage: rear_depth_survey.py <bag> <out_dir> t1 t2 ... [--wedge 135,170]"""
import sys, os, gzip, numpy as np, cv2
from bagio import reader, stamp, cloud_to_struct
from camgeom import CAMS, OPT
from rosbag2_py import Info

DEPTH = '/back_camera/camera/aligned_depth_to_color/image_raw/zstd'
COLOR = '/back_camera/camera/color/image_raw/compressed'
INFO = '/back_camera/camera/aligned_depth_to_color/camera_info'
LIDAR = '/velodyne_points'


def decode_depth(msg):
    """The '/zstd' topic holds a small header (height, width, step, '16UC1') then gzip, not zstd. Returns mm."""
    d = bytes(msg.data); i = d.find(b'\x1f\x8b\x08')
    h, w = np.frombuffer(d[:8], np.uint32)
    z = np.frombuffer(gzip.decompress(d[i:]), np.uint16, count=int(h) * int(w)).reshape(int(h), int(w))
    return z


def depth_to_base(z_mm, K, step=4, zmax=10.0):
    """Depth image -> base_link points (N,3) and their pixel (N,2), every `step` pixels."""
    v, u = np.mgrid[0:z_mm.shape[0]:step, 0:z_mm.shape[1]:step]
    z = z_mm[v, u].astype(float) / 1000
    ok = (z > 0.2) & (z < zmax)
    u, v, z = u[ok], v[ok], z[ok]
    pc = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], 1)
    E = CAMS['back_camera']
    xyz = (E['R'] @ OPT.T @ pc.T).T + E['t']
    return xyz, np.stack([u, v], 1)


def main():
    a = [x for x in sys.argv[1:] if not x.startswith('--')]
    wedge = (135., 170.)
    for x in sys.argv[1:]:
        if x.startswith('--wedge'): wedge = tuple(map(float, x.split('=')[1].split(',')))
    bag, out, ts = a[0], a[1], list(map(float, a[2:]))
    os.makedirs(out, exist_ok=True)
    t0 = Info().read_metadata(bag, 'mcap').starting_time.nanoseconds / 1e9
    K = None
    for _, m, _ in reader(bag, [INFO], t0):
        K = np.array(m.k).reshape(3, 3); break
    print(f'wedge {wedge} deg; columns: t  n_depth_pts_in_wedge(h 0.3-2.2 m)  nearest_range  median_range  '
          f'max_height  n_lidar_pts_in_wedge(same h)')
    for tq in ts:
        got = {}
        for tp, m, _ in reader(bag, [DEPTH, COLOR, LIDAR], t0 + tq - 0.5):
            if stamp(m) < t0 + tq: continue
            got.setdefault(tp, m)
            if len(got) == 3: break
        z = decode_depth(got[DEPTH])
        xyz, uv = depth_to_base(z, K)
        az = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0])) % 360; r = np.hypot(xyz[:, 0], xyz[:, 1])
        ground = np.percentile(xyz[r < 4, 2], 5) if (r < 4).any() else xyz[:, 2].min()
        hh = xyz[:, 2] - ground
        w = (az >= wedge[0]) & (az <= wedge[1]) & (hh > 0.3) & (hh < 2.2)
        s = cloud_to_struct(got[LIDAR]); L = np.stack([s['x'], s['y'], s['z']], 1); L = L[np.isfinite(L).all(1)]
        la = np.degrees(np.arctan2(L[:, 1], L[:, 0])) % 360; lr = np.hypot(L[:, 0], L[:, 1])
        lw = (la >= wedge[0]) & (la <= wedge[1]) & (L[:, 2] - ground > 0.3) & (L[:, 2] - ground < 2.2) & (lr > 0.5)
        print(f'{tq:7.1f}  {w.sum():6d}  {np.min(r[w]) if w.any() else np.nan:5.2f}  '
              f'{np.median(r[w]) if w.any() else np.nan:5.2f}  {hh[w].max() if w.any() else np.nan:4.2f}  {lw.sum():5d}'
              f'   ground z {ground:+.2f}')
        img = cv2.imdecode(np.frombuffer(bytes(got[COLOR].data), np.uint8), cv2.IMREAD_COLOR)
        dz = cv2.applyColorMap(np.clip(z.astype(float) / 8000 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
        dz[z == 0] = 0; dz[z == 65535] = 0
        for p in uv[w]: cv2.circle(dz, (int(p[0]), int(p[1])), 2, (255, 255, 255), -1)
        for ang in wedge:  # wedge edge: a vertical line of rays at 3 m, 0-2 m high
            pts = np.array([[3 * np.cos(np.radians(ang)), 3 * np.sin(np.radians(ang)), h] for h in np.linspace(-.3, 2, 20)])
            from camgeom import project
            p, ok = project('back_camera', pts)
            for q in p[ok]:
                cv2.circle(img, (int(q[0]), int(q[1])), 4, (255, 0, 255), -1)
                cv2.circle(dz, (int(q[0]), int(q[1])), 4, (255, 0, 255), -1)
        both = np.hstack([cv2.resize(img, (640, 360)), cv2.resize(dz, (640, 360))])
        cv2.putText(both, f't={tq:.1f}s wedge pts {w.sum()} lidar {lw.sum()}', (10, 25), 0, .7, (255, 255, 255), 2)
        cv2.imwrite(f'{out}/rear_{tq:07.1f}.jpg', both)


if __name__ == '__main__':
    main()
