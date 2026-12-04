#!/usr/bin/env python3
"""Extract labelling frames from a bag at a fixed rate (default 2 Hz).

Each frame has:
- the VLP16 scan in base_link (non-ground points within max_range, plus intensity);
- the robot pose (base_link x, y, yaw) at the scan stamp, from --pose_source:
  glim (default): /glim_ros/odom (lidar odometry of imu_link, converted to base_link);
  ekf: the odom->base_link TF of the EKF. In these bags the EKF heading is wrong for long
  stretches (strada 190-200 s: the robot seems to reverse while it drives forward), which
  corrupts labels interpolated in odom; GLIM is consistent with the cameras there.
- front and back RGB thumbnails (JPEG bytes), matched by header stamp.

usage: label_cache.py <bag_dir> <out.npz> [--rate 2] [--max_range 25] [--from s] [--to s] [--pose_source glim|ekf]
"""
import argparse, os
import numpy as np, cv2, rosbag2_py
from bagio import reader, stamp, cloud_to_struct, local_ground_height

LIDAR = np.array([0.03, 0.029, 0.6])  # base_link -> velodyne (bag /tf_static, identity rotation)
IMU = np.array([0.222, 0.026])        # base_link -> imu_link (bag /tf_static, identity rotation)
CAMS = ['front_camera', 'back_camera']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag'); ap.add_argument('out')
    ap.add_argument('--rate', type=float, default=2.0)
    ap.add_argument('--max_range', type=float, default=25.0)
    ap.add_argument('--from', dest='t_from', type=float, default=0.0)
    ap.add_argument('--to', dest='t_to', type=float, default=1e9)
    ap.add_argument('--thumb_w', type=int, default=640)
    ap.add_argument('--pose_source', choices=['glim', 'ekf'], default='glim')
    a = ap.parse_args()
    t0 = rosbag2_py.Info().read_metadata(a.bag, 'mcap').starting_time.nanoseconds / 1e9

    poses = []; imgs = {c: [] for c in CAMS}; pending = []; frames = []
    nxt = a.t_from

    def pose_at(t):
        P = np.asarray(poses)
        i = np.searchsorted(P[:, 0], t)
        if i <= 0 or i >= len(P): return None
        w = (t - P[i - 1, 0]) / (P[i, 0] - P[i - 1, 0])
        dyaw = np.arctan2(np.sin(P[i, 3] - P[i - 1, 3]), np.cos(P[i, 3] - P[i - 1, 3]))
        return (*(P[i - 1, 1:3] * (1 - w) + P[i, 1:3] * w), P[i - 1, 3] + w * dyaw)

    def thumb(c, t):
        if not imgs[c]: return b''
        ts, m = min(imgs[c], key=lambda e: abs(e[0] - t))
        if abs(ts - t) > 0.1: return b''
        im = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        h = int(im.shape[0] * a.thumb_w / im.shape[1])
        return cv2.imencode('.jpg', cv2.resize(im, (a.thumb_w, h)), [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()

    def process(m):
        t = stamp(m); pose = pose_at(t)
        if pose is None: return
        s = cloud_to_struct(m)
        P = np.c_[s['x'], s['y'], s['z'], s['intensity']].astype(np.float64); P = P[np.isfinite(P).all(1)]
        xb = P[:, :3] + LIDAR
        hag = local_ground_height(xb)
        r = np.hypot(xb[:, 0], xb[:, 1])
        keep = (hag > 0.15) & (hag < 2.8) & (r < a.max_range)
        pts = np.c_[xb[keep, :2], hag[keep], P[keep, 3]].astype(np.float32)  # x, y, height above ground, I
        frames.append(dict(t=t - t0, stamp=t, pose=np.array(pose), pts=pts,
                           front=thumb('front_camera', t), back=thumb('back_camera', t)))

    pose_topic = '/glim_ros/odom' if a.pose_source == 'glim' else '/tf'
    topics = [pose_topic, '/velodyne_points'] + [f'/{c}/camera/color/image_raw/compressed' for c in CAMS]
    for tp, m, _ in reader(a.bag, topics, start_abs=t0 + max(0.0, a.t_from - 2.0)):
        if tp == '/glim_ros/odom':
            q = m.pose.pose.orientation
            yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            c_, s_ = np.cos(yaw), np.sin(yaw)
            x = m.pose.pose.position.x - (c_ * IMU[0] - s_ * IMU[1])
            y = m.pose.pose.position.y - (s_ * IMU[0] + c_ * IMU[1])
            poses.append((stamp(m), x, y, yaw))
            continue
        if tp == '/tf':
            for tr in m.transforms:
                if tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_link':
                    q = tr.transform.rotation
                    poses.append((stamp(tr), tr.transform.translation.x, tr.transform.translation.y,
                                  np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
            continue
        if tp.endswith('compressed'):
            c = tp.split('/')[1]; imgs[c].append((stamp(m), m)); imgs[c] = imgs[c][-40:]
        else:
            tr = stamp(m) - t0
            if tr > a.t_to: break
            if tr >= nxt:
                pending.append(m); nxt = max(nxt + 1.0 / a.rate, tr)
        # wait until images stamped after the scan and a newer pose have arrived
        while pending and poses and poses[-1][0] > stamp(pending[0]) + 0.15 and \
                all(imgs[c] and imgs[c][-1][0] > stamp(pending[0]) + 0.05 for c in CAMS):
            process(pending.pop(0))
    for m in pending: process(m)

    np.savez(a.out, t=np.array([f['t'] for f in frames]), stamp=np.array([f['stamp'] for f in frames]),
             pose=np.array([f['pose'] for f in frames]),
             pts=np.array([f['pts'] for f in frames] + [None], dtype=object)[:-1],
             front=np.array([f['front'] for f in frames] + [None], dtype=object)[:-1],
             back=np.array([f['back'] for f in frames] + [None], dtype=object)[:-1],
             bag=os.path.abspath(a.bag), t0=t0, pose_source=a.pose_source)
    print(f'{a.out}: {len(frames)} frames, {sum(len(f["pts"]) for f in frames) / max(1, len(frames)):.0f} pts/frame')


if __name__ == '__main__':
    main()
