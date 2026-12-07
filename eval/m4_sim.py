#!/usr/bin/env python3
"""M4 closed-loop check (simulation, no ROS, no robot): a simulated robot follows the recorded operator track with the
follow goal and the velocity gate of follow_goal_updater (the C++ core through follow_goal_offline, step by step).

World: curb_test's traversability grids of one replay run pasted into one class mosaic (latest observation wins, the
whole run: a prior map of the road, not live perception), plus the operator's body (0.3 m) as lethal. Reference edge:
the recorded reference edge curves (conf >= 0.5) of the whole run as points in the map, refitted as a quadratic in the simulated
robot frame each step. The operator track comes from the offline tracker (tracker odom), moved into the grid frame by
a rigid fit of the two robot pose streams. Controller: a pure-pursuit stand-in for Nav2 (heading to the goal, speed
min(limit, distance)); the gate sits after it, as on the robot.

usage: m4_sim.py <run_dir> <bag_name> <tracker_in.txt> <mission.states> <out_prefix> [switch_t=172] [key=value ...]
out: <out_prefix>.txt (report per FOLLOWING segment), <out_prefix>_seg<k>.png (top view)."""
import os, sys, subprocess, numpy as np
from rosbag2_py import Info

EXE = os.environ.get('FOLLOW_GOAL_OFFLINE', os.path.dirname(os.path.abspath(__file__)) +
                     '/../install/follow_goal_updater/lib/follow_goal_updater/follow_goal_offline')
DT, CROP, BODY, EDGE_WIN = 0.1, 20.0, 0.3, 20.0  # step [s], world crop [m], operator body radius [m], edge points within +-this of now [s]


def rigid_fit(A, B):  # B ~ R A + t (2D)
    ca, cb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = (U @ Vt).T
    if np.linalg.det(R) < 0: Vt[-1] *= -1; R = (U @ Vt).T
    return R, cb - R @ ca


def main():
    run, bag, tin, states, pre = sys.argv[1:6]
    switch = 172.0; extra = []
    for a in sys.argv[6:]:
        if a.startswith('switch_t='): switch = float(a.split('=')[1])
        else: extra.append(a)
    kv = dict(a.split('=') for a in extra); standoff = float(kv.get('standoff', 1.5)); off = float(kv.get('edge_offset', 0.79))
    margin, vmax = 0.3, 1.0
    t0 = Info().read_metadata(f'/home/elechim/curb_test/bags/{bag}_2026-09-24_essential', 'mcap').starting_time.nanoseconds / 1e9
    D = np.load(f'{run}/traversability.npz')
    gt, org, cls, res, pose, edges = D['t'], D['origin'], D['cls'], float(D['res']), D['pose'], D['edges']
    # mosaic
    H, W = cls.shape[1:]; x0, y0 = org[:, 0].min(), org[:, 1].min()
    MW, MH = int(np.ceil((org[:, 0].max() - x0) / res)) + W, int(np.ceil((org[:, 1].max() - y0) / res)) + H
    M = np.full((MH, MW), 3, np.int8)
    for i in range(len(gt)):
        ix, iy = int(round((org[i, 0] - x0) / res)), int(round((org[i, 1] - y0) / res)); c = cls[i]
        sub = M[iy:iy + H, ix:ix + W]; k = c != 3; sub[k] = c[k]
    # points of the reference edge in the map: right side before switch_t, left after (one physical curb: the robot
    # turned around there)
    EP = []
    for e in edges:
        p = pose[np.argmin(abs(pose[:, 0] - e[0, 0]))]
        if abs(p[0] - e[0, 0]) > 0.1: continue
        side = 1 if e[0, 0] - t0 < switch else 0
        if True:
            if e[side, 1] and e[side, 2] >= 0.5:
                xs = np.arange(-2.0, 4.01, 0.5); ys = e[side, 4] + e[side, 5] * xs + e[side, 6] * xs ** 2
                c, s = np.cos(p[3]), np.sin(p[3])
                EP += list(zip(p[1] + c * xs - s * ys, p[2] + s * xs + c * ys, [e[0, 0]] * len(xs)))
    EP = np.array(EP)
    # tracker odom -> grid frame
    S = np.array([[float(v) for v in l.split()[1:5]] for l in open(tin) if l[0] == 'S'])
    idx = [np.argmin(abs(pose[:, 0] - t)) for t in S[:, 0]]; ok = abs(pose[idx, 0] - S[:, 0]) < 0.05
    R, T = rigid_fit(S[ok, 1:3], pose[np.array(idx)[ok], 1:3]); dyaw = np.arctan2(R[1, 0], R[0, 0])
    fit_err = np.linalg.norm((R @ S[ok, 1:3].T).T + T - pose[np.array(idx)[ok], 1:3], axis=1)
    st = [l.split() for l in open(states)]
    ts = np.array([float(s[0]) for s in st]); fol = np.array([s[1] == 'FOLLOWING' for s in st]); sid = np.array([int(s[2]) for s in st])
    O = np.array([[float(s[3]), float(s[4])] for s in st]); O = (R @ np.nan_to_num(O).T).T + T
    # segments: lock (LOCKING -> FOLLOWING) until IDLE
    segs = []; cur = None
    for i, s in enumerate(st):
        if s[1] in ('FOLLOWING', 'AMBIGUOUS', 'FOLLOWING_UNSEEN', 'LOST_HOLD'):
            if cur is None: cur = [i, i]
            cur[1] = i
        elif cur is not None: segs.append(cur); cur = None
    if cur: segs.append(cur)
    proc = subprocess.Popen([EXE] + extra, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def ask(line, two=None):
        proc.stdin.write(line + '\n' + (two + '\n' if two is not None else '')); proc.stdin.flush()
        return proc.stdout.readline().rstrip('\n')

    rep = [f'M4 closed-loop simulation: run {os.path.basename(run)}, bag {bag}; standoff {standoff} m, '
           f'speed <= operator + {margin} m/s (cap {vmax}); tracker->grid frame fit: rotation {np.degrees(dyaw):.2f} deg, '
           f'residual median {np.median(fit_err):.2f} m, max {fit_err.max():.2f} m']
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    for k, (a, b) in enumerate(segs):
        ta, tb = ts[a], ts[b]
        p = pose[np.argmin(abs(pose[:, 0] - (ta + t0)))]; rx, ry, ryaw = p[1:]
        log = []; t = ta; v_prev = 0.0
        while t <= tb:
            j = np.argmin(abs(ts - t)); following = fol[j]; ox, oy = O[j]
            m = (abs(ts - ts[j]) <= 0.5) & (sid == sid[j]) & fol; sp = 0.0
            if m.sum() >= 3:
                i1, i2 = np.where(m)[0][[0, -1]]; sp = np.hypot(*(O[i2] - O[i1])) / max(ts[i2] - ts[i1], 1e-3)
            c, s = np.cos(ryaw), np.sin(ryaw); dx, dy = ox - rx, oy - ry; lx, ly = c * dx + s * dy, -s * dx + c * dy
            side = 1 if t < switch else 0
            # reference edge refit in the sim frame
            E = EP; ev = (0, 0, 0, 0, 0)
            if len(E):
                ex, ey = c * (E[:, 0] - rx) + s * (E[:, 1] - ry), -s * (E[:, 0] - rx) + c * (E[:, 1] - ry)
                q = (ex > -2) & (ex < 10) & (abs(ey) < 6) & (abs(E[:, 2] - t0 - t) < EDGE_WIN)
                if q.sum() >= 10 and np.ptp(ex[q]) > 3:  # trimmed refit: spurious edge stretches of other moments out
                    xq, yq = ex[q], ey[q]; A = np.polyfit(xq, yq, 2)
                    for tol in (0.6, 0.3, 0.2):
                        k_in = abs(yq - np.polyval(A, xq)) < tol
                        if k_in.sum() < 10: break
                        A = np.polyfit(xq[k_in], yq[k_in], 2)
                    k_in = abs(yq - np.polyval(A, xq)) < 0.2
                    if k_in.mean() > 0.6 and np.ptp(xq[k_in]) > 3: ev = (1, 0.9, A[2], A[1], A[0])
            # crop of the mosaic around the sim robot, axis-aligned in the grid frame, with the operator's body
            n = int(CROP / res); gx, gy = rx - CROP / 2, ry - CROP / 2
            ix, iy = int(np.floor((gx - x0) / res)), int(np.floor((gy - y0) / res)); gx, gy = x0 + ix * res, y0 + iy * res
            C = np.full((n, n), 3, np.int8)
            sx0, sy0 = max(ix, 0), max(iy, 0); sx1, sy1 = min(ix + n, MW), min(iy + n, MH)
            if sx1 > sx0 and sy1 > sy0: C[sy0 - iy:sy1 - iy, sx0 - ix:sx1 - ix] = M[sy0:sy1, sx0:sx1]
            if following:
                yy, xx = np.mgrid[0:n, 0:n]; C[np.hypot(gx + (xx + .5) * res - ox, gy + (yy + .5) * res - oy) < BODY] = 2
            hdr = 'F %.3f %.4f %.4f %.4f %d %.3f %.6f %.6f %.6f %d %.4f %.4f %.6f %.4f %.4f %.4f %d %d' % (
                t, lx if following else 99, ly if following else 0, sp, *ev[:2], *ev[2:], side, rx, ry, ryaw, gx, gy, res, n, n)
            out = ask(hdr, ''.join('0123'[v] for v in C.ravel()))
            f, why = out.split(' | '); f = f.split(); hold = int(f[1]) or not following
            gxr, gyr, lim = float(f[2]), float(f[3]), float(f[7])
            # pure-pursuit stand-in for Nav2
            vx = wz = 0.0
            if not hold:
                dist = np.hypot(gxr, gyr); err = np.arctan2(gyr, gxr)
                wz = float(np.clip(1.5 * err, -1.0, 1.0)); vx = float(max(0.0, min(lim, dist) * np.cos(err)))
            g = ask('G %.5f %.5f %d %d %d %.4f %.4f %.4f' % (vx, wz, following, following, hold, lx, ly, lim))
            gv, gw = map(float, g.split(' | ')[0].split())
            v = float(np.clip(gv, v_prev - 1.0 * DT, v_prev + 1.0 * DT)) if gv > v_prev else gv  # accel limit; brakes at once
            v_prev = v
            rx += v * np.cos(ryaw) * DT; ry += v * np.sin(ryaw) * DT; ryaw += gw * DT
            jx, jy = int((rx - x0) // res), int((ry - y0) // res)
            cell = int(M[jy, jx]) if 0 <= jx < MW and 0 <= jy < MH else 3
            de = np.nan
            if ev[0]:  # robot centre to the refitted reference edge (before this step's motion)
                xx = np.linspace(-3, 3, 601); de = np.min(np.hypot(xx, ev[2] + ev[3] * xx + ev[4] * xx ** 2))
            mode = 0 if hold else (1 if int(f[5]) else 2)
            log.append((t, rx, ry, ox, oy, following, np.hypot(ox - rx, oy - ry), v, sp, lim, cell, de, hold, mode))
            t += DT
        L = np.array(log); F = L[L[:, 5] == 1]; mv = L[:, 7] > 0.05
        dmin = F[:, 6].min() if len(F) else np.nan
        exc = L[mv, 7] - np.minimum(L[mv, 8] + margin, vmax).clip(min=0.2) if mv.any() else np.array([0.0])
        de = L[mv, 11]; de = de[~np.isnan(de)]
        rep.append(f'\nsegment {k}: {ta:.1f}-{tb:.1f} s ({tb - ta:.0f} s), FOLLOWING {len(F) * DT:.0f} s, moving {mv.sum() * DT:.0f} s, '
                   f'path {np.sum(np.hypot(np.diff(L[:, 1]), np.diff(L[:, 2]))):.1f} m')
        rep.append(f'  robot-operator distance while FOLLOWING: min {dmin:.2f} m, median {np.median(F[:, 6]) if len(F) else np.nan:.2f} m; '
                   f'below standoff: {np.sum(F[:, 6] < standoff - 1e-6) if len(F) else 0} steps')
        rep.append(f'  robot moved while not FOLLOWING: {np.sum(mv & (L[:, 5] == 0))} steps')
        rep.append(f'  speed over the limit (operator + margin): max {exc.max():+.2f} m/s')
        rep.append(f'  robot cell while moving: ' + ', '.join(f'{["road", "degraded", "lethal", "unknown"][c]} {int(np.sum(L[mv, 10] == c))}' for c in range(4)))
        rep.append(f'  steps FOLLOWING: hold {int(np.sum(F[:, 13] == 0))}, corridor goal {int(np.sum(F[:, 13] == 1))}, straight-line goal (no edge) {int(np.sum(F[:, 13] == 2))}')
        if len(de): rep.append(f'  robot to the reference edge while moving (corridor known): median {np.median(de):.2f}, p5 {np.percentile(de, 5):.2f}, '
                               f'p95 {np.percentile(de, 95):.2f} m (target {off})')
        fig, ax = plt.subplots(figsize=(8, 6))
        xs, ys = L[:, 1], L[:, 2]; pad = 6
        bx0, bx1 = min(xs.min(), L[:, 3][L[:, 5] == 1].min() if len(F) else xs.min()) - pad, max(xs.max(), F[:, 3].max() if len(F) else xs.max()) + pad
        by0, by1 = min(ys.min(), F[:, 4].min() if len(F) else ys.min()) - pad, max(ys.max(), F[:, 4].max() if len(F) else ys.max()) + pad
        i0, i1, j0, j1 = [int(v) for v in ((bx0 - x0) / res, (bx1 - x0) / res, (by0 - y0) / res, (by1 - y0) / res)]
        i0, j0 = max(i0, 0), max(j0, 0)
        from matplotlib.colors import ListedColormap
        ax.imshow(M[j0:j1, i0:i1], origin='lower', extent=(x0 + i0 * res, x0 + i1 * res, y0 + j0 * res, y0 + j1 * res),
                  cmap=ListedColormap(['#d9d9d9', '#f2d16b', '#7a1f1f', 'white']), vmin=0, vmax=3, interpolation='nearest')
        if len(EP): ax.plot(EP[:, 0], EP[:, 1], ',', c='g')
        ax.plot(F[:, 3], F[:, 4], '.', c='orange', ms=2, label='operator (tracker, FOLLOWING)')
        ax.plot(xs, ys, '-', c='b', lw=1.2, label='simulated robot')
        ax.set_xlim(bx0, bx1); ax.set_ylim(by0, by1); ax.set_aspect('equal'); ax.legend(fontsize=8, loc='best')
        ax.set_title(f'segment {k}: {ta:.0f}-{tb:.0f} s; min distance {dmin:.2f} m'); fig.tight_layout()
        fig.savefig(f'{pre}_seg{k}.png', dpi=110); plt.close(fig)
    proc.stdin.close(); proc.wait()
    open(pre + '.txt', 'w').write('\n'.join(rep) + '\n'); print('\n'.join(rep))


if __name__ == '__main__':
    main()
