#!/usr/bin/env python3
"""M4 replay check of the follow goal (no Nav2, no motion): for every traversability grid of a curb_test replay run
while the tracker is FOLLOWING, compute the goal with the C++ core (follow_goal_offline) from the operator track, the
reference edge and the class grid, and check:
  - the goal is never closer than the standoff to the operator and never behind the robot;
  - the goal is never on a lethal or unknown cell;
  - on the corridor, the goal is edge_offset from the reference edge (the edge-preference target line);
  - when the operator walks off the road the goal stays on it.
The robot was driven by hand in the recorded bag, so this checks each goal against the scene at that instant, not a
closed-loop follow.

usage: m4_eval.py <run_dir> <bag_name> <tracker_in.txt> <mission.states> <out_prefix> [switch_t=172] [key=value ...]
  switch_t: bag-relative time where the reference side changes from right to left (strada: 172 s, curb_test).
out: <out_prefix>.txt (report), <out_prefix>.png (goal lateral offset and checks over time)."""
import os, sys, subprocess, numpy as np
from collections import Counter
from rosbag2_py import Info

EXE = os.environ.get('FOLLOW_GOAL_OFFLINE', os.path.dirname(os.path.abspath(__file__)) +
                     '/../install/follow_goal_updater/lib/follow_goal_updater/follow_goal_offline')
EDGE_OFFSET, STANDOFF = 0.79, 1.5


def main():
    run, bag, tin, states, pre = sys.argv[1:6]
    switch = 172.0; extra = []
    for a in sys.argv[6:]:
        if a.startswith('switch_t='): switch = float(a.split('=')[1])
        else: extra.append(a)
    kv = dict(a.split('=') for a in extra)
    standoff = float(kv.get('standoff', STANDOFF)); off = float(kv.get('edge_offset', EDGE_OFFSET))
    t0 = Info().read_metadata(f'/home/elechim/curb_test/bags/{bag}_2026-09-24_essential', 'mcap').starting_time.nanoseconds / 1e9
    D = np.load(f'{run}/traversability.npz')
    gt, org, cls, res, pose, edges = D['t'], D['origin'], D['cls'], float(D['res']), D['pose'], D['edges']
    # tracker robot poses (its own odom frame) and operator states
    S = np.array([[float(v) for v in l.split()[1:5]] for l in open(tin) if l[0] == 'S'])  # t x y yaw
    st = [l.split() for l in open(states)]
    ts = np.array([float(s[0]) + t0 for s in st])
    fol = np.array([s[1] == 'FOLLOWING' for s in st]); sid = np.array([int(s[2]) for s in st])
    oxy = np.array([[float(s[3]), float(s[4])] for s in st])
    lines, rows = [], []
    for i, t in enumerate(gt):
        j = np.argmin(abs(ts - t))
        if abs(ts[j] - t) > 0.1 or not fol[j]: continue
        k = np.argmin(abs(S[:, 0] - ts[j])); _, sx, sy, syaw = S[k]
        dx, dy = oxy[j] - (sx, sy); c, s = np.cos(syaw), np.sin(syaw)
        ox, oy = c * dx + s * dy, -s * dx + c * dy
        # operator ground speed over +-0.5 s, same id
        m = (abs(ts - ts[j]) <= 0.5) & (sid == sid[j]) & fol
        sp = 0.0
        if m.sum() >= 3:
            a, b = np.where(m)[0][[0, -1]]; sp = np.hypot(*(oxy[b] - oxy[a])) / max(ts[b] - ts[a], 1e-3)
        p = pose[np.argmin(abs(pose[:, 0] - t))]
        if abs(p[0] - t) > 0.1: continue
        e = edges[np.argmin(abs(edges[:, 0, 0] - t))]
        side = 1 if t - t0 < switch else 0
        ev = e[side] if abs(e[side, 0] - t) < 0.3 else np.zeros(8)
        H, W = cls[i].shape
        lines.append('F %.4f %.4f %.4f %.4f %d %.4f %.6f %.6f %.6f %d %.4f %.4f %.6f %.4f %.4f %.4f %d %d\n' % (
            t, ox, oy, sp, int(ev[1]), ev[2], ev[4], ev[5], ev[6], side, p[1], p[2], p[3], org[i][0], org[i][1], res, W, H))
        lines.append(''.join('0123'[min(max(int(v), 0), 3)] for v in cls[i].ravel()) + '\n')
        rows.append(dict(i=i, t=t - t0, ox=ox, oy=oy, sp=sp, side=side, e=ev, p=p))
    r = subprocess.run([EXE] + extra, input=''.join(lines), capture_output=True, text=True, check=True)
    out = r.stdout.splitlines(); assert len(out) == len(rows)
    rep, bad, ser = [], [], []
    reasons = Counter(); n_goal = 0; min_so = 1e9; on_cls = Counter(); lat = []; offroad = [0, 0]; behind = 0; pulled = 0
    for row, l in zip(rows, out):
        f, why = l.split(' | '); f = f.split(); hold = int(f[1]); gx, gy, gyaw = map(float, f[2:5]); onc, opoff = int(f[5]), int(f[6])  # f[7]: speed limit
        reasons[('hold: ' if hold else 'goal: ') + why] += 1
        if hold: ser.append((row['t'], np.nan, row['ox'], 0)); continue
        n_goal += 1
        d_so = np.hypot(gx - row['ox'], gy - row['oy']); min_so = min(min_so, d_so); pulled += d_so > 3.0
        if d_so < standoff - 1e-6: bad.append((row['t'], f'goal {d_so:.2f} m from the operator (< standoff)'))
        if gx < -1e-6: behind += 1; bad.append((row['t'], f'goal behind the robot (x {gx:.2f})'))
        p = row['p']; c, s = np.cos(p[3]), np.sin(p[3]); wx, wy = p[1] + c * gx - s * gy, p[2] + s * gx + c * gy
        i = row['i']; H, W = cls[i].shape; ix, iy = int((wx - org[i][0]) // res), int((wy - org[i][1]) // res)
        k = int(cls[i][iy, ix]) if 0 <= ix < W and 0 <= iy < H else 3
        on_cls[k] += 1
        if k in (2, 3): bad.append((row['t'], f'goal on class {k} cell'))
        if opoff: offroad[0] += 1; offroad[1] += k in (0, 1)
        dl = np.nan
        if onc:  # distance from the goal to the reference edge curve
            e = row['e']; xs = np.linspace(gx - 3, gx + 3, 601); ys = e[4] + e[5] * xs + e[6] * xs ** 2
            dl = np.min(np.hypot(xs - gx, ys - gy)); lat.append(dl)
            if abs(dl - off) > 0.05: bad.append((row['t'], f'goal {dl:.2f} m from the edge (target {off})'))
        ser.append((row['t'], dl, row['ox'], 1))
    L = np.array(lat)
    rep.append(f'M4 goal check: run {os.path.basename(run)}, bag {bag}, reference side right until {switch:.0f} s then left')
    rep.append(f'frames FOLLOWING with a grid: {len(rows)}; goals: {n_goal}; holds: {len(rows) - n_goal}')
    rep.append('reasons:'); rep += [f'  {v:5d}  {k}' for k, v in reasons.most_common()]
    rep.append(f'min goal-operator distance: {min_so:.2f} m (standoff {standoff})')
    rep.append(f'goal behind the robot: {behind}')
    rep.append(f'goals more than 3 m behind the operator (stepped back from unsafe/unknown cells, e.g. beyond the grid): {pulled}')
    rep.append('goal cell class: ' + ', '.join(f'{["road", "degraded", "lethal", "unknown"][k]} {v}' for k, v in sorted(on_cls.items())))
    if len(L): rep.append(f'corridor goals: {len(L)}; distance to the reference edge: median {np.median(L):.3f}, '
                          f'min {L.min():.3f}, max {L.max():.3f} m (target {off})')
    rep.append(f'operator off the road: {offroad[0]} goals, {offroad[1]} of them on road/degraded cells')
    rep.append(f'violations: {len(bad)}'); rep += [f'  {t:7.1f} s  {w}' for t, w in bad[:30]]
    open(pre + '.txt', 'w').write('\n'.join(rep) + '\n'); print('\n'.join(rep))
    try:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        A = np.array(ser); fig, ax = plt.subplots(2, 1, figsize=(11, 5), sharex=True)
        ax[0].plot(A[:, 0], A[:, 2], '.', ms=2, label='operator x (robot frame)')
        ax[0].plot(A[A[:, 3] == 0, 0], A[A[:, 3] == 0, 2], 'rx', ms=3, label='hold'); ax[0].axhline(standoff, ls=':', c='k')
        ax[0].set_ylabel('m'); ax[0].legend(loc='upper right', fontsize=8)
        ax[1].plot(A[:, 0], A[:, 1], '.', ms=2); ax[1].axhline(off, ls=':', c='k'); ax[1].set_ylabel('goal to edge [m]')
        ax[1].set_xlabel('bag time [s]'); ax[1].axvline(switch, c='g', lw=0.8); fig.tight_layout(); fig.savefig(pre + '.png', dpi=110)
    except ImportError:
        pass


if __name__ == '__main__':
    main()
