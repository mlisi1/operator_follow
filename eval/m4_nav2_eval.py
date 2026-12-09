#!/usr/bin/env python3
"""Summary of an M4 Nav2 replay (eval/m4_nav2.sh -> nav2.npz). Open loop: the robot moves as recorded, so these check
what Nav2 and the gate would command at each moment, not where a robot would end up.

usage: m4_nav2_eval.py <out_dir> [standoff=1.5] [lookahead=1.0]
"""
import os, re, sys
import numpy as np

FOLLOWING = 2


def last(arr, t, col=1, max_age=None):
    """Value of the latest row of arr (sorted by col 0) at or before t, or None."""
    if len(arr) == 0: return None
    i = np.searchsorted(arr[:, 0], t, side='right') - 1
    if i < 0 or (max_age is not None and t - arr[i, 0] > max_age): return None
    return arr[i, col] if col is not None else arr[i]


def main():
    out = sys.argv[1]; kv = dict(a.split('=') for a in sys.argv[2:])
    standoff, look = float(kv.get('standoff', 1.5)), float(kv.get('lookahead', 1.0))
    D = np.load(os.path.join(out, 'nav2.npz'), allow_pickle=True)
    A = {k: np.asarray(D[k], dtype=float) if k != 'status' else D[k] for k in D.files if k != 't0' and not k.startswith('v_')}
    st, op, lim, gin, gout, goal, rob = A['state'], A['op'], A['limit'], A['cmd_in'], A['cmd_gated'], A['goal'], A['robot']
    for k in ('state', 'op', 'limit', 'robot', 'goal'):
        if len(A[k]): A[k] = A[k][np.argsort(A[k][:, 0], kind='stable')]
    st, op, lim, rob, goal = A['state'], A['op'], A['limit'], A['robot'], A['goal']
    t0 = float(D['t0']) if 't0' in D.files else st[0, 0]   # times below: seconds from the bag start
    rep = []; bad = []
    fol_t = np.sum(np.diff(st[:, 0])[st[:-1, 1] == FOLLOWING]) if len(st) > 1 else 0
    rep.append(f'replay {st[0, 0] - t0:.1f}-{st[-1, 0] - t0:.1f} s (bag time); FOLLOWING {fol_t:.1f} s; operator poses {len(op)}; goals {len(goal)}')
    # --- the gate
    n_move = n_fol = 0; worst_lim = 0.0; min_d_moving = 1e9
    for t, vx, wz in gout:
        s = last(st, t)
        moving = abs(vx) > 1e-6 or abs(wz) > 1e-6
        if s != FOLLOWING:
            if moving: bad.append((t, f'gated command ({vx:.2f}, {wz:.2f}) while state {s}'))
            continue
        n_fol += 1; n_move += moving
        L = last(lim, t)
        if L is not None and abs(vx) > L + 1e-6: bad.append((t, f'gated speed {vx:.2f} > limit {L:.2f}'))
        if L is not None: worst_lim = max(worst_lim, abs(vx) - L)
        o = last(op, t, col=None, max_age=0.5)
        if o is not None:
            d = np.hypot(o[1], o[2]); toward = vx * o[1] / max(d, 1e-6)
            if toward > max(0.0, (d - standoff) / look) + 1e-3: bad.append((t, f'approach {toward:.2f} m/s at {d:.2f} m (standoff rule)'))
            if vx > 1e-6: min_d_moving = min(min_d_moving, d)
    rep.append(f'gate: {len(gout)} commands, {n_fol} while FOLLOWING ({n_move} moving); speed - limit max {worst_lim:+.3f} m/s; '
               f'closest operator while moving forward {min_d_moving:.2f} m (standoff {standoff})')
    # --- the controller: does Nav2 steer toward the goals it gets?
    agree = tot = 0; act = 0; nf = 0
    for t, vx, wz in gin:
        if last(st, t) != FOLLOWING: continue
        nf += 1; act += abs(vx) > 0.05 or abs(wz) > 0.05
        g = last(goal, t, col=None, max_age=1.0); r = last(rob, t, col=None, max_age=0.2)
        if g is None or r is None: continue
        dx, dy = g[1] - r[1], g[2] - r[2]; b = np.arctan2(dy, dx) - r[3]; b = (b + np.pi) % (2 * np.pi) - np.pi
        if abs(b) > 0.3 and abs(wz) > 0.05: tot += 1; agree += np.sign(wz) == np.sign(b)
    rep.append(f'controller: {nf} commands while FOLLOWING, {act} not ~zero; turns toward the goal bearing (|bearing| > 0.3 rad): '
               f'{agree}/{tot}')
    # --- plans against the global costmap
    pl = A['plan']
    if len(pl):
        nb = int(np.sum(pl[:, 3] > 0))
        rep.append(f'plans: {len(pl)}, length median {np.median(pl[:, 1]):.1f} m; with inscribed/lethal cells: {nb}')
        for r in pl[pl[:, 3] > 0][:10]:
            more = f'; first at {r[6]:.1f} m along, {r[7]:.1f} m from the operator, costmap {r[8]:.1f} s old' if len(r) > 8 else ''
            bad.append((r[0], f'plan crosses {int(r[3])} inscribed/lethal cells (max cost {int(r[2])}){more}'))
    else:
        rep.append('plans: none recorded')
    lh = A['local_here']
    if len(lh): rep.append(f'local costmap near the robot centre: lethal in {int(np.sum(lh[:, 1] >= 99))}/{len(lh)} updates')
    for k in ('front_obst', 'back_obst'):
        a = A[k]
        rep.append(f'{k}: {len(a)} clouds, median {np.median(a[:, 1]) if len(a) else 0:.0f} points')
    nav = A['nav']
    rep.append('NavigateToPose: ' + ', '.join(f'{"start" if s else "end"} {t - t0:.1f} s' for t, s in nav))
    lg = os.path.join(out, 'launch.log')
    if os.path.exists(lg):
        txt = open(lg).read()
        rep.append(f'launch.log: {len(re.findall("Ignoring the received goal", txt))} goals ignored as not newer; '
                   f'{len(re.findall("Aborting handle|Failed to make progress|failed to", txt))} aborts/failures')
    print('\n'.join(rep))
    print(f'violations: {len(bad)}')
    for t, w in bad[:30]: print(f'  {t - t0:8.2f} s  {w}')
    with open(os.path.join(out, 'report.txt'), 'w') as f:
        f.write('\n'.join(rep) + f'\nviolations: {len(bad)}\n' + ''.join(f'  {t - t0:8.2f} s  {w}\n' for t, w in bad))


if __name__ == '__main__':
    main()
