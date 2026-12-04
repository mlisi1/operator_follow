#!/usr/bin/env python3
"""M1 evaluation of reflective_cluster_detector on a replayed bag.

usage:
  m1_eval.py summary  <candidates_bag>
  m1_eval.py score    <candidates_bag> <labels.csv> <label_cache.npz> [--gate 0.6] [--window 0]
  m1_eval.py render   <candidates_bag> <label_cache.npz> <out_dir> t1 [t2 ...] [--labels labels.csv]

A candidate is an *operator candidate* when its flags have GEOMETRY_OK and HAS_REFLECTOR, and
static_seconds is below --static (default 10 s).

score:
- recall per range bin: labelled hi-vis people (class yellow/orange) matched within --gate by an
  operator candidate in the scan nearest to each label frame. With --window W > 0 a person
  also counts if matched in any scan within +-W s (temporal accumulation, as in the tracker).
- precision: operator candidates matched to a labelled hi-vis person / all operator candidates
  within the labelled range. It is only meaningful if every hi-vis person in range was
  labelled in those frames.
"""
import argparse, os, sys
import numpy as np
from bagio import reader, stamp
from labels import Labels, odom_to_base

GEOM, REFL, SIGN, CAR = 1, 2, 4, 8
RBINS = [0, 3, 6, 10, 15, 20, 25]


def load_candidates(bag):
    out = []  # (stamp, array[n, k]) columns: x y range height width flags refl_score static n_refl
    ms = []
    for _, m, _ in reader(bag, ['/reflective_cluster_detector/candidates']):
        a = np.array([[c.position.x, c.position.y, c.range, c.height, c.width, c.flags, c.reflective_score,
                       c.static_seconds, c.n_reflective] for c in m.candidates]).reshape(-1, 9)
        out.append((stamp(m), a)); ms.append(m.processing_ms)
    out.sort(key=lambda e: e[0])
    return out, np.array(ms)


def is_op(a, static_max):
    f = a[:, 5].astype(int)
    return ((f & GEOM) > 0) & ((f & REFL) > 0) & (a[:, 7] < static_max)


def summary(a):
    C, ms = load_candidates(a.bag)
    n = np.array([len(c) for _, c in C]); nop = np.array([is_op(c, a.static).sum() for _, c in C])
    print(f'scans {len(C)}  candidates/scan mean {n.mean():.1f}  operator candidates/scan mean {nop.mean():.2f} '
          f'(scans with >=1: {np.mean(nop > 0):.2f})')
    print(f'processing ms: median {np.median(ms):.1f}  p95 {np.percentile(ms, 95):.1f}  max {ms.max():.1f}')


def score(a):
    C, _ = load_candidates(a.bag)
    S = np.array([s for s, _ in C])
    L = Labels.load(a.labels)
    cache = np.load(a.cache, allow_pickle=True)
    fstamp, fpose = cache['stamp'], cache['pose']
    hivis_ids = [int(k) for k, v in L.meta.get('ids', {}).items() if v.get('class') in ('yellow', 'orange')]
    plain_ids = [int(k) for k, v in L.meta.get('ids', {}).items() if v.get('class') == 'plain']
    if not hivis_ids:
        sys.exit('no ids with class yellow/orange in the label meta file')
    yaw = np.unwrap(fpose[:, 2])
    def pose_at(t):
        return (np.interp(t, fstamp, fpose[:, 0]), np.interp(t, fstamp, fpose[:, 1]), np.interp(t, fstamp, yaw))
    hit = {b: [0, 0] for b in range(len(RBINS) - 1)}
    tp = fp = 0; fp_plain = 0; worst = []
    for fs, pose in zip(fstamp, fpose):
        lab = {r['id']: r for r in L.at(fs)}
        if not lab: continue
        # scans to consider for this frame
        if a.window > 0: idx = np.nonzero(np.abs(S - fs) <= a.window)[0]
        else: idx = [int(np.argmin(np.abs(S - fs)))]
        k0 = int(np.argmin(np.abs(S - fs)))
        for pid in hivis_ids:
            r = lab.get(pid)
            if r is None or not r['visible']: continue
            rng = np.hypot(r['x_base'], r['y_base'])
            b = np.searchsorted(RBINS, rng) - 1
            if b < 0 or b >= len(RBINS) - 1: continue
            ok = False
            for k in idx:
                c = C[k][1]
                if len(c) == 0: continue
                # labels are in the frame robot pose; scans at other times: go through odom
                # with the robot pose at that scan (interpolated between label frames)
                xb, yb = (r['x_base'], r['y_base']) if k == k0 else odom_to_base(pose_at(S[k]), r['x_odom'], r['y_odom'])
                m = is_op(c, a.static) & (np.hypot(c[:, 0] - xb, c[:, 1] - yb) < a.gate)
                if m.any(): ok = True; break
            hit[b][0] += ok; hit[b][1] += 1
            if not ok: worst.append((fs - cache['t0'], pid, rng))
        # precision on the nearest scan
        c = C[k0][1]
        if len(c):
            op = c[is_op(c, a.static) & (c[:, 2] < a.max_range)]
            for x, y in op[:, :2]:
                d_h = [np.hypot(lab[p]['x_base'] - x, lab[p]['y_base'] - y) for p in hivis_ids if p in lab and lab[p]['visible']]
                d_p = [np.hypot(lab[p]['x_base'] - x, lab[p]['y_base'] - y) for p in plain_ids if p in lab and lab[p]['visible']]
                if d_h and min(d_h) < a.gate: tp += 1
                else:
                    fp += 1
                    if d_p and min(d_p) < a.gate: fp_plain += 1
    print(f'recall (window {a.window:.1f} s, gate {a.gate} m):')
    for b in hit:
        if hit[b][1]:
            print(f'  {RBINS[b]:2d}-{RBINS[b + 1]:2d} m: {hit[b][0] / hit[b][1]:.2f}  ({hit[b][0]}/{hit[b][1]})')
    within10 = [sum(hit[b][i] for b in hit if RBINS[b + 1] <= 10) for i in (0, 1)]
    if within10[1]: print(f'  within 10 m: {within10[0] / within10[1]:.3f}  ({within10[0]}/{within10[1]})')
    if tp + fp: print(f'precision (<{a.max_range} m): {tp / (tp + fp):.3f}  tp {tp} fp {fp} (of which on plain-clothed people: {fp_plain})')
    print('first misses (t, id, range):', [(round(t, 1), p, round(r, 1)) for t, p, r in worst[:15]])


def render(a):
    import cv2
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from camgeom import project
    C, _ = load_candidates(a.bag)
    S = np.array([s for s, _ in C])
    cache = np.load(a.cache, allow_pickle=True)
    L = Labels.load(a.labels) if a.labels else None
    os.makedirs(a.out, exist_ok=True)
    for tq in a.times:
        i = int(np.argmin(np.abs(cache['t'] - tq))); fs = cache['stamp'][i]
        c = C[int(np.argmin(np.abs(S - fs)))][1]
        p = cache['pts'][i]
        fig = plt.figure(figsize=(18, 6.5))
        ax = fig.add_axes([0.02, 0.05, 0.32, 0.88])
        ax.scatter(p[:, 1], p[:, 0], s=0.6, c=p[:, 2], cmap='viridis', vmin=0, vmax=2.2)
        rr = p[:, 3] >= 101; ax.scatter(p[rr, 1], p[rr, 0], s=8, c='r')
        op = is_op(c, a.static) if len(c) else np.zeros(0, bool)
        for k in range(len(c)):
            f = int(c[k, 5])
            col = 'lime' if op[k] else ('orange' if f & GEOM else 'red')
            ax.add_patch(plt.Circle((c[k, 1], c[k, 0]), max(0.3, c[k, 4] / 2), fill=False, ec=col, lw=2 if op[k] else 1))
            if op[k] or c[k, 8] > 0:
                ax.text(c[k, 1] - 0.5, c[k, 0] + 0.5, f'{c[k, 6]:.1f}' + (f' s{c[k, 7]:.0f}' if c[k, 7] > 1 else ''),
                        color=col, fontsize=7)
        if L:
            for r in L.at(fs):
                if r['visible']: ax.plot(r['y_base'], r['x_base'], 'x', c='k', ms=10, mew=2)
        ax.set_xlim(15, -15); ax.set_ylim(-15, 15); ax.set_aspect('equal'); ax.grid(alpha=.3)
        ax.set_title(f't={cache["t"][i]:.1f}s  lime=operator candidate, orange=person-shaped, red=reflector only', fontsize=8)
        for j, (jpg, cam) in enumerate([(cache['front'][i], 'front_camera'), (cache['back'][i], 'back_camera')]):
            axi = fig.add_axes([0.36 + j * 0.32, 0.05, 0.31, 0.88]); axi.axis('off')
            if not len(jpg): continue
            im = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)[:, :, ::-1]; axi.imshow(im)
            sc = im.shape[1] / 1280.0
            for k in range(len(c)):
                if not (op[k] or int(c[k, 5]) & GEOM): continue
                seg = np.array([[c[k, 0], c[k, 1], -0.40], [c[k, 0], c[k, 1], -0.40 + max(c[k, 3], 0.5)]])
                uv, ok = project(cam, seg, sc)
                if ok.any(): axi.plot(uv[:, 0], uv[:, 1], '-', c='lime' if op[k] else 'orange', lw=3 if op[k] else 1.5)
            axi.set_xlim(0, im.shape[1]); axi.set_ylim(im.shape[0], 0); axi.set_title(cam, fontsize=8)
        fn = os.path.join(a.out, f'm1_{cache["t"][i]:06.1f}.png'); fig.savefig(fn, dpi=65); plt.close(fig); print(fn)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest='cmd', required=True)
    p = sp.add_parser('summary'); p.add_argument('bag')
    p = sp.add_parser('score'); p.add_argument('bag'); p.add_argument('labels'); p.add_argument('cache')
    p.add_argument('--gate', type=float, default=0.6); p.add_argument('--window', type=float, default=0.0)
    p.add_argument('--max_range', type=float, default=10.0)
    p = sp.add_parser('render'); p.add_argument('bag'); p.add_argument('cache'); p.add_argument('out')
    p.add_argument('times', type=float, nargs='+'); p.add_argument('--labels')
    for q in sp.choices.values(): q.add_argument('--static', type=float, default=10.0)
    a = ap.parse_args()
    {'summary': summary, 'score': score, 'render': render}[a.cmd](a)
