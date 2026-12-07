#!/usr/bin/env python3
"""Replay a whole bag through tracker_offline with a list of manual lock requests (each with its own handshake zone),
as an operator would press the lock service. Writes per-scan states and the transitions.
usage: mission.py <bag_name> <in.txt> <out_prefix> t:x0,x1,y0,y1 [t:...] [R:t]   (t = bag-relative seconds)
out: <out_prefix>.states ("t_rel state id x y"), <out_prefix>.events ("t_rel transition")."""
import sys, subprocess, numpy as np
from rosbag2_py import Info
import os
EXE = os.environ.get('TRACKER_OFFLINE', __file__.rsplit('/', 1)[0] + '/../install/operator_tracker/lib/operator_tracker/tracker_offline')  # env: compare builds


def run(name, inp, reqs):
    """reqs: list of (t_rel, zone or None for a release). Returns states [(t_rel, state, id, x, y)], events [(t_rel, text)]."""
    t0 = Info().read_metadata(f'/home/elechim/curb_test/bags/{name}_2026-09-24_essential', 'mcap').starting_time.nanoseconds / 1e9
    reqs = sorted(reqs); out = []; j = 0
    for ln in open(inp):
        if ln[0] == 'S':
            t = float(ln.split()[1])
            while j < len(reqs) and t - t0 >= reqs[j][0]:
                z = reqs[j][1]; out.append(f'L {t:.4f} ' + ' '.join(map(str, z)) + '\n' if z else f'R {t:.4f}\n'); j += 1
        out.append(ln)
    r = subprocess.run([EXE], input=''.join(out), capture_output=True, text=True, check=True)
    S = [(float(l.split()[0]) - t0, l.split()[1], int(l.split()[2]), float(l.split()[3]), float(l.split()[4])) for l in r.stdout.splitlines()]
    E = []
    for l in r.stderr.splitlines():
        a, b = l.split(' ', 1); E.append((float(a) - (t0 if float(a) > 1e6 else 0), b))
    return S, E


if __name__ == '__main__':
    name, inp, pre = sys.argv[1:4]; reqs = []
    for a in sys.argv[4:]:
        k, v = a.split(':'); reqs.append((float(v), None) if k == 'R' else (float(k), tuple(map(float, v.split(',')))))
    S, E = run(name, inp, reqs)
    with open(pre + '.states', 'w') as f:
        for s in S: f.write('%.3f %s %d %.3f %.3f\n' % s)
    with open(pre + '.events', 'w') as f:
        for e in E: f.write('%.1f %s\n' % e)
    for e in E: print('%7.1f %s' % e)
    from collections import Counter
    print({k: round(v * .1, 1) for k, v in Counter(s[1] for s in S).items()})
