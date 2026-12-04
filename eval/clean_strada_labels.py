#!/usr/bin/env python3
"""Build labels/prato-strada.clean.csv from the hand labels, which are never modified.
Piece numbers come from label_review.py on that exact CSV; the choices were made by looking at the crops."""
import hashlib
import numpy as np
from labels import Labels
from label_review import pieces
from label_assist import has_object
SRC = 'labels/prato-strada.csv'
KEEP = {0: [0, 4, 6, 7], 1: [5, 10, 12, 13, 15, 16], 2: [26, 28, 30, 31, 32, 33, 34, 35, 60, 84],
        3: [70, 72], 4: [85, 86]}   # new id -> pieces
CLASS = {0: 'orange', 1: 'yellow', 2: 'orange', 3: 'orange', 4: 'orange'}
DROP_T = {16: 43.0, 85: 161.0}      # photographer instead of the vest; car in front
SHA = 'c7275ab161df7ec4a9391eead573d3db9b6e42cc2c0f348574414002dab5b4ef'
assert hashlib.sha256(open(SRC, 'rb').read()).hexdigest() == SHA, 'labels changed: piece numbers no longer valid'
d = np.load('out/labels/prato-strada_cache.npz', allow_pickle=True)
fs = {round(float(s), 4): i for i, s in enumerate(d['stamp'])}
L = Labels.load(SRC); P = pieces(L); C = Labels(); empty = wrong = dup = 0
for new, ns in KEEP.items():
    for n in ns:
        for s in P[n][1]:
            k = round(float(s), 4); r = dict(L.rows[(k, P[n][0])]); i = fs[k]
            if n in DROP_T and abs(d['t'][i] - DROP_T[n]) < .1: wrong += 1; continue
            if not has_object(d['pts'][i], (r['x_base'], r['y_base'])): empty += 1; continue
            if (k, new) in C.rows: dup += 1; continue
            r['id'] = new; C.rows[(k, new)] = r
C.meta = {'pose_source': 'glim', 'ids': {str(k): {'class': v} for k, v in CLASS.items()},
          'source_sha256': SHA, 'complete': False}
C.save('labels/prato-strada.clean.csv')
print('source', len(L.rows), 'kept', len(C.rows), '| inside kept pieces: no object', empty, 'wrong', wrong, 'duplicate', dup)
for i in C.ids():
    S, V, X, Y = C.track(i); v = np.hypot(np.diff(X), np.diff(Y)) / np.diff(S)
    rng = [np.hypot(r['x_base'], r['y_base']) for r in C.rows.values() if r['id'] == i]
    print('id', i, CLASS[i], len(S), 'range %.0f-%.0f' % (min(rng), max(rng)), 'within 10 m', sum(x <= 10 for x in rng),
          'max speed (gaps<2s) %.1f' % v[np.diff(S) < 2].max())
