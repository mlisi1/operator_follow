#!/usr/bin/env python3
"""Summarise m0_person_reflect output: reflective returns on hi-vis person-sized clusters by range."""
import sys, numpy as np
for f in sys.argv[1:]:
    d = np.load(f, allow_pickle=True); R = d['rows']; c = {k: i for i, k in enumerate(d['cols'])}
    g = lambda k: R[:, c[k]]
    person = (g('height') > 1.2) & (g('height') < 2.3) & (g('width') < 1.2) & (g('hmin') < 0.6)
    hv = person & ((g('f_yellow') > 0.15) | (g('f_orange') > 0.15))
    nonhv = person & (g('f_yellow') < 0.02) & (g('f_orange') < 0.02)
    print(f'\n{f}: person-sized {person.sum()}, hi-vis-coloured {hv.sum()}, plain {nonhv.sum()}')
    print('  range    | hivis N  >=1refl  >=2rings refl_frac(med) refl_h[p10-p90] | plain N  >=1refl')
    for lo, hi in [(0, 3), (3, 6), (6, 10), (10, 15), (15, 20), (20, 30)]:
        rb = (g('range') >= lo) & (g('range') < hi); a = hv & rb; b = nonhv & rb
        rr = a & (g('n_refl') > 0)
        hs = np.percentile(np.r_[g('refl_hmin')[rr], g('refl_hmax')[rr]], [10, 90]) if rr.any() else [np.nan] * 2
        print(f'  {lo:2d}-{hi:2d} m  | {a.sum():6d}  {np.mean(g("n_refl")[a] > 0) if a.any() else np.nan:6.2f}  '
              f'{np.mean(g("n_refl_rings")[a] >= 2) if a.any() else np.nan:6.2f}   {np.median(g("refl_frac")[rr]) if rr.any() else np.nan:6.3f}'
              f'        {hs[0]:4.2f}-{hs[1]:4.2f}        | {b.sum():6d}  {np.mean(g("n_refl")[b] > 0) if b.any() else np.nan:6.2f}')
    # non-person reflective clusters (signs, plates, posts)
    other = ~person & (g('n_refl') >= 2)
    print(f'  non-person clusters with >=2 refl pts: {other.sum()}; refl_frac median {np.median(g("refl_frac")[other]):.2f}, '
          f'height p10/50/90 {np.percentile(g("height")[other], [10, 50, 90]).round(2)}, refl_hmin p10/50/90 {np.percentile(g("refl_hmin")[other], [10, 50, 90]).round(2)}')
    print(f'  hi-vis person refl_frac p90 {np.percentile(g("refl_frac")[hv & (g("n_refl") > 0)], 90):.3f}; '
          f'person height p10/50/90 {np.percentile(g("height")[hv], [10, 50, 90]).round(2)}, width {np.percentile(g("width")[hv], [10, 50, 90]).round(2)}')
