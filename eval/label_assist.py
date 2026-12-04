"""Helpers for label_tool.py that do not need a GUI (unit-tested in test/test_label_assist.py).

- frame_clusters: person-sized object centroids in one cached frame;
- predict: where a labelled person should be in a frame (constant velocity in odom);
- suggest: snap a predicted/clicked position to an object, and say whether it is unambiguous;
- pick_from_image: the object a click in a camera image points at.
"""
import numpy as np
from scipy import ndimage
from labels import odom_to_base

GROUND_Z = -0.40  # ground under the robot in base_link [m]; only used to place points in images


def _modes(q, radius=0.35, min_pts=5, merge=0.3):
    """Mean-shift modes (flat kernel) of 2D points q[:, :2], seeded on a coarse grid."""
    seeds = np.unique(np.round(q[:, :2] / 0.3) * 0.3, axis=0)
    modes = []
    for s in seeds:
        m = s.copy()
        for _ in range(10):
            w = np.hypot(q[:, 0] - m[0], q[:, 1] - m[1]) < radius
            if w.sum() < min_pts: break
            new = q[w, :2].mean(0)
            if np.hypot(*(new - m)) < 0.01: m = new; break
            m = new
        else:
            pass
        w = np.hypot(q[:, 0] - m[0], q[:, 1] - m[1]) < radius
        if w.sum() >= min_pts and all(np.hypot(*(m - o)) > merge for o in modes):
            modes.append(m)
    return modes


def frame_clusters(pts, cell=0.15, min_pts=5, min_top=0.5, max_single=1.0, max_len=4.0):
    """Person-sized object positions in one cached frame (snap targets).
    pts: (N, 4) x, y, height above ground, intensity (base_link). Objects up to max_single wide
    give their centroid; wider ones up to max_len (people standing together, a person next to a
    pole) are split into mean-shift modes; longer ones (hedges, walls) are dropped.
    Returns (M, 5): x, y, top, width, n_reflective."""
    if len(pts) == 0:
        return np.zeros((0, 5))
    p = pts[(pts[:, 2] > 0.2) & (pts[:, 2] < 2.3)]
    if len(p) == 0:
        return np.zeros((0, 5))
    ij = np.floor(p[:, :2] / cell).astype(int)
    ij -= ij.min(0)
    occ = np.zeros(ij.max(0) + 1, bool)
    occ[ij[:, 0], ij[:, 1]] = True
    lab, n = ndimage.label(occ, structure=np.ones((3, 3)))
    pl = lab[ij[:, 0], ij[:, 1]]
    out = []
    for l in range(1, n + 1):
        m = pl == l
        if m.sum() < min_pts:
            continue
        q = p[m]
        ext = (q[:, :2].max(0) - q[:, :2].min(0)).max()
        if ext > max_len:
            continue
        if ext <= max_single:
            if q[:, 2].max() >= min_top:
                out.append([np.median(q[:, 0]), np.median(q[:, 1]), q[:, 2].max(), ext, (q[:, 3] >= 101).sum()])
            continue
        for c in _modes(q, min_pts=min_pts):
            w = np.hypot(q[:, 0] - c[0], q[:, 1] - c[1]) < 0.35
            if q[w, 2].max() >= min_top:
                out.append([c[0], c[1], q[w, 2].max(), 0.7, (q[w, 3] >= 101).sum()])
    return np.array(out).reshape(-1, 5)


def predict(L, pid, stamp, pose, max_age=3.0):
    """Predicted base_link position of `pid` at `stamp` from its last visible labels before it
    (constant velocity in odom from the last two, if they are close in time). None if unknown."""
    S, V, X, Y = L.track(pid)
    before = np.nonzero((S < stamp - 1e-3) & (V > 0))[0]
    if len(before) == 0 or stamp - S[before[-1]] > max_age:
        return None
    k = before[-1]
    xo, yo = X[k], Y[k]
    if len(before) >= 2:
        j = before[-2]
        dt = S[k] - S[j]
        if 0 < dt <= 1.5:
            vx, vy = (X[k] - X[j]) / dt, (Y[k] - Y[j]) / dt
            sp = np.hypot(vx, vy)
            if sp > 3.0:  # no person walks this fast: label noise, do not extrapolate
                vx, vy = vx * 3.0 / sp, vy * 3.0 / sp
            xo, yo = xo + vx * (stamp - S[k]), yo + vy * (stamp - S[k])
    return odom_to_base(pose, xo, yo)


def suggest(clusters, xy, gate=0.8, sep=0.9):
    """Snap xy to the nearest cluster within `gate`.
    Returns (x, y, status): status 'ok', 'none' (nothing within gate, xy returned unchanged) or
    'ambiguous' (another cluster also within the gate and not clearly farther)."""
    if xy is None:
        return None, None, 'none'
    if len(clusters) == 0:
        return xy[0], xy[1], 'none'
    d = np.hypot(clusters[:, 0] - xy[0], clusters[:, 1] - xy[1])
    o = np.argsort(d)
    if d[o[0]] > gate:
        return xy[0], xy[1], 'none'
    if len(o) > 1 and d[o[1]] <= gate and d[o[1]] - d[o[0]] < 0.3 and \
            np.hypot(*(clusters[o[1], :2] - clusters[o[0], :2])) < sep:
        return clusters[o[0], 0], clusters[o[0], 1], 'ambiguous'
    return clusters[o[0], 0], clusters[o[0], 1], 'ok'


def reflective_snap(pts, xy, gate=0.8, max_spread=0.6, min_pts=2):
    """Snap to retroreflective returns (hi-vis tape) near xy, for a person merged with a hedge or
    wall where no separate object exists. Returns (x, y, status) like suggest()."""
    if xy is None or len(pts) == 0:
        return None, None, 'none'
    r = pts[(pts[:, 3] >= 101) & (pts[:, 2] > 0.1) & (pts[:, 2] < 1.8)]
    r = r[np.hypot(r[:, 0] - xy[0], r[:, 1] - xy[1]) < gate]
    if len(r) < min_pts:
        return xy[0], xy[1], 'none'
    c = np.median(r[:, :2], axis=0)
    spread = np.percentile(np.hypot(r[:, 0] - c[0], r[:, 1] - c[1]), 90)
    return float(c[0]), float(c[1]), ('ok' if spread <= max_spread else 'ambiguous')


def pick_from_image(cam, u, v, pts, scale, radius_px=25):
    """Base_link (x, y) of the object at pixel (u, v) of a thumbnail with `scale` = width/1280.
    Uses lidar points projected into the image: the nearest (in depth) points within
    radius_px of the click. Falls back to the ground under the click. None if nothing found."""
    from camgeom import project, CAMS, OPT
    if len(pts):
        p = pts[(pts[:, 2] > 0.2) & (pts[:, 2] < 2.3)]
        xyz = np.c_[p[:, 0], p[:, 1], GROUND_Z + p[:, 2]]
        uv, ok = project(cam, xyz, scale)
        near = ok & (np.hypot(uv[:, 0] - u, uv[:, 1] - v) < radius_px)
        if near.sum() >= 2:
            q = p[near]
            r = np.hypot(q[:, 0], q[:, 1])
            front = q[r < r.min() + 0.5]  # the closest surface under the click
            return float(np.median(front[:, 0])), float(np.median(front[:, 1]))
    # ground intersection of the pixel ray (pinhole, distortion ignored)
    E = CAMS[cam]
    K = E['K']
    ray_opt = np.array([(u / scale - K[0, 2]) / K[0, 0], (v / scale - K[1, 2]) / K[1, 1], 1.0])
    d = E['R'] @ OPT.T @ ray_opt
    if d[2] >= -1e-3:
        return None
    t = (GROUND_Z - E['t'][2]) / d[2]
    x, y = E['t'][0] + t * d[0], E['t'][1] + t * d[1]
    return (float(x), float(y)) if np.hypot(x, y) < 40 else None


def has_object(pts, xy, radius=0.5, min_pts=5, min_top=0.7):
    """True if lidar shows something tall enough to be a person at base_link xy. Used to refuse
    camera clicks whose distance is only a guess (ground fallback, grass in front of a person)."""
    if len(pts) == 0: return False
    q = pts[np.hypot(pts[:, 0] - xy[0], pts[:, 1] - xy[1]) < radius]
    return len(q) >= min_pts and bool(q[:, 2].max() >= min_top)
