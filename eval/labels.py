"""Ground-truth labels: storage and interpolation.

A label file is a CSV with one row per click:
    t_rel, stamp, id, visible, x_odom, y_odom, x_base, y_base
- id 0 is the followed operator; ids 1..9 are other people the labeller chose to track.
- visible = 0 marks an explicit "this person is not visible / not labelable here" frame.
  Interpolation never bridges across it.
A sidecar JSON (<labels>.meta.json) holds per-id info, e.g.
    {"ids": {"0": {"class": "orange", "note": "full suit"}, "1": {"class": "plain"}}}
Classes: yellow, orange, plain (no hi-vis), unknown.

Interpolation is done in odom between consecutive visible clicks of the same id that are at
most max_gap seconds apart, then mapped to base_link with the robot pose at the query time.
"""
import csv, json, os
import numpy as np

FIELDS = ['t_rel', 'stamp', 'id', 'visible', 'x_odom', 'y_odom', 'x_base', 'y_base']
CLASSES = ['yellow', 'orange', 'plain', 'unknown']


def base_to_odom(pose, xb, yb):
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    return x + c * xb - s * yb, y + s * xb + c * yb


def odom_to_base(pose, xo, yo):
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = xo - x, yo - y
    return c * dx + s * dy, -s * dx + c * dy


class Labels:
    def __init__(self):
        self.rows = {}  # (round(stamp, 4), id) -> dict
        self.meta = {'ids': {}}

    # -- editing ---------------------------------------------------------------------------
    def set(self, t_rel, stamp, pid, pose, xb, yb, visible=True):
        xo, yo = base_to_odom(pose, xb, yb) if visible else (np.nan, np.nan)
        self.rows[(round(stamp, 4), pid)] = dict(t_rel=t_rel, stamp=stamp, id=pid, visible=int(visible),
                                                  x_odom=xo, y_odom=yo,
                                                  x_base=xb if visible else np.nan, y_base=yb if visible else np.nan)

    def remove(self, stamp, pid):
        self.rows.pop((round(stamp, 4), pid), None)

    def at(self, stamp):
        return [r for (s, _), r in self.rows.items() if s == round(stamp, 4)]

    def ids(self):
        return sorted({r['id'] for r in self.rows.values()})

    # -- io --------------------------------------------------------------------------------
    def save(self, path):
        rows = sorted(self.rows.values(), key=lambda r: (r['stamp'], r['id']))
        tmp = path + '.tmp'
        with open(tmp, 'w', newline='') as f:
            w = csv.DictWriter(f, FIELDS); w.writeheader()
            for r in rows:
                w.writerow({k: (f'{r[k]:.4f}' if isinstance(r[k], float) else r[k]) for k in FIELDS})
        os.replace(tmp, path)
        with open(path + '.meta.json', 'w') as f:
            json.dump(self.meta, f, indent=1)

    @classmethod
    def load(cls, path):
        L = cls()
        if os.path.exists(path):
            with open(path) as f:
                for r in csv.DictReader(f):
                    d = {k: float(r[k]) for k in FIELDS}
                    d['id'] = int(d['id']); d['visible'] = int(d['visible'])
                    L.rows[(round(d['stamp'], 4), d['id'])] = d
        if os.path.exists(path + '.meta.json'):
            with open(path + '.meta.json') as f:
                L.meta = json.load(f)
        return L

    # -- interpolation ---------------------------------------------------------------------
    def track(self, pid):
        """Sorted clicks of one id: arrays stamp, visible, x_odom, y_odom."""
        r = sorted((v for v in self.rows.values() if v['id'] == pid), key=lambda v: v['stamp'])
        return (np.array([v['stamp'] for v in r]), np.array([v['visible'] for v in r]),
                np.array([v['x_odom'] for v in r]), np.array([v['y_odom'] for v in r]))

    def interpolate(self, pid, stamps, max_gap=1.5):
        """Odom position of `pid` at each stamp; NaN where unlabelled, invisible or gap > max_gap."""
        S, V, X, Y = self.track(pid)
        stamps = np.atleast_1d(np.asarray(stamps, float))
        out = np.full((len(stamps), 2), np.nan)
        if len(S) == 0: return out
        for k, t in enumerate(stamps):
            i = np.searchsorted(S, t)
            if i < len(S) and abs(S[i] - t) < 1e-3:
                if V[i]: out[k] = X[i], Y[i]
                continue
            if 0 < i < len(S) and V[i - 1] and V[i] and S[i] - S[i - 1] <= max_gap:
                w = (t - S[i - 1]) / (S[i] - S[i - 1])
                out[k] = X[i - 1] + w * (X[i] - X[i - 1]), Y[i - 1] + w * (Y[i] - Y[i - 1])
        return out


def lidar_support(cache, stamp, xo, yo, radius=0.4):
    """Lidar points (cache frame at this stamp) within radius of an odom position, or None without a frame.
    Labels are clicked on photos and lidar; where they disagree a label can sit on empty ground. Such labels say
    nothing about the tracker and are reported apart (Michele, 2026-12-07: labels are approximate)."""
    i = int(np.abs(cache['stamp'] - stamp).argmin())
    if abs(cache['stamp'][i] - stamp) > 0.06: return None
    x, y, yaw = cache['pose'][i][:3]; p = cache['pts'][i]
    ox = x + np.cos(yaw) * p[:, 0] - np.sin(yaw) * p[:, 1]; oy = y + np.sin(yaw) * p[:, 0] + np.cos(yaw) * p[:, 1]
    return int((np.hypot(ox - xo, oy - yo) < radius).sum())
