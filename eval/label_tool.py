#!/usr/bin/env python3
"""Label people in a bag for operator ground truth: top-down VLP16 + front/back RGB + timeline.

usage: label_tool.py <cache.npz> <labels.csv> [--candidates <detector candidates bag>]
       (cache from label_cache.py; --candidates needs the workspace sourced)

Quick start: select an id (0 = the followed operator), click the person once, in the top-down
view or in a camera image, then hold 'a' (or press 'A') to follow the person frame by frame.
The tool stops by itself when it is unsure; click to fix, then continue with 'a' / 'A'.

Mouse   top-down   left: place current id (snapped to the nearest object)   right: delete nearest label
        image      left: place current id on the object under the click     right: delete current id here
        timeline   left: jump to that time
Keys    0..9   select id                 c   class of id (yellow / orange / plain / unknown)
        a      accept what is shown for the current id and go to the next frame (the coloured
               suggestion, or the grey prediction when the tool is unsure: check it is on the person)
        A      accept suggestions until unsure; skips up to 2 unsure frames (interpolation fills
               them) but stops at once when two objects are close together
        x      current id not visible here   d   delete current id here     u   undo
        n / space / right   next frame       b / left   previous frame       N / B   +-10 frames
        g      first frame without a label for the current id
        f      follow: centre the view on the current id      v   auto-advance after a click
        s      snapping on/off      + / -  zoom      h   help on/off      w   save      q   save and quit

Below the top-down view: a reference photo per id (its first clear label), so the ids are easy to tell apart.
Drawn: points by height above ground, retroreflective points red, grey + = objects the tool can
snap to, solid circle = label, dashed circle = previous frame's label, small dot = position
interpolated from labels around (counts as labelled when the gap is <= 1.5 s), dotted x =
suggestion for the current id. Labels auto-save every 20 edits.
"""
import argparse, os
import numpy as np, cv2
import matplotlib
import matplotlib.pyplot as plt
from labels import Labels, CLASSES, odom_to_base
from camgeom import project
from label_review import crop
from label_assist import frame_clusters, predict, suggest, reflective_snap, pick_from_image, has_object, GROUND_Z

COL = plt.cm.tab10.colors
CAM = {'front': 'front_camera', 'back': 'back_camera'}
REASON = {'none': 'nothing near the predicted position', 'ambiguous': 'two objects close together',
          'weak': 'only an object without tape near the prediction'}


class Tool:
    def __init__(self, cache, out, candidates=None):
        d = np.load(cache, allow_pickle=True)
        self.T, self.S, self.P = d['t'], d['stamp'], d['pose']
        self.pts, self.img = d['pts'], {'front': d['front'], 'back': d['back']}
        self.name = os.path.basename(cache).replace('_cache.npz', '')
        self.out = out
        self.L = Labels.load(out)
        src = str(d['pose_source']) if 'pose_source' in d else 'ekf'
        if self.L.meta.get('pose_source', src) != src:
            print(f'WARNING: {out} was labelled with {self.L.meta["pose_source"]} poses, this cache uses {src}; '
                  'odom positions and interpolation will not match')
        self.L.meta['pose_source'] = src
        self.i, self.pid, self.span = 0, 0, 12.0
        self.snap, self.follow, self.auto_adv, self.help = True, False, False, False
        self.edits, self.dirty, self.msg = 0, False, 'h: help'
        self.undo_stack = []
        self._clusters = {}
        self.cand = self._load_candidates(candidates) if candidates else None

        self.fig = plt.figure(figsize=(18, 9.5))
        if getattr(self.fig.canvas, 'manager', None) is not None:
            self.fig.canvas.manager.set_window_title(f'label_tool - {self.name}')
        self.ax = self.fig.add_axes([0.03, 0.265, 0.40, 0.675])
        self.axr = self.fig.add_axes([0.01, 0.13, 0.42, 0.09])  # reference photo per id (who is who)
        self._ref = {}
        self.axi = {'front': self.fig.add_axes([0.44, 0.555, 0.555, 0.40]),
                    'back': self.fig.add_axes([0.44, 0.14, 0.555, 0.40])}
        self.axt = self.fig.add_axes([0.04, 0.025, 0.94, 0.085])
        self.status = self.fig.text(0.01, 0.975, '', fontsize=10, va='top', family='monospace')
        self.fig.canvas.mpl_connect('button_press_event', self.on_click)
        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        self.draw()

    # ---------------------------------------------------------------- data helpers
    def _load_candidates(self, bag):
        from m1_eval import load_candidates, is_op
        C, _ = load_candidates(bag)
        S = np.array([s for s, _ in C])
        out = {}
        for k, s in enumerate(self.S):
            j = int(np.argmin(np.abs(S - s)))
            c = C[j][1]
            out[k] = c[is_op(c, 1e9)][:, :2] if len(c) and abs(S[j] - s) < 0.1 else np.zeros((0, 2))
        return out

    def clusters(self, i):
        if i not in self._clusters:
            self._clusters[i] = frame_clusters(self.pts[i])
        return self._clusters[i]

    def cls(self, pid):
        return self.L.meta['ids'].get(str(pid), {}).get('class', 'unknown')

    def label(self, i, pid):
        return self.L.rows.get((round(float(self.S[i]), 4), pid))

    def suggestion(self, i, pid, gate=0.6, weak=0.4):
        """(x, y, status) for pid in frame i: the prediction from earlier labels, snapped.
        status: ok, none (nothing to snap to), ambiguous (two objects close together) or weak
        (only an object without tape, not close enough to trust for a hi-vis id)."""
        pr = predict(self.L, pid, float(self.S[i]), self.P[i])
        if pr is None:
            return None, None, 'none'
        cl = self.clusters(i)
        x, y, st = suggest(cl, pr, gate=gate)
        if self.cls(pid) == 'plain':
            return x, y, st
        # hi-vis (or not yet classified): the tape is the most reliable cue
        rx, ry, rst = reflective_snap(self.pts[i], pr, gate=gate)
        if st == 'ok':
            k = int(np.argmin(np.hypot(cl[:, 0] - x, cl[:, 1] - y)))
            if cl[k, 4] > 0:
                return x, y, 'ok'
            if rst == 'ok':
                return rx, ry, 'ok'
            return (x, y, 'ok') if np.hypot(x - pr[0], y - pr[1]) < weak else (x, y, 'weak')
        if st == 'ambiguous':
            return x, y, st
        return rx, ry, rst

    # ---------------------------------------------------------------- editing (with undo)
    def _set(self, i, pid, xb, yb, visible=True, batch=None):
        key = (round(float(self.S[i]), 4), pid)
        old = self.L.rows.get(key)
        if batch is None:
            batch = []
            self.undo_stack.append(batch)
        batch.append((key, dict(old) if old else None))
        self.L.set(float(self.T[i]), float(self.S[i]), pid, self.P[i], xb, yb, visible)
        self._touched()

    def _delete(self, i, pid):
        key = (round(float(self.S[i]), 4), pid)
        if key in self.L.rows:
            self.undo_stack.append([(key, dict(self.L.rows[key]))])
            self.L.remove(float(self.S[i]), pid)
            self._touched()

    def _touched(self):
        self.dirty = True
        self.edits += 1
        if self.edits % 20 == 0:
            self.save()

    def undo(self):
        if not self.undo_stack:
            self.msg = 'nothing to undo'; return
        batch = self.undo_stack.pop()
        for key, old in reversed(batch):
            if old is None: self.L.rows.pop(key, None)
            else: self.L.rows[key] = old
        self.dirty = True
        self.msg = f'undone {len(batch)} edit(s)'

    def save(self):
        self.L.save(self.out)
        self.dirty = False

    def place(self, xb, yb, snap_gate=0.6):
        if self.snap:
            x, y, st = suggest(self.clusters(self.i), (xb, yb), gate=snap_gate)
            if st == 'none' and self.cls(self.pid) != 'plain':
                x, y, st = reflective_snap(self.pts[self.i], (xb, yb), gate=0.5)
            if st != 'none': xb, yb = x, y
        self._set(self.i, self.pid, xb, yb)
        self.msg = f'id {self.pid} placed at ({xb:.1f}, {yb:.1f})'
        if self.auto_adv: self.step(1)

    def step(self, n):
        self.i = int(np.clip(self.i + n, 0, len(self.T) - 1))

    def accept(self):
        """Label the current id here with what is shown: the suggestion, or when the tool is unsure
        the grey prediction (the user confirms it visually). Keeps an existing label."""
        if self.label(self.i, self.pid) is not None:
            return 'kept'
        x, y, st = self.suggestion(self.i, self.pid)
        if x is not None:
            self._set(self.i, self.pid, x, y)
            return 'ok' if st == 'ok' else 'confirmed'
        return st

    def run(self, max_frames=200, max_skip=2):
        """Follow the current id with confident suggestions. Frames without one (nothing to snap
        to, or no tape) are skipped, up to max_skip in a row (2 frames at 2 Hz = 1.5 s, which the
        interpolation bridges), when a confident frame follows. Stops at 'ambiguous' at once:
        that is where identity switches happen."""
        batch, n, skipped = [], 0, 0
        stop = None
        while n < max_frames and self.i < len(self.T) - 1:
            self.step(1)
            if self.label(self.i, self.pid) is not None:
                n += 1; continue
            x, y, st = self.suggestion(self.i, self.pid)
            if st == 'ok':
                self._set(self.i, self.pid, x, y, batch=batch); n += 1; continue
            if st == 'ambiguous':
                stop = st; break
            ahead = None
            for k in range(1, max_skip + 1):
                j = self.i + k
                if j >= len(self.T): break
                if self.label(j, self.pid) is not None: ahead = (j, None); break
                jx, jy, jst = self.suggestion(j, self.pid)
                if jst == 'ok': ahead = (j, (jx, jy)); break
                if jst == 'ambiguous': break
            if ahead is None:
                stop = st; break
            skipped += ahead[0] - self.i
            self.i = ahead[0]
            if ahead[1] is not None: self._set(self.i, self.pid, *ahead[1], batch=batch)
            n += 1
        if batch: self.undo_stack.append(batch)
        extra = f' ({skipped} skipped, covered by interpolation)' if skipped else ''
        self.msg = f'followed {n} frames{extra}' + (f', stopped at t={self.T[self.i]:.1f}s: {REASON[stop]}' if stop else '')

    # ---------------------------------------------------------------- drawing
    def centre(self):
        if self.follow:
            r = self.label(self.i, self.pid)
            if r is not None and r['visible']: return r['x_base'], r['y_base']
            x, y, st = self.suggestion(self.i, self.pid)
            if x is not None: return x, y
        return 0.0, 0.0

    def draw(self):
        i, ax = self.i, self.ax
        ax.clear()
        p = self.pts[i]
        if len(p):
            ax.scatter(p[:, 1], p[:, 0], s=1.0, c=p[:, 2], cmap='viridis', vmin=0, vmax=2.2, rasterized=True)
            r = p[:, 3] >= 101
            ax.scatter(p[r, 1], p[r, 0], s=10, c='r')
        cl = self.clusters(i)
        if len(cl): ax.plot(cl[:, 1], cl[:, 0], '+', c='0.4', ms=7, mew=1)
        if self.cand is not None and len(self.cand[i]):
            ax.plot(self.cand[i][:, 1], self.cand[i][:, 0], 's', mfc='none', mec='lime', ms=12, mew=1.5)
        if i > 0:  # previous frame labels, moved into this robot frame
            for r_ in self.L.at(self.S[i - 1]):
                if r_['visible']:
                    xb, yb = odom_to_base(self.P[i], r_['x_odom'], r_['y_odom'])
                    ax.add_patch(plt.Circle((yb, xb), 0.45, fill=False, ec=COL[r_['id']], ls='--', lw=1.2))
        here = {r_['id']: r_ for r_ in self.L.at(self.S[i])}
        ids = sorted(set(self.L.ids()) | {self.pid})
        for pid in ids:  # interpolated positions where this frame has no label
            if pid in here: continue
            xy = self.L.interpolate(pid, [self.S[i]])[0]
            if np.isfinite(xy).all():
                xb, yb = odom_to_base(self.P[i], *xy)
                ax.plot(yb, xb, 'o', c=COL[pid], ms=5)
        for r_ in here.values():
            if r_['visible']:
                ax.add_patch(plt.Circle((r_['y_base'], r_['x_base']), 0.5, fill=False, ec=COL[r_['id']], lw=2.5))
                ax.text(r_['y_base'] - 0.6, r_['x_base'] + 0.6, str(r_['id']), color=COL[r_['id']], fontsize=13, weight='bold')
        sx, sy, sst = (None, None, 'none') if self.pid in here else self.suggestion(i, self.pid)
        if sx is not None:  # suggestion (colour) or, when unsure, the raw prediction (grey)
            sc_ = COL[self.pid] if sst == 'ok' else '0.45'
            ax.plot(sy, sx, 'x', c=sc_, ms=14, mew=2, ls='none', alpha=0.8)
            ax.add_patch(plt.Circle((sy, sx), 0.5, fill=False, ec=sc_, ls=':', lw=2))
            if sst != 'ok': ax.text(sy - 0.6, sx - 0.8, sst, color='0.35', fontsize=8)
        ax.add_patch(plt.Rectangle((-0.39, -0.58), 0.78, 1.03, fill=False, ec='k'))
        cx, cy = self.centre()
        ax.set_xlim(cy + self.span, cy - self.span); ax.set_ylim(cx - self.span, cx + self.span)
        ax.set_aspect('equal'); ax.grid(alpha=.3)
        ax.set_xlabel('y left [m]'); ax.set_ylabel('x forward [m]')
        hid = [f'id {k}' for k, r_ in here.items() if not r_['visible']]
        if hid: ax.text(0.02, 0.98, 'not visible: ' + ', '.join(hid), transform=ax.transAxes, va='top', color='0.3')
        if self.help:
            ax.text(0.02, 0.02, __doc__.split('Mouse')[1].split('Drawn:')[0], transform=ax.transAxes, fontsize=7.5,
                    family='monospace', va='bottom', bbox=dict(fc='white', alpha=0.9))
        # images
        for name, axi in self.axi.items():
            axi.clear(); axi.axis('off')
            jpg = self.img[name][i]
            if not len(jpg): axi.set_title(f'{name}: no image', fontsize=9); continue
            im = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)[:, :, ::-1]
            axi.imshow(im)
            sc = im.shape[1] / 1280.0
            bars = [(r_['x_base'], r_['y_base'], r_['id'], 3.5, '-') for r_ in here.values() if r_['visible']]
            for pid in ids:
                if pid in here: continue
                xy = self.L.interpolate(pid, [self.S[i]])[0]
                if np.isfinite(xy).all(): bars.append((*odom_to_base(self.P[i], *xy), pid, 1.5, '-'))
            if sx is not None: bars.append((sx, sy, self.pid if sst == 'ok' else None, 2.0, ':'))
            for xb, yb, pid, lw, ls in bars:
                seg = np.array([[xb, yb, GROUND_Z], [xb, yb, GROUND_Z + 1.8]])
                uv, ok = project(CAM[name], seg, sc)
                if ok.all():
                    c_ = COL[pid] if pid is not None else '0.6'
                    axi.plot(uv[:, 0], uv[:, 1], ls, color=c_, lw=lw)
                    if pid is not None:
                        axi.text(uv[1, 0], uv[1, 1] - 6, str(pid), color=c_, fontsize=11, weight='bold')
            axi.set_xlim(0, im.shape[1]); axi.set_ylim(im.shape[0], 0)
            axi.set_title(f'{name} (click on a person to label)', fontsize=9)
        self.draw_timeline(ids)
        self.draw_refs(ids)
        n_lab = sum(1 for k in range(len(self.S)) if self.label(k, self.pid) is not None)
        self.status.set_text(
            f'{self.name}  frame {i + 1}/{len(self.T)}  t={self.T[i]:6.1f}s | id {self.pid} ({self.cls(self.pid)}) '
            f'labelled in {n_lab} frames | snap {"on" if self.snap else "off"}  follow {"on" if self.follow else "off"}  '
            f'auto-advance {"on" if self.auto_adv else "off"} | {"* unsaved" if self.dirty else "saved"}\n{self.msg}')
        self.status.set_color(COL[self.pid])
        self.fig.canvas.draw_idle()

    def ref_photo(self, pid):
        """Camera crop of this id from its first visible label that a camera sees (closest within the first ten),
        kept for the session so the reference does not change while labelling."""
        if self._ref.get(pid) is not None: return self._ref[pid]
        fs = {round(float(st), 4): k for k, st in enumerate(self.S)}
        rows = sorted((st, r) for (st, p), r in self.L.rows.items() if p == pid and r['visible'])
        cands = []
        for st, r in rows:
            k = fs.get(round(float(st), 4))
            if k is None: continue
            c = crop(self.img, k, r['x_base'], r['y_base'], 110)
            if not (c == 60).all(): cands.append((np.hypot(r['x_base'], r['y_base']), self.T[k], c))
            if len(cands) >= 10: break
        if not cands: return None
        rg, t, c = min(cands, key=lambda q: q[0]); c = c.copy()
        cv2.putText(c, f'{t:.0f}s', (2, 106), 0, .4, (255, 255, 255), 1)
        self._ref[pid] = c[:, :, ::-1]; return self._ref[pid]

    def draw_refs(self, ids):
        ax = self.axr; ax.clear(); ax.axis('off')
        tiles = []
        for pid in ids:
            c = self.ref_photo(pid); c = np.full((110, 110, 3), 60, np.uint8) if c is None else c
            c = c.copy(); col = (np.array(matplotlib.colors.to_rgb(COL[pid])) * 255).astype(np.uint8)
            c[:6], c[-3:], c[:, :3], c[:, -3:] = col, col, col, col
            if pid == self.pid: c[:12] = col
            tiles.append(c)
        if tiles:
            ax.imshow(np.hstack(tiles)); ax.set_xlim(0, 110 * max(len(tiles), 8)); ax.set_ylim(110, 0)
            for j, pid in enumerate(ids): ax.text(110 * j + 4, 24, str(pid), color='white', fontsize=10, weight='bold')
        ax.set_title('who is who: reference photo per id (first clear label)', fontsize=7, loc='left')

    def draw_timeline(self, ids):
        ax = self.axt; ax.clear()
        T = self.T
        for row, pid in enumerate(ids):
            S, V, X, Y = self.L.track(pid)
            if len(S):
                tv = S[V > 0] - (self.S[0] - T[0]); ti = S[V == 0] - (self.S[0] - T[0])
                interp = np.isfinite(self.L.interpolate(pid, self.S)).all(1)
                ax.scatter(T[interp], np.full(interp.sum(), row), s=4, color=COL[pid], alpha=0.35, marker='s', lw=0)
                ax.scatter(tv, np.full(len(tv), row), s=14, color=COL[pid], marker='|')
                ax.scatter(ti, np.full(len(ti), row), s=14, color='0.5', marker='x')
        ax.axvline(T[self.i], c='k', lw=1.5)
        ax.set_yticks(range(len(ids)))
        ax.set_yticklabels([f'{p} {self.cls(p)[:3]}' for p in ids], fontsize=7)
        ax.set_ylim(-0.7, len(ids) - 0.3); ax.set_xlim(T[0], T[-1])
        ax.tick_params(axis='x', labelsize=7); ax.grid(axis='x', alpha=0.3)
        ax.set_title('timeline (click to jump): | labelled, x not visible, shaded = covered by interpolation', fontsize=7, loc='left')

    # ---------------------------------------------------------------- events
    def on_click(self, ev):
        if ev.xdata is None: return
        if ev.inaxes is self.axt:
            self.i = int(np.argmin(np.abs(self.T - ev.xdata))); self.msg = ''
        elif ev.inaxes is self.ax:
            yb, xb = ev.xdata, ev.ydata
            if ev.button == 1: self.place(xb, yb)
            elif ev.button == 3:
                cur = [r for r in self.L.at(self.S[self.i]) if r['visible']]
                if cur:
                    r = min(cur, key=lambda r: np.hypot(r['x_base'] - xb, r['y_base'] - yb))
                    self._delete(self.i, r['id']); self.msg = f'deleted id {r["id"]}'
        else:
            for name, axi in self.axi.items():
                if ev.inaxes is not axi: continue
                if ev.button == 3:
                    self._delete(self.i, self.pid); self.msg = f'deleted id {self.pid}'; break
                jpg = self.img[name][self.i]
                if not len(jpg): break
                w = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR).shape[1]
                xy = pick_from_image(CAM[name], ev.xdata, ev.ydata, self.pts[self.i], w / 1280.0)
                if xy is None: self.msg = 'nothing found under the click'
                elif not has_object(self.pts[self.i], xy):
                    self.msg = 'distance unknown: lidar sees no person there - click the top-down view or skip'
                else: self.place(*xy, snap_gate=0.8)
        self.draw()

    def on_key(self, ev):
        k = ev.key
        if k is None: return
        self.msg = ''
        if k.isdigit(): self.pid = int(k)
        elif k in ('n', ' ', 'right'): self.step(1)
        elif k in ('b', 'left'): self.step(-1)
        elif k == 'N': self.step(10)
        elif k == 'B': self.step(-10)
        elif k == 'a':
            st = self.accept()
            if st in ('ok', 'kept', 'confirmed'):
                if st == 'confirmed': self.msg = 'accepted the grey prediction'
                self.step(1)
            else: self.msg = 'no prediction for this id yet - click the person (or x if hidden)'
        elif k == 'A': self.run()
        elif k == 'g':
            for j in range(len(self.T)):
                if self.label(j, self.pid) is None: self.i = j; break
        elif k == 'x':
            self._set(self.i, self.pid, 0, 0, False)
            self.msg = f'id {self.pid} not visible'
            if self.auto_adv: self.step(1)
        elif k == 'd': self._delete(self.i, self.pid)
        elif k == 'u': self.undo()
        elif k == 'c':
            c = CLASSES[(CLASSES.index(self.cls(self.pid)) + 1) % len(CLASSES)]
            self.L.meta['ids'].setdefault(str(self.pid), {})['class'] = c; self.dirty = True
        elif k == 's': self.snap = not self.snap
        elif k == 'f': self.follow = not self.follow
        elif k == 'v': self.auto_adv = not self.auto_adv
        elif k == 'h': self.help = not self.help
        elif k in ('+', '='): self.span = max(3.0, self.span * 0.8)
        elif k == '-': self.span = min(30.0, self.span * 1.25)
        elif k == 'w': self.save(); self.msg = f'saved {self.out}'
        elif k == 'q':
            self.save(); print('saved', self.out); plt.close(self.fig); return
        else: return
        self.draw()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cache'); ap.add_argument('labels'); ap.add_argument('--candidates')
    a = ap.parse_args()
    for k in [k for k in matplotlib.rcParams if k.startswith('keymap.')]:
        matplotlib.rcParams[k] = []
    os.makedirs(os.path.dirname(os.path.abspath(a.labels)), exist_ok=True)
    t = Tool(a.cache, a.labels, a.candidates)
    plt.show()
    if t.dirty: t.save(); print('saved', a.labels)


if __name__ == '__main__':
    main()
