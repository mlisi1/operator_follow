#!/usr/bin/env python3
"""Showcase video of M4 inside Nav2 (standalone mode) on the strada replay. OPEN LOOP: the robot moves as it was
recorded; the video shows what Nav2 and the gate would command at each moment. Piper narration, make_video.py helpers.
usage: make_nav2_video.py <out.mp4> [run_dir=out/m4_nav2/strada_video]
Needs a run of eval/m4_nav2.sh made with the video recording (v_plan / v_cost in nav2.npz). Nothing touches the robot."""
import sys, os, subprocess, wave, numpy as np, cv2
import make_video as mv
from make_video import canvas, text, paste, fit, image, t0of, bag, cloud_to_struct, reader, stamp

OUT = sys.argv[1]; RUN = sys.argv[2] if len(sys.argv) > 2 else f'{mv.HERE}/out/m4_nav2/strada_video'
W, H, FPS = mv.W, mv.H, mv.FPS; GREEN, RED, ORANGE, GREY = mv.GREEN, mv.RED, mv.ORANGE, mv.GREY
NAME = 'prato-strada'; STANDOFF, FOLLOW = 1.5, 2.5
STATES = {0: 'IDLE', 1: 'LOCKING', 2: 'FOLLOWING', 3: 'AMBIGUOUS', 4: 'LOST_HOLD'}
BLUE = (80, 160, 255); CYAN = (80, 220, 255); PURPLE = (200, 120, 255)

D = np.load(f'{RUN}/nav2.npz', allow_pickle=True); T0 = float(D['t0'])
def arr(k):
    a = np.asarray(D[k], dtype=float); return a[np.argsort(a[:, 0], kind='stable')] if len(a) else a
ST, OP, GOAL, ROB, CIN, COUT, LIM = (arr(k) for k in ('state', 'op', 'goal', 'robot', 'cmd_in', 'cmd_gated', 'limit'))
STATUS = sorted(((float(t), s) for t, s in D['status']), key=lambda q: q[0])
PLAN_T, PLAN = D['v_plan_t'], D['v_plan_data']; COST_T, COST = D['v_cost_t'], D['v_cost_data']


def last(a, t, age=None):
    if len(a) == 0: return None
    i = np.searchsorted(a[:, 0], t, side='right') - 1
    return None if i < 0 or (age is not None and t - a[i, 0] > age) else a[i]


def lastobj(ts, data, t, age):
    i = np.searchsorted(ts, t, side='right') - 1
    return None if i < 0 or t - ts[i] > age else data[i]


def status(t):
    s = [q for q in STATUS if q[0] <= t]; return s[-1][1] if s else ''


def arc(v, w, T=4.0, n=30):  # unicycle path of a command held for T seconds, robot frame
    x = y = th = 0.0; pts = [(0.0, 0.0)]
    for _ in range(n): th += w * T / n; x += v * np.cos(th) * T / n; y += v * np.sin(th) * T / n; pts.append((x, y))
    return pts


def frames(n, A, B, label, sh=0.25, cam='front'):
    t0 = t0of(NAME); topics = ['/velodyne_points', f'/{cam}_camera/camera/color/image_raw/compressed']
    last_m = {}; rd = reader(bag(NAME), topics, t0 + A - 0.5); pend = None
    for i in range(n):
        tb = A + (B - A) * i / n; t = T0 + tb
        while True:
            if pend is None:
                try: pend = next(rd)
                except StopIteration: break
            tp, m, _ = pend
            if stamp(m) > t: break
            last_m[tp] = m; pend = None
        r = last(ROB, t); X, Y, Yw = r[1:4]; cw, sw = np.cos(Yw), np.sin(Yw)
        def base(x, y): dx, dy = x - X, y - Y; return cw * dx + sw * dy, -sw * dx + cw * dy
        s_ = last(ST, t); st = STATES[int(s_[1])] if s_ is not None else 'IDLE'
        f = canvas(); size, half = 600, 10.0; td = np.full((size, size, 3), 16, np.uint8); sc = size / (2 * half); c = size // 2
        def px(x, y): return int(c - y * sc), int(c - x * sc + sh * size)  # robot sh below the centre
        oy_ = sh * size
        for rr in (2.5, 5, 7.5, 10): cv2.circle(td, (c, int(c + oy_)), int(rr * sc), (45, 45, 45), 1)
        # Nav2 global costmap: inscribed / lethal cells
        cost = lastobj(COST_T, COST, t, 1.5)
        if cost is not None and len(cost):
            bx, by = base(cost[:, 0], cost[:, 1]); u = (c - by * sc).astype(int); v = (c - bx * sc + sh * size).astype(int)
            ok = (u >= 0) & (u < size) & (v >= 0) & (v < size); td[v[ok], u[ok]] = (40, 40, 110)
        m = last_m.get('/velodyne_points')
        if m is not None:
            q = cloud_to_struct(m); x, y, z = q['x'] + .03, q['y'] + .029, q['z'] + .6
            ok = np.isfinite(x) & (z > -.2) & (z < 2.0)
            u = (c - y[ok] * sc).astype(int); v = (c - x[ok] * sc + sh * size).astype(int); k = (u >= 0) & (u < size) & (v >= 0) & (v < size)
            td[v[k], u[k]] = (150, 150, 150)
        plan = lastobj(PLAN_T, PLAN, t, 1.5)
        if plan is not None and len(plan) > 1 and st == 'FOLLOWING':
            cv2.polylines(td, [np.array([px(*base(a, b)) for a, b in plan])], False, CYAN[::-1], 2)
        o = last(OP, t, 0.5)
        if o is not None and st == 'FOLLOWING':
            cv2.circle(td, px(o[1], o[2]), int(STANDOFF * sc), (60, 60, 200), 1)
            cv2.circle(td, px(o[1], o[2]), int(.4 * sc), GREEN[::-1], 3)
            text(td, (px(o[1], o[2])[0] + 14, px(o[1], o[2])[1] - 10), 'operator', 18, GREEN)
        g = last(GOAL, t, 0.6)
        if g is not None and st == 'FOLLOWING':
            gx, gy = base(g[1], g[2]); cv2.drawMarker(td, px(gx, gy), PURPLE[::-1], cv2.MARKER_CROSS, 18, 3)
            text(td, (px(gx, gy)[0] + 12, px(gx, gy)[1] + 4), 'goal', 18, PURPLE)
        ci, co = last(CIN, t, 0.3), last(COUT, t, 0.3)
        for cm, col, wd in ((ci, (140, 140, 140), 9), (co, ORANGE, 4)):
            if cm is not None and (abs(cm[1]) > 1e-3 or abs(cm[2]) > 1e-3):
                cv2.polylines(td, [np.array([px(a, b) for a, b in arc(cm[1], cm[2])])], False, col[::-1], wd)
                if abs(cm[1]) < 0.05 and abs(cm[2]) > 0.05:  # turning in place: arc around the robot, 4 s of rotation
                    ang = np.linspace(0, cm[2] * 4.0, 30); R_ = 1.0 if wd > 5 else 1.2
                    pts = np.array([px(R_ * np.cos(a), R_ * np.sin(a)) for a in ang])
                    cv2.polylines(td, [pts], False, col[::-1], wd // 2 + 2); cv2.arrowedLine(td, tuple(pts[-2]), tuple(pts[-1]), col[::-1], wd // 2 + 2, tipLength=3)
        # robot footprint (2026-09 base_link) and heading
        fp = np.array([px(.45, .39), px(.45, -.39), px(-.58, -.39), px(-.58, .39)])
        cv2.fillPoly(td, [fp], (90, 160, 230)); cv2.arrowedLine(td, px(0, 0), px(.9, 0), (255, 255, 255), 2, tipLength=.3)
        paste(f, td, 10, 104)
        # legend
        lg = [((150, 150, 150), 'lidar'), ((110, 40, 40), 'obstacle cells'), (CYAN, 'plan'), (PURPLE, 'goal'),
              ((140, 140, 140), 'command, next 4 s'), (ORANGE, 'gated, next 4 s'), ((200, 60, 60), 'standoff 1.5 m')]
        for j, (col, s) in enumerate(lg):
            x0, y0_ = 640 + (j % 4) * 160, 670 + (j // 4) * 24
            if j >= 4: x0 = 640 + (j - 4) * 210
            cv2.rectangle(f, (x0, y0_ + 4), (x0 + 12, y0_ + 16), col[::-1], -1)
            text(f, (x0 + 18, y0_), s, 18, (210, 210, 210), bold=False)
        # camera
        im = last_m.get(topics[1])
        if im is not None:
            cimg = fit(image(im), 640, 300); paste(f, cimg, 630, 104); text(f, (638, 108), f'{cam} camera', 18, GREY, bold=False)
        # numbers
        y0 = 418; lim = last(LIM, t)
        rows = [('tracker', st), ('goal updater', status(t) or '-'),
                ('controller', f'{ci[1]:+.2f} m/s  {ci[2]:+.2f} rad/s' if ci is not None else 'idle'),
                ('gate output', f'{co[1]:+.2f} m/s  {co[2]:+.2f} rad/s' if co is not None else '0'),
                ('speed limit', f'{lim[1]:.2f} m/s' if lim is not None and st == 'FOLLOWING' else '-'),
                ('operator', f'{np.hypot(o[1], o[2]):.1f} m away' if o is not None and st == 'FOLLOWING' else '-')]
        for j, (a, b) in enumerate(rows):
            text(f, (640, y0 + j * 38), a, 22, ORANGE); text(f, (820, y0 + 2 + j * 38), b[:42], 20, (230, 230, 230), bold=False)
        scol = mv.STATE_COL.get(st, GREY); cv2.rectangle(f, (0, 0), (W, 64), (30, 32, 38), -1); cv2.rectangle(f, (0, 0), (8, 64), scol[::-1], -1)
        text(f, (24, 6), f'Nav2 standalone follow  ·  {label}', 28)
        text(f, (24, 40), 'OPEN LOOP: commands shown; the robot moves as recorded (hand-driven)', 18, (255, 200, 120), bold=False)
        text(f, (W - 20, 10), f'strada  t = {tb:5.1f} s', 22, (220, 220, 220), anchor='ra')
        text(f, (24, 74), 'top view, robot frame (heading up)', 18, GREY, bold=False)
        yield f


def card(n, title, rows):
    for _ in range(n):
        f = canvas(); mv.caption(f, title)
        for j, (a, b) in enumerate(rows):
            text(f, (70, 120 + j * 74), a, 28, ORANGE); text(f, (330, 122 + j * 74), b, 26, bold=False)
        yield f


SEG_A = (52.0, 100.0, 1.5); SEG_B = (244.0, 264.0, 1.0)
INTRO = ("Operator following inside Nav2, on a bag replay. Standalone mode: no road edges, only obstacles from the lidar "
         "and both depth cameras. This is open loop: the robot moves as it was driven, so you see what Nav2 and the "
         "safety gate would command at each moment.")
TALK_A = [(54.0, "After the handshake, a goal is placed two and a half metres behind the operator, five times a second. "
                 "Nav2 plans around the obstacles, and the controller commands a speed."),
          (68.0, "The gate passes that command only while following. It caps the speed at the operator's speed plus "
                 "thirty centimetres per second, and never lets the robot close inside one and a half metres."),
          (90.0, "When the tracker is unsure, or loses the operator as here, the gate holds the robot at zero.")]
TALK_B = [(246.0, "Here the locked person is behind the robot. In standalone mode, the robot turns toward them on the "
                  "spot. In corridor mode, it would hold instead. The user chooses."),
          (258.5, "Someone else comes close to them: ambiguous, so the robot stops.")]
OUTRO = ("On the whole strada replay: zero gate violations. Nothing moves outside following, the speed limit is never "
         "exceeded, and the standoff always holds. Next comes the lab test on the robot, with the robot standing still.")

if __name__ == '__main__':
    rep = open(f'{RUN}/report.txt').read().splitlines() if os.path.exists(f'{RUN}/report.txt') else []
    sr = 22050; vw = cv2.VideoWriter(f'{mv.TMP}/nav2.mp4', cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H)); track = []; total = 0
    segs = [('intro', [(0, INTRO)], 0, lambda n: card(n, 'Following an operator with Nav2 (standalone mode)',
                [('Replay', 'strada bag, 4 manual handshakes; robot driven by hand'),
                 ('Nav2', 'own costmaps: VLP-16 + front/back depth; NavFn + MPPI; follow-point tree'),
                 ('Goal', '2.5 m behind the operator, 5 times a second'),
                 ('Gate', 'zero unless FOLLOWING; speed <= operator + 0.3 m/s; standoff 1.5 m'),
                 ('Open loop', 'commands are shown, not executed: nothing drives the robot')])),
            ('a', [((bt - SEG_A[0]) / SEG_A[2], s_) for bt, s_ in TALK_A], (SEG_A[1] - SEG_A[0]) / SEG_A[2],
             lambda n: frames(n, SEG_A[0], SEG_A[1], f'operator ahead  ·  {SEG_A[2]:g}x')),
            ('b', [((bt - SEG_B[0]) / SEG_B[2], s_) for bt, s_ in TALK_B], (SEG_B[1] - SEG_B[0]) / SEG_B[2],
             lambda n: frames(n, SEG_B[0], SEG_B[1], 'operator behind: turn', 0.0, 'back')),
            ('outro', [(0, OUTRO)], 0, lambda n: card(n, 'Result on the whole strada replay',
                [('Gate', '0 violations: never moving outside FOLLOWING'),
                 ('Speed', 'never over the operator + 0.3 m/s limit'),
                 ('Standoff', 'never approaching inside 1.5 m'),
                 ('Open points', 'some plans vs costmap timing; Nav2 task ends during holds'),
                 ('Next', 'lab test on the robot, standing still (dry run)')]))]
    for key, talk, mind, gen in segs:
        clips = []; end = 0.0
        for j, (off, s_) in enumerate(talk):
            a_, sr = mv.tts(f'n_{key}{j}', s_); st_ = max(off, end + 0.3) + (0.3 if j == 0 and off == 0 else 0); clips.append((st_, a_)); end = st_ + len(a_) / sr
            if st_ > off + 1: print(f'  warning: {key} line {j} starts {st_ - off:.1f} s late')
        dur = max(mind, end + 0.8); n = int(dur * FPS); buf = np.zeros(n * sr // FPS + sr * 10, np.int16)
        for st_, a_ in clips: i0 = int(st_ * sr); buf[i0:i0 + len(a_)] = a_[:len(buf) - i0]
        track.append(buf[:n * sr // FPS]); total += n / FPS
        if key in ('a', 'b') and dur > mind:  # narration longer than the segment: stretch the bag time to fit
            A_, B_, sp = SEG_A if key == 'a' else SEG_B
            gen = (lambda A_, B_, lab, sh, cam: (lambda n: frames(n, A_, B_, lab, sh, cam)))(A_, B_, f'{"operator ahead" if key == "a" else "operator behind: turn"}  ·  {(B_ - A_) / dur:.2g}x', 0.25 if key == 'a' else 0.0, 'front' if key == 'a' else 'back')
        for fr in gen(n): vw.write(fr)
        print(f'{key}: {n / FPS:.1f} s', flush=True)
    vw.release()
    w = wave.open(f'{mv.TMP}/nav2.wav', 'wb'); w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr); w.writeframes(np.concatenate(track).tobytes()); w.close()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{mv.TMP}/nav2.mp4', '-i', f'{mv.TMP}/nav2.wav', '-c:v', 'libx264',
                    '-pix_fmt', 'yuv420p', '-crf', '23', '-c:a', 'aac', '-b:a', '128k', '-shortest', OUT], check=True)
    print(f'wrote {OUT}: {total:.1f} s')
