#!/usr/bin/env python3
"""Video of the whole strada bag (manual operator following, 265 s) replayed as a mission with manual lock requests:
two operators, four handshakes, every hi-vis person tracked. Piper narration. Reuses make_video.py helpers.
usage: make_mission_video.py <out.mp4> [speed=2.75]
Needs eval/out/depth/prato-strada/in_front_back.txt (tracker_input.py). Bags only; nothing touches the robot."""
import sys, os, subprocess, wave, numpy as np, cv2
import make_video as mv
from make_video import canvas, text, paste, fit, image, project, people, poses, t0of, bag, cloud_to_struct, reader, stamp
from mission import run

OUT = sys.argv[1]; SPEED = float(sys.argv[2]) if len(sys.argv) > 2 else 2.75
W, H, FPS = mv.W, mv.H, mv.FPS; GREEN, RED, ORANGE, GREY = mv.GREEN, mv.RED, mv.ORANGE, mv.GREY
NAME = 'prato-strada'; INP = f'{mv.HERE}/out/depth/{NAME}/in_front_back.txt'; A, B = 0.0, 264.5
REQ = [(48, (12, 16, -1.9, 1.1), 'orange suit'), (104, (12, 16, -0.7, 2.3), 'orange suit'),
       (184, (5, 8, 2, 5), 'yellow vest'), (245, (-3, -1, 1, 3), 'yellow vest')]
STATE_COL = mv.STATE_COL
TALK = [  # bag time, text
    (1.0, "The robot was driven by remote control. Everyone in hi-vis is tracked, each with their own number."),
    (47.0, "At forty-eight seconds, a manual handshake on the orange-suit worker walking ahead."),
    (58.2, "Two candidates in the gate: the robot stops, then resumes on one clear match with tape."),
    (93.2, "Now the operator is lost. After ten seconds, the lock is dropped."),
    (104.0, "A new handshake, and forty-five more seconds of following."),
    (152.0, "Lost again. The second operator, in a yellow vest, walks close beside the robot."),
    (184.0, "Handshake on the yellow vest, next to a photographer without hi-vis."),
    (245.0, "A last handshake. When someone may be hidden next to the operator, the robot stops. It never guesses."),
]
INTRO = "The full strada mission. Four and a half minutes, two operators, and every lock started by hand."
OUTRO = ("A hundred and nine seconds of following, two operators, four manual handshakes. Against the labels, the "
         "median position error is four centimetres, and on the photos it never follows the wrong person.")


def mission_frames(n, S, E, R, P):
    t0 = t0of(NAME); ST = np.array([s[0] for s in S])
    topics = ['/velodyne_points', '/front_camera/camera/color/image_raw/compressed', '/back_camera/camera/color/image_raw/compressed']
    last = {}; rd = reader(bag(NAME), topics, t0 + A); pend = None; trail = []
    for i in range(n):
        t = A + (B - A) * i / n
        while True:
            if pend is None:
                try: pend = next(rd)
                except StopIteration: break
            tp, m, _ = pend
            if stamp(m) - t0 > t: break
            last[tp] = m; pend = None
        k = int(np.abs(ST - t).argmin()); _, st, lid, ox, oy = S[k]
        req = [r for r in REQ if r[0] <= t]; who = req[-1][2] if req and st != 'IDLE' else None; zone = req[-1][1] if req else REQ[0][1]
        pk = int(np.abs(P[:, 0] - t).argmin()); _, X, Y, Wy = P[pk]; cw, sw = np.cos(Wy), np.sin(Wy)
        def base(x, y): dx, dy = x - X, y - Y; return cw * dx + sw * dy, -sw * dx + cw * dy
        if st.startswith('FOLLOWING') and np.isfinite(ox): trail.append((ox, oy))
        if st in ('IDLE', 'LOCKING'): trail = []
        f = canvas(); size, half = 640, 16.0; td = np.full((size, size, 3), 16, np.uint8); s = size / (2 * half); c = size // 2
        def px(x, y): return int(c - y * s), int(c - x * s)
        for rr in (5, 10, 15): cv2.circle(td, (c, c), int(rr * s), (50, 50, 50), 1)
        for rr in (5, 10): text(td, (px(rr, 0)[0] + 4, px(rr, 0)[1]), f'{rr} m', 18, (90, 90, 90), bold=False)
        m = last.get('/velodyne_points')
        if m is not None:
            q = cloud_to_struct(m); x, y, z, it = q['x'] + .03, q['y'] + .029, q['z'] + .6, q['intensity']
            ok = np.isfinite(x) & (z > -.2) & (z < 2.2) & (np.abs(x) < half) & (np.abs(y) < half)
            u = (c - y[ok] * s).astype(int); v = (c - x[ok] * s).astype(int); hot = it[ok] > 100
            td[np.clip(v, 0, size - 1), np.clip(u, 0, size - 1)] = (170, 170, 170)
            for uu, vv in zip(u[hot], v[hot]): cv2.circle(td, (uu, vv), 2, (60, 60, 255), -1)
        if st == 'LOCKING':
            cv2.rectangle(td, px(zone[1], zone[3]), px(zone[0], zone[2]), (255, 160, 80), 2)
            text(td, (px(zone[0], zone[3])[0], px(zone[0], zone[3])[1] + 6), 'handshake zone', 20, (80, 160, 255))
        cv2.rectangle(td, px(.45, .35), px(-.45, -.35), (255, 200, 80), -1); cv2.arrowedLine(td, (c, c), (c, c - 30), (255, 200, 80), 2)
        Q = R[(np.abs(R[:, 0] - t) < .051) & (R[:, 2] == 2) & (R[:, 8] <= .5)]; tracks = []
        for q in Q:
            bx, by = base(q[4], q[5]); col = {0: (230, 230, 230), 1: (0, 230, 255), 2: (0, 140, 255)}[int(q[3])]
            isop = np.isfinite(ox) and np.hypot(q[4] - ox, q[5] - oy) < .6 and st not in ('IDLE', 'LOCKING')
            tracks.append((bx, by, int(q[1]), col, isop))
            if abs(bx) < half and abs(by) < half:
                cv2.circle(td, px(bx, by), int(.45 * s), col, 2); text(td, (px(bx, by)[0] + 12, px(bx, by)[1] - 14), f'#{int(q[1])}', 18, col[::-1])
        if len(trail) > 1: cv2.polylines(td, [np.array([px(*base(x, y)) for x, y in trail[-300:]])], False, GREEN[::-1], 2)
        if st not in ('IDLE', 'LOCKING') and np.isfinite(ox):
            bx, by = base(ox, oy); cc = STATE_COL.get(st, GREEN)[::-1]
            cv2.circle(td, px(bx, by), int(.75 * s), cc, 4); text(td, (px(bx, by)[0] - 50, px(bx, by)[1] + 22), 'OPERATOR', 20, cc[::-1])
        paste(f, td, 10, 70)
        for j, (cam, topic) in enumerate([('front_camera', topics[1]), ('back_camera', topics[2])]):
            im = last.get(topic)
            if im is None: continue
            ci = image(im)
            for bx, by, tid, col, isop in tracks:
                rr = np.hypot(bx, by); ux, uy = -by / rr, bx / rr
                Pp = np.array([[bx + sg * ux * .35, by + sg * uy * .35, -.43 + zz] for sg in (-1, 1) for zz in (0, 1.85)])
                uv, okk = project(cam, Pp)
                if okk.sum() < 3: continue
                u0, v0 = uv[okk].min(0).astype(int); u1, v1 = uv[okk].max(0).astype(int); cc = GREEN[::-1] if isop else col
                cv2.rectangle(ci, (u0, v0), (u1, v1), cc, 6 if isop else 3); text(ci, (u0, max(0, v0 - 44)), 'OPERATOR' if isop else f'#{tid}', 40, cc[::-1])
            ci = fit(ci, 615, 285); paste(f, ci, 660 + (615 - ci.shape[1]) // 2, 100 + j * 315)
            text(f, (668, 74 + j * 315), ['front camera', 'back camera'][j], 22, GREY, bold=False)
        sc = STATE_COL.get(st, GREY); cv2.rectangle(f, (0, 0), (W, 64), (30, 32, 38), -1); cv2.rectangle(f, (0, 0), (8, 64), sc[::-1], -1)
        ev = [e for e in E if e[0] <= t + .05]; why = ev[-1][1].split(': ', 1)[-1] if ev else 'manual driving; no lock requested yet'
        text(f, (24, 6), st.replace('_UNSEEN', ' (unseen: no goal)'), 30, sc)
        text(f, (24, 40), (f'operator: {who}  ·  ' if who else '') + why, 18, (220, 220, 220), bold=False)
        text(f, (W - 20, 8), f'strada  t = {t:5.1f} s', 22, (220, 220, 220), anchor='ra')
        text(f, (W - 20, 38), f'{SPEED:g}x  ·  manual handshakes: {len(req)}/4', 18, GREY, bold=False, anchor='ra')
        yield f


def card(n, title, rows):
    for i in range(n):
        f = canvas(); mv.caption(f, title)
        for j, (a, b) in enumerate(rows):
            text(f, (80, 130 + j * 76), a, 30, ORANGE); text(f, (360, 134 + j * 76), b, 26, bold=False)
        yield f


if __name__ == '__main__':
    S, E = run(NAME, INP, [(t, z) for t, z, _ in REQ]); R = people(NAME, 'in_front_back'); P = poses(NAME, 'in_front_back')
    sr = 22050; vw = cv2.VideoWriter(f'{mv.TMP}/mission.mp4', cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H)); track = []; total = 0
    segs = [('intro', [(0, INTRO)], 0, lambda n: card(n, 'The strada mission: two operators, manual handshakes',
                                                     [('Recorded', 'robot driven by remote control, 265 s'), ('Handshakes', 'requested by hand at 48, 104, 184, 245 s'),
                                                      ('Operators', 'orange full suit ahead; yellow vest beside the robot'), ('Tracked', 'every hi-vis worker, own #id'),
                                                      ('Shown at', f'{SPEED:g}x speed')])),
            ('mission', [((bt - A) / SPEED, s_) for bt, s_ in TALK], (B - A) / SPEED, lambda n: mission_frames(n, S, E, R, P)),
            ('outro', [(0, OUTRO)], 0, lambda n: card(n, 'Result', [('Following', '109 s in total, 2 operators, 4 manual handshakes'),
                                                                   ('Stops', 'two people in the gate; operator lost; someone hidden beside'),
                                                                   ('Error', 'median 0.04 m against the labels'),
                                                                   ('Wrong person', 'never, on the photos'),
                                                                   ('Tested', 'bag replay only; never commanded the robot')]))]
    for key, talk, mind, gen in segs:
        clips = []; end = 0.0
        for j, (off, s_) in enumerate(talk):
            a_, sr = mv.tts(f'm_{key}{j}', s_); st_ = max(off, end + 0.3) + (0.3 if j == 0 and off == 0 else 0); clips.append((st_, a_)); end = st_ + len(a_) / sr
            if st_ > off + 1: print(f'  warning: {key} line {j} starts {st_ - off:.1f} s late')
        dur = max(mind, end + 0.8); n = int(dur * FPS); buf = np.zeros(n * sr // FPS + sr * 10, np.int16)
        for st_, a_ in clips: i0 = int(st_ * sr); buf[i0:i0 + len(a_)] = a_[:len(buf) - i0]
        track.append(buf[:n * sr // FPS]); total += n / FPS
        for fr in gen(n): vw.write(fr)
        print(f'{key}: {n / FPS:.1f} s', flush=True)
    vw.release()
    w = wave.open(f'{mv.TMP}/mission.wav', 'wb'); w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr); w.writeframes(np.concatenate(track).tobytes()); w.close()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{mv.TMP}/mission.mp4', '-i', f'{mv.TMP}/mission.wav', '-c:v', 'libx264',
                    '-pix_fmt', 'yuv420p', '-crf', '23', '-c:a', 'aac', '-b:a', '128k', '-shortest', OUT], check=True)
    print(f'wrote {OUT}: {total:.1f} s')
