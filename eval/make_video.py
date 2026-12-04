#!/usr/bin/env python3
"""Explainer video (~2 min) with a full tracking mission (curva 11:38, 50-103 s), from bag footage, piper narration.
usage: make_video.py <out.mp4>   (needs eval/out/depth/* from run_detector.sh and tracker_input.py; piper, ffmpeg)
Bags: /home/elechim/curb_test/bags. Nothing here touches the robot."""
import sys, os, gzip, subprocess, wave, numpy as np, cv2
from PIL import Image, ImageDraw, ImageFont
from bagio import reader, stamp, cloud_to_struct
from camgeom import project
from rosbag2_py import Info

OUT = sys.argv[1]; W, H, FPS = 1280, 720, 15
HERE = os.path.dirname(os.path.abspath(__file__)); TMP = os.path.join(os.path.dirname(os.path.abspath(OUT)), 'video_tmp')
os.makedirs(TMP, exist_ok=True)
BAGS = '/home/elechim/curb_test/bags'; VOICE = '/home/elechim/.sobits_tts/piper/en_US-lessac-medium.onnx'
EXE = os.path.join(HERE, '../install/operator_tracker/lib/operator_tracker/tracker_offline')
F = {s: ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', s) for s in (18, 20, 22, 26, 28, 30, 34, 40, 46, 60)}
FR = {s: ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', s) for s in (18, 20, 22, 26, 28, 30)}
BG = (24, 26, 30); ORANGE = (255, 140, 0); GREEN = (60, 220, 120); RED = (235, 70, 60); GREY = (150, 150, 150)


def bag(name): return f'{BAGS}/{name}_2026-09-24_essential'
def t0of(name): return Info().read_metadata(bag(name), 'mcap').starting_time.nanoseconds / 1e9


def text(img, xy, s, size=28, color=(255, 255, 255), bold=True, anchor='la', shadow=True):
    p = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)); d = ImageDraw.Draw(p); f = (F if bold else FR)[size]
    if shadow: d.text((xy[0] + 2, xy[1] + 2), s, font=f, fill=(0, 0, 0), anchor=anchor)
    d.text(xy, s, font=f, fill=color, anchor=anchor)
    img[:] = cv2.cvtColor(np.array(p), cv2.COLOR_RGB2BGR)


def canvas(): return np.full((H, W, 3), BG[::-1], np.uint8)


def caption(img, title, sub=None):
    cv2.rectangle(img, (0, 0), (W, 64 if not sub else 92), (30, 32, 38), -1)
    cv2.rectangle(img, (0, 0), (8, 64 if not sub else 92), ORANGE[::-1], -1)
    text(img, (24, 14), title, 34)
    if sub: text(img, (24, 58), sub, 22, (200, 200, 200), bold=False)


def fit(img, w, h):
    s = min(w / img.shape[1], h / img.shape[0]); return cv2.resize(img, (int(img.shape[1] * s), int(img.shape[0] * s)))


def paste(dst, src, x, y): dst[y:y + src.shape[0], x:x + src.shape[1]] = src


# ---------------------------------------------------------------- bag data (loaded once per window)
class Window:
    """Messages of a bag between t1 and t2 (bag-relative), indexed by header stamp."""
    def __init__(self, name, t1, t2, topics):
        self.name, self.t0 = name, t0of(name); self.m = {t: [] for t in topics}
        for tp, m, _ in reader(bag(name), topics, self.t0 + t1 - 0.5):
            if stamp(m) > self.t0 + t2 + 0.5: break
            self.m[tp].append((stamp(m) - self.t0, m))

    def at(self, tp, t):
        L = self.m[tp]; return min(L, key=lambda q: abs(q[0] - t))[1] if L else None


def image(m): return cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)


def depth(m):
    d = bytes(m.data); i = d.find(b'\x1f\x8b\x08'); h, w = np.frombuffer(d[:8], np.uint32)
    return np.frombuffer(gzip.decompress(d[i:]), np.uint16, count=int(h) * int(w)).reshape(int(h), int(w))


def depth_vis(z):
    v = cv2.applyColorMap(np.clip(z.astype(float) / 9000 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    v[(z == 0) | (z == 65535)] = 0; return v


class Cands:
    """Depth person candidates (+ colours) of one camera from the recorded run, bag-relative times."""
    def __init__(self, name, cam):
        t0 = t0of(name); c = f'{HERE}/out/depth/{name}/candidates'
        col = {round(stamp(m), 4): list(m.color) for _, m, _ in reader(c, [f'/{cam}_depth/colors'])}
        self.L = []
        for _, m, _ in reader(c, [f'/{cam}_depth/candidates']):
            cc = col.get(round(stamp(m), 4), [0] * len(m.candidates))
            self.L.append((stamp(m) - t0, [(k, cc[i] if i < len(cc) else 0) for i, k in enumerate(m.candidates) if k.flags & 1]))
        self.T = np.array([l[0] for l in self.L])

    def at(self, t):
        i = int(np.abs(self.T - t).argmin()); return self.L[i][1] if abs(self.T[i] - t) < 0.12 else []


def draw_box(img, cam, k, colr, scale=1.0, label=True):
    r = np.hypot(k.position.x, k.position.y); ux, uy = -k.position.y / r, k.position.x / r; w = max(k.width, .5) / 2 + .1
    P = np.array([[k.position.x + s * ux * w, k.position.y + s * uy * w, k.position.z + z] for s in (-1, 1) for z in (0, k.height + .1)])
    uv, ok = project(cam, P)
    if ok.sum() < 2: return
    uv = uv[ok] * scale; u0, v0 = uv.min(0).astype(int); u1, v1 = uv.max(0).astype(int)
    c = {0: (230, 230, 230), 1: (0, 230, 255), 2: (0, 140, 255)}[colr]
    cv2.rectangle(img, (u0, v0), (u1, v1), c, 3)
    if label:
        text(img, (u0, max(0, v0 - 30)), f"person {['', 'yellow', 'orange'][colr]} {r:.1f} m".replace('  ', ' '), 22, c[::-1])


def people(name, inp):
    r = subprocess.run([EXE, 'people'], stdin=open(f'{HERE}/out/depth/{name}/{inp}.txt'), capture_output=True, text=True, check=True)
    R = np.array([l.split() for l in r.stdout.splitlines()], float); R[:, 0] -= t0of(name); return R


def poses(name, inp):
    t0 = t0of(name); P = []
    for ln in open(f'{HERE}/out/depth/{name}/{inp}.txt'):
        if ln[0] == 'S': a = ln.split(); P.append((float(a[1]) - t0, float(a[2]), float(a[3]), float(a[4])))
    return np.array(P)


def topdown(win, t, R=None, P=None, size=600, half=11.0, wedge=None, title=None):
    """Top-down: base_link, forward = up, non-ground lidar points (reflective in red), confirmed tracks."""
    img = np.full((size, size, 3), 16, np.uint8); s = size / (2 * half); c = size // 2
    def px(x, y): return int(c - y * s), int(c - x * s)
    for r in (5, 10): cv2.circle(img, (c, c), int(r * s), (50, 50, 50), 1)
    if wedge:
        pts = [(c, c)] + [px(15 * np.cos(np.radians(a)), 15 * np.sin(np.radians(a))) for a in np.linspace(*wedge, 20)]
        ov = img.copy(); cv2.fillPoly(ov, [np.array(pts)], (40, 40, 160)); img[:] = cv2.addWeighted(ov, .5, img, .5, 0)
    m = win.at('/velodyne_points', t)
    if m is not None:
        q = cloud_to_struct(m); x, y, z, it = q['x'] + .03, q['y'] + .029, q['z'] + .6, q['intensity']
        ok = np.isfinite(x) & (z > -.2) & (z < 2.2) & (np.abs(x) < half) & (np.abs(y) < half)
        for xx, yy, ii in zip(x[ok], y[ok], it[ok]):
            u, v = px(xx, yy); img[max(0, v - 1):v + 1, max(0, u - 1):u + 1] = (60, 60, 255) if ii > 100 else (200, 200, 200)
    cv2.rectangle(img, px(.45, .35), px(-.45, -.35), (255, 200, 80), -1)
    if R is not None:
        k = int(np.abs(P[:, 0] - t).argmin()); _, X, Y, Wy = P[k]; cw, sw = np.cos(Wy), np.sin(Wy)
        Q = R[(np.abs(R[:, 0] - t) < .051) & (R[:, 2] == 2) & (R[:, 8] <= .5)]
        for q in Q:
            dx, dy = q[4] - X, q[5] - Y; bx, by = cw * dx + sw * dy, -sw * dx + cw * dy
            col = {0: (230, 230, 230), 1: (0, 230, 255), 2: (0, 140, 255)}[int(q[3])]
            cv2.circle(img, px(bx, by), int(.45 * s), col, 3); text(img, (px(bx, by)[0] + 14, px(bx, by)[1] - 12), f'#{int(q[1])}', 22, col[::-1])
    if title: text(img, (12, 10), title, 26)
    return img


# ---------------------------------------------------------------- narration
SEG = [
    ('title', [(0, "Following a road worker in high-visibility clothing, with no machine learning.")], 0),
    ('how', [(0, "Three sensors feed the tracker. The Velodyne finds clusters with retroreflective tape. The front and back "
                 "depth cameras find standing person shapes. The cameras read the vest colour. Every worker in hi-vis is "
                 "tracked, but only the operator, chosen by a handshake, is followed. When unsure, the robot stops.")], 0),
    ('depth', [(0, "Behind-left, the robot's flag blocks the lidar. There, the back depth camera finds the workers as "
                   "standing shapes that touch the ground. The hanging flag fails that test.")], 0),
    ('mission', 'EVENTS', 0),
    ('end', [(0, "Two fixes today: a depth-only detection needs vest colour, and no goal is sent while the operator is "
                 "unseen. Everything ran on recorded bags only. Next: the infrared recordings, and Nav two goals.")], 0),
]
MISSION_TALK = [  # bag time, text
    (49.8, "A full mission. A handshake is requested: exactly one person with tape must stand in the zone."),
    (54.5, "Locked. The green ring is the operator. Other hi-vis workers get their own number, but are never followed."),
    (66.0, "The operator is tracked with a constant velocity Kalman filter, in the odometry frame, and matched only "
           "inside a gate around the prediction."),
    (83.7, "Here the operator is hidden for a moment. The robot stops and holds. One clear match with tape, and it "
           "resumes."),
    (92.3, "Lost again. After ten seconds without the operator, the lock is dropped, and a new handshake is needed."),
]


def tts(key, s):
    f = f'{TMP}/{key}.wav'
    subprocess.run(['piper', '-m', VOICE, '-f', f, '--sentence-silence', '0.25'], input=s, text=True, capture_output=True, check=True)
    w = wave.open(f); a = np.frombuffer(w.readframes(w.getnframes()), np.int16); sr = w.getframerate(); return a, sr


# ---------------------------------------------------------------- segments: frame generators given duration
def seg_title(n):
    win = Window('prato-curva-1138', 110, 110.2, ['/back_camera/camera/color/image_raw/compressed'])
    bgimg = cv2.GaussianBlur(fit(image(win.at('/back_camera/camera/color/image_raw/compressed', 110)), W, H), (0, 0), 6) // 3
    for i in range(n):
        f = canvas(); paste(f, bgimg, 0, 0)
        text(f, (W // 2, 250), 'Following hi-vis operators', 60, anchor='mm')
        text(f, (W // 2, 330), 'lidar + D456 depth + vest colour · no machine learning', 28, (255, 190, 90), anchor='mm')
        text(f, (W // 2, 420), 'operator_follow · bag replays · 2026-12-04', 22, GREY, bold=False, anchor='mm')
        yield f


def seg_wedge(n):
    win = Window('prato-curva-1138', 108, 118, ['/velodyne_points', '/back_camera/camera/color/image_raw/compressed'])
    for i in range(n):
        t = 108 + 10 * i / n; f = canvas(); caption(f, 'The problem: a blind wedge behind-left', 'the flag and its pole block the VLP16 at ~150°')
        td = topdown(win, t, wedge=(140, 165), size=600); paste(f, td, 20, 105)
        text(f, (40, 115), 'lidar, top view (forward = up)', 22, GREY, bold=False)
        cam = fit(image(win.at('/back_camera/camera/color/image_raw/compressed', t)), 630, 600); paste(f, cam, 635, 105 + (600 - cam.shape[0]) // 2)
        text(f, (650, 115), 'back camera: two workers in the wedge', 22, (255, 255, 255))
        text(f, (40, 660), 'red wedge: almost no lidar returns', 22, RED)
        yield f


def seg_depth(n):
    win = Window('prato-curva-1138', 104, 120, ['/back_camera/camera/color/image_raw/compressed', '/back_camera/camera/aligned_depth_to_color/image_raw/zstd'])
    C = Cands('prato-curva-1138', 'back'); cache = {}
    for i in range(n):
        t = 104 + 15 * i / n; f = canvas(); caption(f, 'Back D456 depth: standing person shapes', 'ground removed · clusters · height 1.3-2.1 m · on the ground · 0.2-0.9 m wide')
        ci = image(win.at('/back_camera/camera/color/image_raw/compressed', t)); key = round(t * 10)
        if key not in cache: cache = {key: depth_vis(depth(win.at('/back_camera/camera/aligned_depth_to_color/image_raw/zstd', t)))}
        dz = cache[key].copy()
        for k, col in C.at(t): draw_box(ci, 'back_camera', k, col); draw_box(dz, 'back_camera', k, col, label=False)
        a, b = fit(ci, 630, 360), fit(dz, 630, 360); paste(f, a, 5, 150); paste(f, b, 645, 150)
        text(f, (15, 118), 'colour (vest read on the person\'s own pixels)', 22, (255, 255, 255)); text(f, (655, 118), 'depth (near = blue, far = red)', 22, (255, 255, 255))
        text(f, (W // 2, 560), 'flag (0.7 m, does not touch the ground): rejected', 26, GREY, anchor='mm')
        text(f, (W // 2, 610), f'curva 11:38   t = {t:5.1f} s', 22, GREY, bold=False, anchor='mm')
        yield f


def seg_track(n):
    win = Window('prato-curva-1138', 102, 122, ['/velodyne_points', '/back_camera/camera/color/image_raw/compressed'])
    R0, R1 = people('prato-curva-1138', 'in_none'), people('prato-curva-1138', 'in_front_back'); P = poses('prato-curva-1138', 'in_none')
    for i in range(n):
        t = 102 + 20 * i / n; f = canvas(); caption(f, 'Tracking: confirmed hi-vis people', 'depth has no tape: it may keep a track alive, never confirm or lock')
        a = topdown(win, t, R0, P, size=540, half=10, wedge=(140, 165), title='lidar only'); b = topdown(win, t, R1, P, size=540, half=10, wedge=(140, 165), title='lidar + depth')
        paste(f, a, 60, 110); paste(f, b, 680, 110)
        text(f, (W // 2, 672), f'curva 11:38   t = {t:5.1f} s   (circles: confirmed people, #id)', 22, GREY, bold=False, anchor='mm')
        yield f


def seg_front(n):
    win = Window('prato-curva-1138', 141, 146.5, ['/front_camera/camera/color/image_raw/compressed'])
    C = Cands('prato-curva-1138', 'front'); vals = VALS
    split = int(n * .45)
    for i in range(n):
        f = canvas(); caption(f, 'Front D456: the same detector, for redundancy', 'whole front field of view, 1-8 m')
        if i < split:
            t = 141 + 5.5 * i / split; ci = image(win.at('/front_camera/camera/color/image_raw/compressed', t))
            for k, col in C.at(t): draw_box(ci, 'front_camera', k, col)
            a = fit(ci, 1100, 560); paste(f, a, (W - a.shape[1]) // 2, 110)
            text(f, (W // 2, 690), f'front camera, curva 11:38, t = {t:5.1f} s', 22, GREY, bold=False, anchor='mm')
        else:
            text(f, (W // 2, 140), 'Simulated 10 s lidar outage (curva 11:38, 141-151 s)', 30, anchor='mm')
            text(f, (W // 2, 180), 'confirmed person-seconds in those 10 s', 22, GREY, bold=False, anchor='mm')
            prog = min(1, (i - split) / (FPS * 1.5)); mx = max(v for _, v, _ in vals)
            for j, (lab, v, c) in enumerate(vals):
                y = 250 + j * 120; L = int(700 * v / mx * prog)
                text(f, (90, y + 22), lab, 26); cv2.rectangle(f, (480, y), (480 + max(L, 3), y + 60), c[::-1], -1)
                text(f, (490 + L, y + 18), f'{v * prog:.1f}', 28)
        yield f


def seg_fixes(n):
    tiles = cv2.imread(f'{HERE}/out/depth/prato-strada/review_front.jpg')
    plain = tiles[0:200, 0:480] if tiles is not None else np.zeros((200, 480, 3), np.uint8)
    win = Window('prato-curva-1138', 143, 143.2, ['/front_camera/camera/color/image_raw/compressed'])
    ci = image(win.at('/front_camera/camera/color/image_raw/compressed', 143.0)); C = Cands('prato-curva-1138', 'front')
    for k, col in C.at(143.0): draw_box(ci, 'front_camera', k, col)
    pale = fit(ci, 480, 270)
    for i in range(n):
        f = canvas(); caption(f, 'Two fixes and one limit')
        ph = min(2, int(3.3 * i / n))
        items = [('1  Depth-only detections need vest colour', 'fences, vans, posts no longer cause false stops'),
                 ('2  No goal while the operator is unseen', 'after 0.3 s unseen; the prediction slows down instead of running off'),
                 ('!  Limit: a sunlit yellow vest looks white', 'saturation ~20 in the front camera: colour cannot tell it from a white shirt')]
        for j, (a, b) in enumerate(items):
            colr = (255, 255, 255) if j <= ph else (90, 90, 90)
            text(f, (40, 120 + j * 70), a, 28, colr); text(f, (70, 156 + j * 70), b, 20, (190, 190, 190) if j <= ph else (70, 70, 70), bold=False)
        if ph == 0:
            paste(f, plain, 60, 360); text(f, (60, 575), 'front depth shapes without colour: now ignored', 22, GREY, bold=False)
            cv2.line(f, (60, 360), (540, 560), RED[::-1], 4); cv2.line(f, (540, 360), (60, 560), RED[::-1], 4)
        elif ph == 1:
            x0, y0 = 120, 560; cv2.line(f, (x0, y0), (x0 + 900, y0), (90, 90, 90), 2)
            text(f, (x0 + 270, y0 + 18), 'last seen', 20, GREY, bold=False); cv2.circle(f, (x0 + 300, y0), 10, GREEN[::-1], -1)
            cv2.line(f, (x0 + 300, y0), (x0 + 800, y0 - 140), RED[::-1], 3); text(f, (x0 + 650, y0 - 200), 'before: kept extrapolating', 22, RED)
            cv2.line(f, (x0 + 300, y0), (x0 + 450, y0 - 40), GREEN[::-1], 3); text(f, (x0 + 420, y0 - 90), 'now: slows, no goal sent', 22, GREEN)
        else:
            paste(f, pale, 60, 360); text(f, (60, 640), 'right: yellow vest, almost white to the camera', 22, GREY, bold=False)
        yield f


def seg_end(n):
    for i in range(n):
        f = canvas(); caption(f, 'Summary')
        rows = [('Mission', 'handshake, 30 s following, hold, resume, stop when lost'), ('Back depth', 'worker in the blind wedge confirmed 14 s longer'),
                ('Front depth', 'carries a vest wearer through a lidar outage'), ('Fixes', 'depth-only needs vest colour; no goal while unseen'),
                ('Limit', 'sunlit yellow vests look white: tape / infrared needed'), ('Tested', 'bags only; never commanded the robot')]
        for j, (a, b) in enumerate(rows):
            text(f, (80, 130 + j * 76), a, 30, ORANGE); text(f, (330, 134 + j * 76), b, 26, bold=False)
        yield f


def seg_how(n):
    for i in range(n):
        f = canvas(); caption(f, 'How it works', 'hand-made rules only: geometry, thresholds, clustering, Kalman filter')
        boxes = [((40, 130), 'VLP16 lidar', 'clusters with retroreflective tape'), ((40, 290), 'Front + back D456 depth', 'standing person shapes'),
                 ((40, 450), 'Cameras', 'vest colour on the person')]
        prog = i / max(1, n - 1)
        for j, ((x, y), a, b) in enumerate(boxes):
            on = prog > j * .15
            cv2.rectangle(f, (x, y), (x + 400, y + 110), (70, 70, 80) if on else (40, 40, 45), -1)
            text(f, (x + 18, y + 20), a, 28, (255, 255, 255) if on else (90, 90, 90)); text(f, (x + 18, y + 64), b, 22, (200, 200, 200) if on else (80, 80, 80), bold=False)
            if on: cv2.arrowedLine(f, (x + 400, y + 55), (560, 330 if j != 1 else 330), (150, 150, 150), 2, tipLength=.03)
        for j, ((x, y), a, b, c) in enumerate([((570, 170), 'People tracker', 'every hi-vis worker, own #id', (90, 160, 255)),
                                               ((570, 400), 'Operator lock', 'handshake, Kalman, stop when unsure', GREEN)]):
            on = prog > .5 + j * .15
            cv2.rectangle(f, (x, y), (x + 420, y + 120), c[::-1] if on else (40, 40, 45), 3)
            text(f, (x + 18, y + 22), a, 30, (255, 255, 255) if on else (90, 90, 90)); text(f, (x + 18, y + 70), b, 22, (210, 210, 210) if on else (80, 80, 80), bold=False)
        if prog > .8:
            cv2.arrowedLine(f, (990, 460), (1080, 460), (150, 150, 150), 2, tipLength=.1)
            cv2.rectangle(f, (1090, 410), (1250, 510), (60, 60, 60), 2); text(f, (1170, 445), 'goal', 26, GREY, anchor='mm'); text(f, (1170, 480), '(Nav2, next)', 20, GREY, bold=False, anchor='mm')
        yield f


MISSION = ('prato-curva-1138', 49.5, 103.0, 50.0, ['zone_x_min=-6', 'zone_x_max=-1.5', 'zone_y_min=-3', 'zone_y_max=3'])
STATE_COL = {'IDLE': GREY, 'LOCKING': (80, 160, 255), 'FOLLOWING': GREEN, 'FOLLOWING_UNSEEN': (180, 220, 120), 'AMBIGUOUS': ORANGE, 'LOST_HOLD': RED}


def mission_data():
    name, a, b, tl, zone = MISSION; t0 = t0of(name); out = []; done = False
    for ln in open(f'{HERE}/out/depth/{name}/in_front_back.txt'):
        if ln[0] == 'S' and not done and float(ln.split()[1]) - t0 >= tl: out.append(f'L {float(ln.split()[1]):.4f}\n'); done = True
        out.append(ln)
    r = subprocess.run([EXE] + zone, input=''.join(out), capture_output=True, text=True, check=True)
    O = [(float(l.split()[0]) - t0, l.split()[1], int(l.split()[2]), float(l.split()[3]), float(l.split()[4])) for l in r.stdout.splitlines()]
    ev = [(float(l.split(' ', 1)[0]) - t0, l.split(' ', 1)[1]) for l in r.stderr.splitlines()]
    return O, ev, people(name, 'in_front_back'), poses(name, 'in_front_back')


def seg_mission(n):
    name, a, b, tl, zone = MISSION; O, ev, R, P = MDATA; t0 = t0of(name)
    OT = np.array([o[0] for o in O]); topics = ['/velodyne_points', '/front_camera/camera/color/image_raw/compressed', '/back_camera/camera/color/image_raw/compressed']
    last = {}; rd = reader(bag(name), topics, t0 + a - 0.3); pend = None; trail = []
    zx = [float(z.split('=')[1]) for z in zone]
    for i in range(n):
        t = a + (b - a) * i / n
        while True:  # stream the bag up to t
            if pend is None:
                try: pend = next(rd)
                except StopIteration: break
            tp, m, _ = pend
            if stamp(m) - t0 > t: break
            last[tp] = m; pend = None
        k = int(np.abs(OT - t).argmin()); _, st, lid, ox, oy = O[k]
        pk = int(np.abs(P[:, 0] - t).argmin()); _, X, Y, Wy = P[pk]; cw, sw = np.cos(Wy), np.sin(Wy)
        def base(x, y): dx, dy = x - X, y - Y; return cw * dx + sw * dy, -sw * dx + cw * dy
        if st.startswith('FOLLOWING') and np.isfinite(ox): trail.append((ox, oy))
        if st in ('IDLE', 'LOCKING'): trail = []
        f = canvas(); size, half = 640, 12.0; td = np.full((size, size, 3), 16, np.uint8); s = size / (2 * half); c = size // 2
        def px(x, y): return int(c - y * s), int(c - x * s)
        for rr in (5, 10): cv2.circle(td, (c, c), int(rr * s), (50, 50, 50), 1)
        text(td, (px(5, 0)[0] + 4, px(5, 0)[1]), '5 m', 18, (90, 90, 90), bold=False)
        m = last.get('/velodyne_points')
        if m is not None:
            q = cloud_to_struct(m); x, y, z, it = q['x'] + .03, q['y'] + .029, q['z'] + .6, q['intensity']
            ok = np.isfinite(x) & (z > -.2) & (z < 2.2) & (np.abs(x) < half) & (np.abs(y) < half)
            u = (c - y[ok] * s).astype(int); v = (c - x[ok] * s).astype(int); hot = it[ok] > 100
            td[np.clip(v, 0, size - 1), np.clip(u, 0, size - 1)] = (170, 170, 170)
            for uu, vv in zip(u[hot], v[hot]): cv2.circle(td, (uu, vv), 2, (60, 60, 255), -1)
        if st == 'LOCKING':
            cv2.rectangle(td, px(zx[1], zx[3]), px(zx[0], zx[2]), (255, 160, 80), 2); text(td, (px(zx[0], zx[3])[0], px(zx[0], zx[3])[1] + 6), 'handshake zone', 20, (80, 160, 255))
        cv2.rectangle(td, px(.45, .35), px(-.45, -.35), (255, 200, 80), -1); cv2.arrowedLine(td, (c, c), (c, c - 30), (255, 200, 80), 2)
        Q = R[(np.abs(R[:, 0] - t) < .051) & (R[:, 2] == 2) & (R[:, 8] <= .5)]
        tracks = []
        for q in Q:
            bx, by = base(q[4], q[5]); col = {0: (230, 230, 230), 1: (0, 230, 255), 2: (0, 140, 255)}[int(q[3])]
            isop = np.isfinite(ox) and np.hypot(q[4] - ox, q[5] - oy) < .6 and st != 'IDLE'
            tracks.append((bx, by, int(q[1]), col, isop))
            cv2.circle(td, px(bx, by), int(.45 * s), col, 2); text(td, (px(bx, by)[0] + 14, px(bx, by)[1] - 14), f'#{int(q[1])}', 20, col[::-1])
        if len(trail) > 1:
            pts = np.array([px(*base(x, y)) for x, y in trail[-200:]]); cv2.polylines(td, [pts], False, GREEN[::-1], 2)
        if st != 'IDLE' and st != 'LOCKING' and np.isfinite(ox):
            bx, by = base(ox, oy); cc = STATE_COL.get(st, GREEN)[::-1]
            cv2.circle(td, px(bx, by), int(.75 * s), cc, 4); text(td, (px(bx, by)[0] - 50, px(bx, by)[1] + 24), 'OPERATOR', 20, cc[::-1])
        paste(f, td, 10, 70)
        # cameras with track boxes
        for j, (cam, topic) in enumerate([('front_camera', topics[1]), ('back_camera', topics[2])]):
            im = last.get(topic)
            if im is None: continue
            ci = image(im)
            for bx, by, tid, col, isop in tracks:
                rr = np.hypot(bx, by); ux, uy = -by / rr, bx / rr
                Pp = np.array([[bx + sg * ux * .35, by + sg * uy * .35, -.43 + zz] for sg in (-1, 1) for zz in (0, 1.85)])
                uv, okk = project(cam, Pp)
                if okk.sum() < 3: continue
                u0, v0 = uv[okk].min(0).astype(int); u1, v1 = uv[okk].max(0).astype(int)
                cc = GREEN[::-1] if isop else col
                cv2.rectangle(ci, (u0, v0), (u1, v1), cc, 6 if isop else 3)
                text(ci, (u0, max(0, v0 - 44)), 'OPERATOR' if isop else f'#{tid}', 40, cc[::-1])
            ci = fit(ci, 615, 285); paste(f, ci, 660 + (615 - ci.shape[1]) // 2, 100 + j * 315)
            text(f, (668, 74 + j * 315), ['front camera', 'back camera'][j], 22, GREY, bold=False)
        # state banner
        sc = STATE_COL.get(st, GREY); cv2.rectangle(f, (0, 0), (W, 64), (30, 32, 38), -1); cv2.rectangle(f, (0, 0), (8, 64), sc[::-1], -1)
        reason = [e for e in ev if e[0] <= t + .05]; why = reason[-1][1].split(': ', 1)[-1] if reason else 'waiting for a handshake request'
        text(f, (24, 12), 'Full mission:', 30); text(f, (240, 12), st.replace('_UNSEEN', ' (unseen: no goal)'), 30, sc)
        text(f, (620, 20), why, 22, (220, 220, 220), bold=False)
        text(f, (W - 20, 20), f'curva 11:38  t = {t:5.1f} s  (1x)', 20, GREY, bold=False, anchor='ra')
        yield f


GEN = {'how': seg_how, 'mission': seg_mission, 'title': seg_title, 'wedge': seg_wedge, 'depth': seg_depth, 'track': seg_track, 'front': seg_front, 'fixes': seg_fixes, 'end': seg_end}
VALS = [('with lidar', float(os.environ.get('V_LIDAR', 28.3)), (90, 160, 255)), ('no lidar', float(os.environ.get('V_NONE', 1.5)), RED),
        ('no lidar + front depth', float(os.environ.get('V_FRONT', 8.7)), GREEN)]

if __name__ == '__main__':
    MDATA = mission_data()
    sr = 22050; vw = cv2.VideoWriter(f'{TMP}/video.mp4', cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H)); track = []; total = 0
    for key, talk, mind in SEG:
        if talk == 'EVENTS':
            talk = [(bt - MISSION[1], s_) for bt, s_ in MISSION_TALK]; mind = MISSION[2] - MISSION[1]
        clips = []; end = 0.0
        for j, (off, s_) in enumerate(talk):
            a_, sr = tts(f'{key}{j}', s_); st_ = max(off, end + 0.3) + (0.3 if j == 0 else 0); clips.append((st_, a_)); end = st_ + len(a_) / sr
            if st_ > off + 1: print(f'  warning: {key} line {j} starts {st_ - off:.1f} s late')
        dur = max(mind, end + 0.8); n = int(dur * FPS); buf = np.zeros(n * sr // FPS + sr, np.int16)
        for st_, a_ in clips: i0 = int(st_ * sr); buf[i0:i0 + len(a_)] = a_[:len(buf) - i0]
        track.append(buf[:n * sr // FPS]); total += n / FPS
        for fr in GEN[key](n): vw.write(fr)
        print(f'{key}: {n / FPS:.1f} s', flush=True)
    vw.release()
    w = wave.open(f'{TMP}/audio.wav', 'wb'); w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr); w.writeframes(np.concatenate(track).tobytes()); w.close()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{TMP}/video.mp4', '-i', f'{TMP}/audio.wav', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                    '-crf', '23', '-c:a', 'aac', '-b:a', '128k', '-shortest', OUT], check=True)
    print(f'wrote {OUT}: {total:.1f} s')
