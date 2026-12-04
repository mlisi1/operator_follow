#!/usr/bin/env python3
"""Explainer video (~1.5 min) of the depth-people work, from bag footage, with piper narration.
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
F = {s: ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', s) for s in (18, 20, 22, 26, 28, 30, 34, 46, 60)}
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
    ('title', "Following a road worker in high-visibility clothing, with no machine learning. Just a lidar, two depth "
              "cameras, and a careful tracker."),
    ('wedge', "The Velodyne finds people by the retroreflective tape on their clothing. But behind-left, the robot's flag "
              "and its pole block the lidar. Workers standing there simply disappear."),
    ('depth', "So we read the rear depth camera. We keep points above the ground in that sector, cluster them, and keep "
              "only standing, person-sized shapes that touch the ground. The hanging flag fails that test. The vest "
              "colour is read on the person's own pixels."),
    ('track', "Depth never counts as tape: it can only keep an existing track alive. On the left, lidar only: the "
              "worker's track dies. On the right, with depth, he stays confirmed, with the same number, fourteen "
              "seconds longer."),
    ('front', "The front camera runs the same detector, for redundancy. Normally the lidar already sees these people. "
              "In a simulated ten second lidar outage, front depth keeps the orange-vest worker confirmed for four more "
              "seconds."),
    ('fixes', "Two fixes, and one limit. A depth detection the lidar did not see now needs vest colour, so fences and "
              "vans no longer stop the robot. While the operator is unseen, no goal is sent, and the prediction slows "
              "down instead of running off. The limit: a sunlit yellow vest looks white to the front camera. Colour "
              "cannot find it. The tape, and soon infrared, must."),
    ('end', "Everything was tested on recorded bags only. Next: the new infrared recordings, and goals for Nav two."),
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
        rows = [('Back depth', 'worker in the blind wedge confirmed 14 s longer'), ('Front depth', 'carries a vest wearer through a lidar outage (4 s of 10 s here)'),
                ('Safety', 'depth never adds tape: no lock, no confirmation from depth'), ('Tested', 'bags only; never commanded the robot'),
                ('Limit', 'sunlit yellow vests look white: tape / infrared needed'), ('Next', 'infrared bags (emitter on/off), Nav2 goals')]
        for j, (a, b) in enumerate(rows):
            text(f, (80, 130 + j * 76), a, 30, ORANGE); text(f, (330, 134 + j * 76), b, 26, bold=False)
        yield f


GEN = {'title': seg_title, 'wedge': seg_wedge, 'depth': seg_depth, 'track': seg_track, 'front': seg_front, 'fixes': seg_fixes, 'end': seg_end}
VALS = [('with lidar', float(os.environ.get('V_LIDAR', 28.3)), (90, 160, 255)), ('no lidar', float(os.environ.get('V_NONE', 1.5)), RED),
        ('no lidar + front depth', float(os.environ.get('V_FRONT', 8.7)), GREEN)]

if __name__ == '__main__':
    audio = []; sr = 22050; vw = cv2.VideoWriter(f'{TMP}/video.mp4', cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H)); total = 0
    for key, s in SEG:
        a, sr = tts(key, s); dur = len(a) / sr + 0.8; n = int(dur * FPS); total += n / FPS
        audio.append(np.concatenate([np.zeros(int(.3 * sr), np.int16), a, np.zeros(n * sr // FPS - len(a) - int(.3 * sr), np.int16)]))
        for fr in GEN[key](n): vw.write(fr)
        print(f'{key}: {n / FPS:.1f} s', flush=True)
    vw.release()
    w = wave.open(f'{TMP}/audio.wav', 'wb'); w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr); w.writeframes(np.concatenate(audio).tobytes()); w.close()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{TMP}/video.mp4', '-i', f'{TMP}/audio.wav', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                    '-crf', '23', '-c:a', 'aac', '-b:a', '128k', '-shortest', OUT], check=True)
    print(f'wrote {OUT}: {total:.1f} s')
