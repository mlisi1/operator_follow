#!/usr/bin/env python3
"""Video of operator_follow on the Crosslab lab recording (2026-12-11, robot still, three hi-vis people), from a
replay of live.launch.py (eval/replay_live.sh, raw colour) with manual lock requests. Piper narration.
Panels: front and back colour, top-down lidar view with every tracked hi-vis person, state and goal status.
usage: make_crosslab_video.py <sensor_bag_dir> <replay_out_bag_dir> <out.mp4> [speed=1.5]
Bags only; nothing touches the robot."""
import sys, os, glob, subprocess, wave, json, numpy as np, cv2
from PIL import Image as PImage, ImageDraw, ImageFont
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from operator_follow_msgs.msg import FollowerState, HivisPersonArray

SENSOR, REPLAY, OUT = sys.argv[1:4]; SPEED = float(sys.argv[4]) if len(sys.argv) > 4 else 1.5
W, H, FPS, SR = 1280, 720, 15, 22050
TMP = os.path.join(os.path.dirname(os.path.abspath(OUT)), 'crosslab_video_tmp'); os.makedirs(TMP, exist_ok=True)
VOICE = '/home/elechim/.sobits_tts/piper/en_US-lessac-medium.onnx'
FB, FR = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
F = {}
def font(s, bold=True): return F.setdefault((s, bold), ImageFont.truetype(FB if bold else FR, s))
BG = (24, 26, 30); ORANGE = (255, 140, 0); YELLOW = (235, 235, 40); GREEN = (60, 220, 120); RED = (235, 70, 60)
GREY = (150, 150, 150); BLUE = (80, 160, 255)
STATE = {0: ('IDLE', GREY), 1: ('LOCKING', BLUE), 2: ('FOLLOWING', GREEN), 3: ('AMBIGUOUS', RED), 4: ('LOST_HOLD', RED)}
VELO = (0.251, 0.624); GROUND = -0.454           # new URDF: velodyne in base_link, ground z (live_new_stack.yaml)
ZONE = (1.5, 3.0, -1.0, 1.0)                     # handshake zone in base_link [m]
FOOT = [(0.49, 0.40), (0.49, -0.40), (-0.62, -0.40), (-0.62, 0.40)]

TALK = [  # bag time, narration
    (0.5, "Crosslab, December eleventh. The robot stands still, and three people wear hi-vis vests. "
          "This is our live stack replayed on the recording. Every hi-vis person is tracked, with their own number."),
    (16.0, "The first handshake, requested at the start, times out after fifteen seconds, "
           "although the operator stood alone in the zone. This one needs a closer look."),
    (36.0, "A yellow vest and an orange vest walk around the robot. Hollow grey marks are reflectors that never moved: "
           "probable, never confirmed."),
    (54.5, "A second handshake. The standing operator is locked in three seconds. He is two and a half metres ahead, "
           "inside the following distance, so the robot holds. It sends no speed."),
    (74.0, "Here the recording skips lidar scans. With no input, the robot stops. Ten seconds later, the lock is dropped."),
    (110.5, "A third handshake, but the yellow vest now stands in the zone too. Two candidates: "
            "the robot refuses to guess, and the handshake times out."),
]
INTRO = ("operator_follow at Crosslab", "lab test, robot still  |  replay of the live stack, lock requests by hand")
OUTRO_T = ("What we learned", ["Detections on replay match the robot's live run.",
                               "Locks only on one person alone in the zone; refuses with two.",
                               "Holds when the operator is within the following distance.",
                               "Live: no lock request reached the tracker.",
                               "Recording dropped 8% of lidar scans: record compressed images."])
OUTRO = ("On the robot, the stack ran with the same detections. Next: make lock requests reach the tracker, "
         "and record without dropping lidar scans.")


def text(img, xy, s, size=24, color=(255, 255, 255), bold=True, anchor='la'):
    p = PImage.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)); d = ImageDraw.Draw(p)
    d.text((xy[0] + 2, xy[1] + 2), s, font=font(size, bold), fill=(0, 0, 0), anchor=anchor)
    d.text(xy, s, font=font(size, bold), fill=color, anchor=anchor)
    img[:] = cv2.cvtColor(np.array(p), cv2.COLOR_RGB2BGR)


def wrap(s, n):
    out, line = [], ''
    for w in s.split():
        if len(line) + len(w) + 1 > n: out.append(line); line = w
        else: line = (line + ' ' + w).strip()
    return out + [line] if line else out


def tts(key, s):
    f = f'{TMP}/{key}.wav'
    if not os.path.exists(f):
        subprocess.run(['piper', '-m', VOICE, '-f', f, '--sentence-silence', '0.25'], input=s, text=True,
                       capture_output=True, check=True)
    w = wave.open(f); a = np.frombuffer(w.readframes(w.getnframes()), np.int16); assert w.getframerate() == SR
    return a


def mcap(path): return glob.glob(os.path.join(path, '*.mcap'))[0]


# ------------------------------------------------------------------ replay outputs (small, loaded once)
t0 = make_reader(open(mcap(SENSOR), 'rb')).get_summary().statistics.message_start_time
T_END = (make_reader(open(mcap(SENSOR), 'rb')).get_summary().statistics.message_end_time - t0) / 1e9
TYPES = {'/operator_tracker/state': FollowerState, '/operator_tracker/people': HivisPersonArray,
         '/operator_tracker/operator_pose': PoseWithCovarianceStamped, '/follow/follow_goal_updater/status': String}
rep = {k: [] for k in TYPES}
for _, c, m in make_reader(open(mcap(REPLAY), 'rb')).iter_messages(topics=list(TYPES)):
    rep[c.topic].append(((m.log_time - t0) / 1e9, deserialize_message(m.data, TYPES[c.topic])))
events = []; prev = None
for t, x in rep['/operator_tracker/state']:
    if (x.state, x.reason) != prev:
        prev = (x.state, x.reason)
        if t > 0.1: events.append((t, x.state, x.reason))
print('events:', [(round(t, 1), s, r) for t, s, r in events])


def latest(topic, t):
    v = rep[topic]; lo, hi = 0, len(v)
    while lo < hi:
        mid = (lo + hi) // 2
        if v[mid][0] <= t: lo = mid + 1
        else: hi = mid
    return v[lo - 1] if lo else (None, None)


# ------------------------------------------------------------------ drawing
def bev(cloud, t, w=640, h=290):
    img = np.full((h, w, 3), (34, 36, 42), np.uint8); s = 36.0; cx, cy = w // 2 - 40, h // 2
    px = lambda x, y: (int(cx + x * s), int(cy - y * s))
    for r in range(1, 10):
        cv2.circle(img, px(0, 0), int(r * s), (48, 50, 58), 1)
    if cloud is not None:
        for x, y in cloud:
            u, v = px(x, y)
            if 0 <= u < w and 0 <= v < h: img[v, u] = (120, 120, 120)
    z0, z1 = px(ZONE[0], ZONE[3]), px(ZONE[1], ZONE[2])
    cv2.rectangle(img, z0, z1, BLUE[::-1], 1); text(img, (z0[0], z0[1] - 20), 'handshake zone', 14, BLUE, False)
    cv2.polylines(img, [np.array([px(x, y) for x, y in FOOT], np.int32)], True, (230, 230, 230), 2)
    cv2.arrowedLine(img, px(0, 0), px(0.9, 0), (230, 230, 230), 2, tipLength=0.3)
    st = latest('/operator_tracker/state', t)[1]; following = st is not None and st.state == 2
    tp, op = latest('/operator_tracker/operator_pose', t)
    opxy = (op.pose.pose.position.x, op.pose.pose.position.y) if op is not None and following and t - tp < 0.5 else None
    tpp, ppl = latest('/operator_tracker/people', t)
    if ppl is not None and t - tpp < 0.5:
        for p in ppl.people:
            col = {1: YELLOW, 2: ORANGE}.get(p.color, (200, 200, 200)) if p.status == 2 else GREY
            c = px(p.position.x, p.position.y)
            cv2.circle(img, c, 9, col[::-1], -1 if p.status == 2 else 2)
            text(img, (c[0] + 11, c[1] - 9), str(p.id), 14, col)
            if opxy and np.hypot(p.position.x - opxy[0], p.position.y - opxy[1]) < 0.5:
                cv2.circle(img, c, 17, GREEN[::-1], 3); text(img, (c[0] + 11, c[1] + 6), 'OPERATOR', 14, GREEN)
    text(img, (10, 8), 'top view (lidar), robot facing right, rings every 1 m', 15, (200, 200, 200), False)
    text(img, (10, h - 24), 'filled = confirmed (tape)   hollow grey = probable   colour = vest', 14, (180, 180, 180), False)
    return img


def panel(t, cap, w=640, h=290):
    img = np.full((h, w, 3), BG[::-1], np.uint8)
    st = latest('/operator_tracker/state', t)[1]
    name, col = STATE[st.state] if st is not None else ('-', GREY)
    cv2.rectangle(img, (16, 14), (300, 62), col[::-1], -1); text(img, (158, 38), name, 30, (20, 20, 20), anchor='mm')
    if st is not None: text(img, (316, 26), st.reason[:34], 18, (220, 220, 220), False)
    g = latest('/follow/follow_goal_updater/status', t)[1]
    text(img, (16, 76), 'goal: ' + (g.data[:52] if g is not None else '-'), 17, (200, 200, 200), False)
    text(img, (16, 104), 'velocity sent: 0 m/s (robot still, dry run)', 17, (200, 200, 200), False)
    y = 136
    for te, s, r in [e for e in events if e[0] <= t][-3:]:
        n, c = STATE[s]; text(img, (16, y), f'{te:6.1f} s', 16, (170, 170, 170), False); text(img, (100, y), n, 16, c)
        text(img, (230, y), r[:40], 16, (210, 210, 210), False); y += 24
    if cap:
        cv2.rectangle(img, (0, h - 78), (w, h), (40, 42, 50), -1)
        for i, l in enumerate(wrap(cap, 60)[:3]): text(img, (12, h - 74 + i * 24), l, 17)
    return img


def card(title, sub=None, rows=()):
    img = np.full((H, W, 3), BG[::-1], np.uint8); cv2.rectangle(img, (0, 0), (12, H), ORANGE[::-1], -1)
    text(img, (80, 200 if rows else 290), title, 52)
    if sub: text(img, (80, 280 if rows else 370), sub, 26, (200, 200, 200), False)
    for i, r in enumerate(rows): text(img, (80, 300 + i * 56), '•  ' + r, 28, (230, 230, 230), False)
    return img


# ------------------------------------------------------------------ narration schedule (video seconds)
INTRO_S = 4.0
clips = []; end = 0.0
for i, (tb, s) in enumerate(TALK):
    a = tts(f'talk{i}', s); start = max(INTRO_S + tb / SPEED, end + 0.3); clips.append((start, a, s)); end = start + len(a) / SR
MAIN_S = max(T_END / SPEED, end - INTRO_S + 0.5)
outro_a = tts('outro', OUTRO); OUTRO_S = len(outro_a) / SR + 1.5
TOTAL = INTRO_S + MAIN_S + OUTRO_S
audio = np.zeros(int(TOTAL * SR) + SR, np.int32)
for start, a, _ in clips: audio[int(start * SR):int(start * SR) + len(a)] += a
os_ = int((INTRO_S + MAIN_S + 0.5) * SR); audio[os_:os_ + len(outro_a)] += outro_a
with wave.open(f'{TMP}/audio.wav', 'wb') as w:
    w.setnchannels(1); w.setsampwidth(2); w.setframerate(SR); w.writeframes(np.clip(audio, -32768, 32767).astype(np.int16).tobytes())


def caption_at(v):
    cur = None
    for start, a, s in clips:
        if start <= v <= start + len(a) / SR + 1.0: cur = s
    return cur


# ------------------------------------------------------------------ frames
ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{W}x{H}', '-r', str(FPS),
                       '-i', '-', '-i', f'{TMP}/audio.wav', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '21',
                       '-c:a', 'aac', '-b:a', '128k', '-shortest', OUT], stdin=subprocess.PIPE)
n_intro = int(INTRO_S * FPS); c0 = card(*INTRO)
for _ in range(n_intro): ff.stdin.write(c0.tobytes())

TOPICS = ['/front_camera/camera/color/image_raw/compressed', '/back_camera/camera/color/image_raw/compressed', '/velodyne_points']
last = {}; frame_i = 0; n_main = int(MAIN_S * FPS)


def decode(m): return cv2.imdecode(np.frombuffer(bytes(deserialize_message(m, CompressedImage).data), np.uint8), cv2.IMREAD_COLOR)


def cloud_xy(m):
    a = pc2.read_points_numpy(deserialize_message(m, PointCloud2), field_names=('x', 'y', 'z'), skip_nans=True)
    x, y, z = a[:, 0] + VELO[0], a[:, 1], a[:, 2] + VELO[1]
    k = (z > GROUND + 0.15) & (z < 1.8) & (np.hypot(x, y) > 1.0)    # drop ground and the robot's own body / flag
    return np.stack([x[k], y[k]], 1)[::2]


def emit(t):
    img = np.full((H, W, 3), BG[::-1], np.uint8)
    for j, (k, label) in enumerate(((TOPICS[0], 'front camera'), (TOPICS[1], 'back camera'))):
        if k in last:
            im = cv2.resize(decode(last[k]), (640, 360)); img[40:400, j * 640:(j + 1) * 640] = im
        text(img, (j * 640 + 10, 48), label, 18)
    cv2.rectangle(img, (0, 0), (W, 40), (30, 32, 38), -1); cv2.rectangle(img, (0, 0), (8, 40), ORANGE[::-1], -1)
    text(img, (20, 8), 'operator_follow  |  Crosslab 2026-12-11  |  replay of the live stack', 20)
    text(img, (W - 20, 8), f'bag {t:6.1f} s   x{SPEED:g}', 20, (200, 200, 200), anchor='ra')
    cl = cloud_xy(last[TOPICS[2]]) if TOPICS[2] in last else None
    img[420:710, 0:640] = bev(cl, t)
    img[420:710, 640:1280] = panel(t, caption_at(INTRO_S + t / SPEED))
    ff.stdin.write(img.tobytes())


for _, c, m in make_reader(open(mcap(SENSOR), 'rb')).iter_messages(topics=TOPICS):
    t = (m.log_time - t0) / 1e9
    while frame_i < n_main and frame_i / FPS * SPEED <= t:
        emit(frame_i / FPS * SPEED); frame_i += 1
        if frame_i % 150 == 0: print(f'frame {frame_i}/{n_main}', flush=True)
    last[c.topic] = m.data
while frame_i < n_main: emit(min(frame_i / FPS * SPEED, T_END)); frame_i += 1
c1 = card(OUTRO_T[0], None, OUTRO_T[1])
for _ in range(int(OUTRO_S * FPS)): ff.stdin.write(c1.tobytes())
ff.stdin.close(); ff.wait()
print('done', OUT, f'{TOTAL:.1f} s')
