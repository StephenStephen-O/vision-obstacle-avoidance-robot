"""VISION: a four-wheeled robot that avoids obstacles using only its camera.

Pipeline (Python + OpenCV), every 32 ms:
  1. Grab the 960x540 image from the robot's wide-angle camera.
  2. Learn what the floor looks like (a hue/saturation histogram of the floor
     in front of the robot at start-up) and back-project it on each new image.
     Everything below the horizon that doesn't look like floor is an obstacle.
  3. For every image column, find the first obstacle pixel from the bottom and
     turn that row into a distance on the floor (pinhole camera, known height
     and tilt).
  4. Pick the clearest direction and send speeds to the four wheel motors.
     A short memory of which side an obstacle was last seen on stops the robot
     from turning into something that has slipped out of view.
It saves the raw camera image, the obstacle mask, an annotated image and a
JSON log of every decision, for the video.
"""
import json
import math
import os
import sys

import cv2
import numpy as np
from controller import Robot


def arg(name, default=None):
    a = sys.argv
    return a[a.index(name) + 1] if name in a else default


DT = 32
robot = Robot()
cam = robot.getDevice('camera wide')
cam.enable(DT)
W, H = cam.getWidth(), cam.getHeight()
wheels = {n: robot.getDevice(n) for n in ('fl_wheel_joint', 'fr_wheel_joint', 'rl_wheel_joint', 'rr_wheel_joint')}
for m in wheels.values():
    m.setPosition(float('inf'))
    m.setVelocity(0.0)

OUT = arg('--out')
IDLE = float(arg('--idle', '2.0'))
DURATION = float(arg('--duration', '40'))
ALGO = arg('--algo', 'clearest')   # clearest: steer to the clearest direction | reactive: drive straight, stop and turn | blind: camera ignored
SPEED = float(arg('--speed', '0'))    # only for --algo blind
SAVE = OUT is not None
if SAVE:
    for d in ('raw', 'mask', 'cv'):
        os.makedirs(os.path.join(OUT, d), exist_ok=True)
    log = open(os.path.join(OUT, 'vision_log.jsonl'), 'w', buffering=1)

# ---- robot and camera geometry ----
R_WHEEL = 0.043          # wheel radius (m)
TRACK = 0.30             # effective track width for skid steering (m)
CAM_H = 0.185            # camera height above the floor (m), measured in the simulator
PITCH = 0.22             # camera tilted down (rad)
FX = (W / 2) / math.tan(cam.getFov() / 2)
CY = H / 2.0
ROW_HORIZON = CY - FX * math.tan(PITCH)
S = 2                    # process at half resolution
Ws, Hs = W // S, H // S
HZ = int(ROW_HORIZON / S) + 3     # first processed row below the horizon

# ---- behaviour ----
V_MAX = 0.30             # forward speed (m/s)
W_TURN = 1.4             # spin speed when blocked (rad/s)
D_STOP = 0.50            # obstacle closer than this straight ahead: stop and turn
D_CLEAR = 0.90           # resume driving once the way ahead is this clear
D_SIDE = 0.45            # keep at least this much room at the edges of the view
N_SECT = 12
MEMORY = 2.5             # seconds an obstacle seen at the edge of the view is remembered

floor_hist = None
state, turn_dir, w_s = 'drive', 1, 0.0
seen = {'left': -99.0, 'right': -99.0}
frame = 0


def ground_distance(row_full):
    a = PITCH + math.atan((row_full - CY) / FX)        # angle below the horizon
    return 3.0 if a <= 0.02 else min(3.0, CAM_H / math.tan(a))


def learn_floor(hsv):
    """Hue/saturation histogram of the floor patch right in front of the robot."""
    patch = hsv[int(Hs * 0.78):int(Hs * 0.98), int(Ws * 0.30):int(Ws * 0.70)]
    h = cv2.calcHist([patch], [0, 1], None, [45, 32], [0, 180, 0, 256])
    h = cv2.GaussianBlur(h, (15, 5), 0)         # wide in saturation: distant floor looks paler
    cv2.normalize(h, h, 0, 255, cv2.NORM_MINMAX)
    return h


def obstacle_mask(hsv):
    prob = cv2.calcBackProject([hsv], [0, 1], floor_hist, [0, 180, 0, 256], 1)
    prob = cv2.GaussianBlur(prob, (5, 5), 0)
    floor = (prob > 30).astype(np.uint8)
    floor = cv2.morphologyEx(floor, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    obs = 1 - floor
    obs[:HZ] = 0                                  # only the floor area counts
    obs = cv2.morphologyEx(obs, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(obs, 8)
    for i in range(1, n):                         # drop specks
        if stats[i, cv2.CC_STAT_AREA] < 40:
            obs[lab == i] = 0
    return obs


def free_space(obs):
    """Row (full-res) of the nearest obstacle in each column, and its distance."""
    flipped = obs[::-1]
    hit = flipped.any(axis=0)
    first = np.argmax(flipped, axis=0)
    row_s = np.where(hit, Hs - 1 - first, HZ)
    row_full = (row_s + 1) * S
    dist = np.array([ground_distance(r) for r in row_full])
    return row_full, dist


def decide(dist, t):
    global state, turn_dir, w_s
    sect = [float(np.percentile(c, 10)) for c in np.array_split(dist, N_SECT)]
    ang = [math.atan(((i + 0.5) * W / N_SECT - W / 2) / FX) for i in range(N_SECT)]   # + = right of centre
    mid = N_SECT // 2
    center = min(sect[mid - 2:mid + 2])
    left_edge, right_edge = min(sect[:3]), min(sect[-3:])
    if left_edge < 0.65:
        seen['left'] = t
    if right_edge < 0.65:
        seen['right'] = t
    if state == 'drive' and center < D_STOP:
        left, right = float(np.mean(sect[:mid])), float(np.mean(sect[mid:]))
        turn_dir = 1 if left >= right else -1
        # don't turn toward a side where something was just seen and is now out of view
        if turn_dir == 1 and t - seen['left'] < MEMORY and t - seen['right'] >= MEMORY:
            turn_dir = -1
        elif turn_dir == -1 and t - seen['right'] < MEMORY and t - seen['left'] >= MEMORY:
            turn_dir = 1
        state = 'turn'
    elif state == 'turn' and center > D_CLEAR and min(left_edge, right_edge) > 0.3:
        state = 'drive'
    best = None
    if ALGO == 'blind':
        v, w = SPEED, 0.0
    elif state == 'turn':
        v, w = 0.0, turn_dir * W_TURN
    elif ALGO == 'reactive':
        v, w = V_MAX, 0.0
    else:
        score = [sect[i] - 0.18 * abs(i + 0.5 - mid) for i in range(N_SECT)]
        best = int(np.argmax(score))
        w = -1.6 * ang[best]                                   # steer toward the clearest sector
        if left_edge < D_SIDE:                                 # too close on the left: ease right
            w -= 1.4 * (D_SIDE - left_edge) / D_SIDE
        if right_edge < D_SIDE:                                # too close on the right: ease left
            w += 1.4 * (D_SIDE - right_edge) / D_SIDE
        w = float(np.clip(w, -1.2, 1.2))
        v = V_MAX * float(np.clip((center - D_STOP) / (1.2 - D_STOP), 0.3, 1.0))
    w_s = 0.65 * w_s + 0.35 * w
    return v, w_s, sect, center, best


def drive(v, w):
    vl = (v - w * TRACK / 2) / R_WHEEL
    vr = (v + w * TRACK / 2) / R_WHEEL
    for n, m in wheels.items():
        m.setVelocity(float(np.clip(vl if n[1] == 'l' else vr, -25, 25)))


def annotate(bgr, obs, row_full, dist, v, w):
    out = bgr.copy()
    red = cv2.resize(obs, (W, H), interpolation=cv2.INTER_NEAREST).astype(bool)
    tint = out.copy()
    tint[red] = (40, 40, 235)
    poly = [(0, H)] + [(int((i + 0.5) * S), int(r)) for i, r in enumerate(row_full)] + [(W, H)]
    cv2.fillPoly(tint, [np.array(poly, np.int32)], (90, 200, 70))
    out = cv2.addWeighted(tint, 0.38, out, 0.62, 0)
    cv2.polylines(out, [np.array(poly[1:-1], np.int32)], False, (255, 255, 255), 2, cv2.LINE_AA)
    i = int(np.argmin(dist))
    if dist[i] < 2.0:
        x, y = int((i + 0.5) * S), int(row_full[i])
        cv2.circle(out, (x, y), 8, (40, 40, 235), -1, cv2.LINE_AA)
        cv2.putText(out, f'{dist[i]:.2f} m', (min(x + 12, W - 150), max(y - 12, 40)),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
    base = (W // 2, H - 14)
    if state == 'turn':
        label = 'TURN LEFT' if turn_dir > 0 else 'TURN RIGHT'
        cv2.arrowedLine(out, (W // 2 + 80 * turn_dir, H - 50), (W // 2 - 80 * turn_dir, H - 50),
                        (255, 255, 255), 5, cv2.LINE_AA, tipLength=0.35)
    else:
        a = -w * 0.6
        tip = (int(base[0] + 160 * math.sin(a)), int(base[1] - 160 * math.cos(a) * (0.4 + v / V_MAX)))
        cv2.arrowedLine(out, base, tip, (255, 255, 255), 5, cv2.LINE_AA, tipLength=0.25)
        label = 'FORWARD' if abs(w) < 0.25 else ('STEER LEFT' if w > 0 else 'STEER RIGHT')
    cv2.putText(out, label, (22, 48), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (255, 255, 255), 3, cv2.LINE_AA)
    return out, label


label = ''
while robot.step(DT) != -1:
    t = robot.getTime()
    img = cam.getImage()
    if not img:
        continue
    bgr = np.frombuffer(img, np.uint8).reshape((H, W, 4))[:, :, :3].copy()
    hsv = cv2.cvtColor(cv2.resize(bgr, (Ws, Hs), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2HSV)
    if floor_hist is None:
        floor_hist = learn_floor(hsv)
    obs = obstacle_mask(hsv)
    row_full, dist = free_space(obs)
    v, w, sect, center, best = decide(dist, t)
    if t < IDLE:
        v, w = 0.0, 0.0
    drive(v, w)
    if SAVE:
        ann, label = annotate(bgr, obs, row_full, dist, v, w)
        cv2.imwrite(os.path.join(OUT, 'raw', f'{frame:05d}.jpg'), bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        cv2.imwrite(os.path.join(OUT, 'mask', f'{frame:05d}.png'), obs * 255)
        cv2.imwrite(os.path.join(OUT, 'cv', f'{frame:05d}.jpg'), ann, [cv2.IMWRITE_JPEG_QUALITY, 92])
        log.write(json.dumps({'f': frame, 't': round(t, 3), 'state': state, 'label': label,
                              'v': round(v, 3), 'w': round(w, 3), 'center': round(center, 3),
                              'sect': [round(s, 2) for s in sect],
                              'rows': [int(r) for r in row_full[::4]]}) + '\n')
    frame += 1
    if t >= DURATION:
        drive(0, 0)
        break
