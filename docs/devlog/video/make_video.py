# makes video/lecture.mp4: animated walkthrough of the 2026-12-18 changes, with voiceover
# run from docs/devlog:
#   python3 video/make_video.py BUILD_DIR            full video
#   python3 video/make_video.py BUILD_DIR --stills   one picture per line, to check the layout
# needs ffmpeg, Pillow and macOS `say`
import math
import os
import random
import hashlib
import re
import subprocess
import sys
from collections import deque

from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 1280, 720, 30
BUILD = sys.argv[1] if len(sys.argv) > 1 else 'video/build'
STILLS = '--stills' in sys.argv
VOICE, RATE = 'Samantha', '172'
GAP = 0.45  # seconds of quiet after each line
os.makedirs(BUILD, exist_ok=True)

_fonts = {}


def font(size, bold=False, mono=False):
    k = (size, bold, mono)
    if k not in _fonts:
        if mono:
            _fonts[k] = ImageFont.truetype('/System/Library/Fonts/Menlo.ttc', size)
        else:
            _fonts[k] = ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc', size, index=1 if bold else 0)
    return _fonts[k]


def rgb(h):
    h = h.lstrip('#')
    if len(h) == 3:
        h = ''.join(ch * 2 for ch in h)
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


def fade(c, a, bg='#ffffff'):
    c, bg = rgb(c) if isinstance(c, str) else c, rgb(bg)
    a = max(0.0, min(1.0, a))
    return tuple(int(bg[i] + (c[i] - bg[i]) * a) for i in range(3))


def ease(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3 - 2 * t)


def part(t, a, b):
    return max(0.0, min(1.0, (t - a) / (b - a)))


def tc(d, x, y, s, f, fill='#222'):
    w = d.textlength(s, font=f)
    d.text((x - w / 2, y), s, font=f, fill=fill)


def wrap(d, s, f, maxw):
    lines, cur = [], ''
    for word in s.split():
        test = (cur + ' ' + word).strip()
        if d.textlength(test, font=f) <= maxw:
            cur = test
        else:
            lines.append(cur)
            cur = word
    if cur:
        lines.append(cur)
    return lines


def arrow(d, p0, p1, color='#444', width=3, head=12):
    d.line([p0, p1], fill=color, width=width)
    a = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    pts = [p1, (p1[0] - head * math.cos(a - 0.4), p1[1] - head * math.sin(a - 0.4)),
           (p1[0] - head * math.cos(a + 0.4), p1[1] - head * math.sin(a + 0.4))]
    d.polygon(pts, fill=color)


def dashed(d, p0, p1, color, width=2, dash=8, gap=6):
    L = math.dist(p0, p1)
    if L == 0:
        return
    ux, uy = (p1[0] - p0[0]) / L, (p1[1] - p0[1]) / L
    s = 0
    while s < L:
        e = min(L, s + dash)
        d.line([(p0[0] + ux * s, p0[1] + uy * s), (p0[0] + ux * e, p0[1] + uy * e)], fill=color, width=width)
        s = e + gap


def dashed_rect(d, x0, y0, x1, y1, color, width=2):
    for a, b in [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]:
        dashed(d, a, b, color, width, 6, 4)


def box(d, x, y, w, h, title, sub, fill, outline, a=1.0):
    d.rounded_rectangle((x, y, x + w, y + h), 10, fill=fade(fill, a), outline=fade(outline, a), width=2)
    tc(d, x + w / 2, y + 12, title, font(20, True), fade('#222', a))
    if sub:
        tc(d, x + w / 2, y + 40, sub, font(16), fade('#444', a))


# ---------------------------------------------------------------- scene 0: intro
def s_title(d, img, t):
    a = ease(t * 3)
    tc(d, W / 2, 230, 'Robot lawnmower', font(54, True), fade('#222', a))
    tc(d, W / 2, 305, 'what changed, how it works, how to build it', font(30), fade('#555', a))
    tc(d, W / 2, 380, 'CSCI 4551 final project, Dec 18 2026', font(22), fade('#888', a))


PIPE = [
    (60, 120, 200, 70, 'Lidar', '/scan', '#fde2e2', '#c44'),
    (60, 260, 200, 70, 'Depth camera', '/oak/.../points', '#e0ecfd', '#47c'),
    (60, 400, 200, 70, 'Wheels + IMU', 'ekf_node', '#eeeeee', '#888'),
    (330, 120, 210, 70, 'scan_filter', 'depth veto', '#e3f5e1', '#4a4'),
    (330, 260, 210, 70, 'depth_to_scan', '/depth_scan', '#e0ecfd', '#47c'),
    (610, 120, 220, 70, 'slam_toolbox', '/map', '#fff4d6', '#c90'),
    (610, 280, 220, 70, 'Nav2 costmaps', 'lidar + camera', '#fff4d6', '#c90'),
    (900, 120, 260, 70, 'coverage_tracker', 'what is mowed', '#f1e4fb', '#85b'),
    (900, 280, 260, 70, 'coverage_planner', 'where to go next', '#f1e4fb', '#85b'),
    (900, 440, 260, 70, 'Nav2', 'plans + drives', '#fff4d6', '#c90'),
]
PIPE_ARROWS = [((260, 155), (330, 155), 3), ((260, 295), (330, 295), 4), ((435, 260), (435, 190), 4),
               ((540, 155), (610, 155), 5), ((540, 170), (610, 300), 6), ((540, 295), (610, 320), 6),
               ((260, 435), (610, 175), 5), ((830, 155), (900, 155), 7), ((1030, 190), (1030, 280), 8),
               ((830, 315), (900, 315), 8), ((1030, 350), (1030, 440), 9)]


def s_pipeline(d, img, t):
    n = len(PIPE)
    for i, (x, y, w, h, ti, su, f, o) in enumerate(PIPE):
        a = ease((t * 1.25 - i / n) * 6)
        if a > 0:
            box(d, x, y, w, h, ti, su, f, o, a)
    for p0, p1, after in PIPE_ARROWS:
        a = ease((t * 1.25 - after / n) * 6)
        if a > 0:
            arrow(d, p0, p1, fade('#444', a), 3)
    a = ease((t - 0.85) * 8)
    if a > 0:
        d.line([(1030, 510), (1030, 560), (160, 560), (160, 470)], fill=fade('#444', a), width=3)
        arrow(d, (160, 480), (160, 470), fade('#444', a), 3)
        tc(d, 600, 568, '/cmd_vel drives the wheels', font(18), fade('#555', a))


# ---------------------------------------------------------------- scene 1: side view
def ground(x):
    if x < 0.9:
        return 0.0
    if x < 1.9:
        return 0.26 * ((x - 0.9) / 1.0) ** 1.6
    return 0.26 + 0.04 * (x - 1.9)


SX = lambda x: 90 + x * 240
SY = lambda h: 540 - h * 330
LIDAR_H, CAM_H = 0.26, 0.37
HIT_X = next(x / 100 for x in range(20, 460) if ground(x / 100) >= LIDAR_H)


def side_view(d, lidar_t, show_hit, band_t, cam_t):
    if band_t > 0:
        d.rectangle((SX(0), SY(LIDAR_H + 1.0), SX(4.6), SY(LIDAR_H + 0.18)), fill=fade('#2a6fdb', 0.10 * band_t))
        d.text((SX(0.3), SY(LIDAR_H + 1.0) + 8), 'kept: 0.18 to 1.0 m above the lidar', font=font(18), fill=fade('#2a6fdb', band_t))
    pts = [(SX(x / 50), SY(ground(x / 50))) for x in range(0, 231)]
    d.polygon(pts + [(SX(4.6), 620), (SX(0), 620)], fill='#cfe6bf')
    d.line(pts, fill='#5a7d43', width=3)
    fx = 4.2
    d.rectangle((SX(fx), SY(ground(fx) + 1.0), SX(fx) + 12, SY(ground(fx))), fill='#6b4b2a')
    d.text((SX(fx) - 70, SY(ground(fx) + 1.0) - 2), 'fence', font=font(20), fill='#6b4b2a')
    d.rounded_rectangle((SX(-0.25), SY(0.2), SX(0.2), SY(0)), 6, fill='#444')
    d.rectangle((SX(0) - 7, SY(LIDAR_H) - 7, SX(0) + 7, SY(LIDAR_H) + 7), fill='#d33')
    d.rectangle((SX(-0.1) - 9, SY(CAM_H) - 7, SX(-0.1) + 9, SY(CAM_H) + 7), fill='#2a6fdb')
    d.text((SX(-0.25), SY(CAM_H) - 34), 'camera', font=font(18), fill='#2a6fdb')
    d.text((SX(0.25), SY(LIDAR_H) + 8), 'lidar', font=font(18), fill='#d33')
    lx = HIT_X * ease(lidar_t)
    d.line([(SX(0), SY(LIDAR_H)), (SX(lx), SY(LIDAR_H))], fill='#d33', width=4)
    if show_hit > 0:
        r = 9 + 3 * math.sin(show_hit * 12)
        d.ellipse((SX(HIT_X) - r, SY(LIDAR_H) - r, SX(HIT_X) + r, SY(LIDAR_H) + r), fill='#d33')
        d.text((SX(HIT_X) - 50, SY(LIDAR_H) - 44), f'lidar: {HIT_X:.1f} m', font=font(20, True), fill='#d33')
        a = ease(show_hit * 2)
        d.text((SX(HIT_X) - 40, SY(LIDAR_H) + 60), '"wall" in the SLAM map', font=font(20), fill=fade('#d33', a))
    if cam_t > 0:
        cx, cy = SX(-0.1), SY(CAM_H)
        fy = ground(fx) + 0.6
        e = ease(cam_t * 1.5)
        d.line([(cx, cy), (cx + (SX(fx) - cx) * e, cy + (SY(fy) - cy) * e)], fill='#2a6fdb', width=4)
        gx, gy = 1.9, ground(1.9)
        dashed(d, (cx, cy), (cx + (SX(gx) - cx) * e, cy + (SY(gy) - cy) * e), '#7aa3e8', 2)
        if cam_t > 0.65:
            d.ellipse((SX(fx) - 9, SY(fy) - 9, SX(fx) + 9, SY(fy) + 9), fill='#2a6fdb')
            d.text((SX(3.3), SY(fy) - 40), 'camera: 4.2 m', font=font(20, True), fill='#2a6fdb')
            gxp, gyp = SX(gx), SY(gy)
            d.line([(gxp - 8, gyp - 8), (gxp + 8, gyp + 8)], fill='#666', width=3)
            d.line([(gxp - 8, gyp + 8), (gxp + 8, gyp - 8)], fill='#666', width=3)
            d.text((gxp + 20, gyp + 18), 'grass: below the band, thrown away', font=font(18), fill='#5a7d43')
    for m in range(5):
        d.line([(SX(m), 600), (SX(m), 610)], fill='#999', width=2)
        d.text((SX(m) - 12, 576), f'{m} m', font=font(15), fill='#999')


def s_side1(d, img, t):
    side_view(d, t * 0.7, 0, 0, 0)


def s_side2(d, img, t):
    side_view(d, 0.7 + t, t, 0, 0)


def s_side3(d, img, t):
    side_view(d, 1, 1, ease(t * 2), part(t, 0.15, 0.8))


# ---------------------------------------------------------------- scene 2: veto top view
FENCE = (-4, 4, -2.2, 4.4)
CAM_HALF, MATCH_TOL, CAM_MIN = math.radians(28), 0.3, 1.0
TCX, TCY, TS = 470, 470, 62


def tp(x, y):
    return (TCX + x * TS, TCY - y * TS)


def fence_dist(a):
    dx, dy = -math.sin(a), math.cos(a)
    best = math.inf
    for wx in (FENCE[0], FENCE[1]):
        if abs(dx) > 1e-9:
            t = wx / dx
            if t > 0 and FENCE[2] <= t * dy <= FENCE[3]:
                best = min(best, t)
    for wy in (FENCE[2], FENCE[3]):
        if abs(dy) > 1e-9:
            t = wy / dy
            if t > 0 and FENCE[0] <= t * dx <= FENCE[1]:
                best = min(best, t)
    return best


def ground_hit(a):
    deg = math.degrees(a)
    if -38 < deg < 12:
        return 1.9 + 0.08 * math.sin(deg / 5)
    if -150 < deg < -118:
        return 2.3 + 0.06 * math.cos(deg / 4)
    return None


def laser_index(a):
    al = a + math.pi
    if al > math.pi:
        al -= 2 * math.pi
    return min(2999, round((al + math.pi) / 0.002095))


BEAMS = []
for k in range(180):
    a = -math.pi + k * 2 * math.pi / 180
    f = fence_dist(a)
    g = ground_hit(a)
    BEAMS.append(dict(a=a, r=min(g, f) if g else f, d=f if abs(a) < CAM_HALF else math.inf,
                      cam=abs(a) < CAM_HALF, i=laser_index(a), ground=g is not None))
CAMB = sorted([b for b in BEAMS if b['cam']], key=lambda b: -b['a'])
for b in CAMB:
    b['keep'] = b['r'] < CAM_MIN or b['d'] <= b['r'] + MATCH_TOL


def hitp(b, r):
    return tp(-r * math.sin(b['a']), r * math.cos(b['a']))


def arc_poly(r0, r1, d0, d1):
    pts = [tp(-r1 * math.sin(math.radians(x)), r1 * math.cos(math.radians(x))) for x in range(d0, d1 + 1, 2)]
    pts += [tp(-r0 * math.sin(math.radians(x)), r0 * math.cos(math.radians(x))) for x in range(d1, d0 - 1, -2)]
    return pts


def top_view(d, grow, cone, judged, final, highlight=None):
    x0, y1 = tp(FENCE[0], FENCE[3])
    x1, y0 = tp(FENCE[1], FENCE[2])
    d.rectangle((x0 - 40, y1 - 30, x1 + 40, y0 + 30), fill='#f3f9ef')
    d.polygon(arc_poly(1.75, 2.15, -38, 12), fill='#cfe6bf')
    d.polygon(arc_poly(2.15, 2.5, -150, -118), fill='#cfe6bf')
    d.rectangle((x0, y1, x1, y0), outline='#6b4b2a', width=6)
    d.text((x0, y1 - 26), 'fence', font=font(18), fill='#6b4b2a')
    o = tp(0, 0)
    if cone > 0:
        R = 7 * TS
        p1 = (o[0] - R * math.sin(CAM_HALF), o[1] - R * math.cos(CAM_HALF))
        p2 = (o[0] + R * math.sin(CAM_HALF), o[1] - R * math.cos(CAM_HALF))
        clip = Image.new('L', (W, H), 0)
        ImageDraw.Draw(clip).polygon([o, p1, p2], fill=int(40 * cone))
        d._image.paste(Image.new('RGB', (W, H), rgb('#2a6fdb')), (0, 0), clip)
        dashed(d, o, p1, fade('#2a6fdb', cone))
        dashed(d, o, p2, fade('#2a6fdb', cone))
    status = {}
    for k, b in enumerate(CAMB[:judged]):
        status[id(b)] = 'keep' if b['keep'] else 'drop'
    for b in BEAMS:
        st = status.get(id(b))
        if final and st == 'drop':
            continue
        r = b['r'] * ease(grow)
        hp = hitp(b, r)
        d.line([o, hp], fill='#eeeeee' if st == 'drop' else '#eab0b0', width=1)
        if grow >= 1:
            colr = '#2a2' if st == 'keep' or (final and not st) else '#bbb' if st == 'drop' else '#d33'
            rr = 5 if b['ground'] and not st else 4
            d.ellipse((hp[0] - rr, hp[1] - rr, hp[0] + rr, hp[1] + rr), fill=colr)
    if cone > 0.5 and not final:
        for k, b in enumerate(CAMB):
            if k <= judged or judged == 0:
                hp = hitp(b, b['d'])
                d.rectangle((hp[0] - 3, hp[1] - 10, hp[0] + 3, hp[1] - 4), fill=fade('#2a6fdb', min(1, cone)))
    if highlight is not None:
        d.line([o, hitp(highlight, highlight['r'])], fill='#000', width=3)
    d.rounded_rectangle((o[0] - 14, o[1] - 16, o[0] + 14, o[1] + 16), 5, fill='#444')
    d.polygon([(o[0], o[1] - 26), (o[0] - 7, o[1] - 16), (o[0] + 7, o[1] - 16)], fill='#444')


def legend(d, x, y, items):
    for k, (c, s) in enumerate(items):
        d.ellipse((x, y + k * 30 + 4, x + 14, y + k * 30 + 18), fill=c)
        d.text((x + 24, y + k * 30), s, font=font(18), fill='#333')


def s_top1(d, img, t):
    top_view(d, ease(part(t, 0, 0.55)), ease(part(t, 0.55, 0.9)), 0, False)
    legend(d, 860, 120, [('#d33', 'lidar hit'), ('#2a6fdb', 'camera hit (tall things only)')])


def s_top2(d, img, t):
    n = min(len(CAMB), int(part(t, 0.05, 0.9) * len(CAMB)) + 1)
    b = CAMB[n - 1]
    top_view(d, 1, 1, n, False, b)
    legend(d, 860, 120, [('#d33', 'lidar hit'), ('#2a6fdb', 'camera hit'), ('#2a2', 'kept'), ('#bbb', 'dropped')])
    f = font(22, mono=True)
    d.text((860, 280), f'beam i = {b["i"]}', font=f, fill='#222')
    d.text((860, 316), f'lidar  r = {b["r"]:.2f} m', font=f, fill='#d33')
    d.text((860, 352), f'camera d = {b["d"]:.2f} m', font=f, fill='#2a6fdb')
    if b['keep']:
        d.text((860, 400), 'd <= r + 0.3  ->  keep', font=f, fill='#2a2')
    else:
        d.text((860, 400), f'{b["d"]:.2f} > {b["r"] + 0.3:.2f}  ->  drop', font=f, fill='#d33')


def s_top3(d, img, t):
    top_view(d, 1, 1, len(CAMB), True)
    legend(d, 860, 120, [('#2a2', 'sent to SLAM and Nav2')])
    a = ease(t * 3)
    d.text((860, 200), 'ground hit ahead: gone', font=font(22, True), fill=fade('#2a2', a))
    d.text((860, 236), 'ground hit behind: still there', font=font(22, True), fill=fade('#d33', a))
    d.text((860, 272), '(camera can\'t see back there)', font=font(20), fill=fade('#666', a))


# ---------------------------------------------------------------- scene 3: nav2
def s_odom(d, img, t):
    box(d, 120, 160, 260, 80, 'ekf_node', 'wheels + IMU', '#eeeeee', '#888')
    box(d, 500, 120, 300, 80, '/odom', '0 publishers', '#fde2e2', '#c44')
    box(d, 500, 300, 300, 80, '/odometry/filtered', 'the real one', '#e3f5e1', '#4a4')
    box(d, 920, 200, 240, 90, 'Nav2', 'needs robot speed', '#fff4d6', '#c90')
    arrow(d, (380, 220), (500, 330), '#444')
    a1 = 1 - ease(part(t, 0.35, 0.55))
    dashed(d, (800, 160), (920, 230), fade('#c44', max(a1, 0.25)), 3)
    if t > 0.35:
        e = ease(part(t, 0.35, 0.5))
        d.line([(560, 150), (560 + 180 * e, 170)], fill='#c44', width=5)
        d.line([(560, 170), (560 + 180 * e, 150)], fill='#c44', width=5)
    if t > 0.55:
        e = ease(part(t, 0.55, 0.8))
        arrow(d, (800, 340), (800 + 120 * e, 340 - 70 * e), '#2a2', 4)
    if t > 0.75:
        f = font(20, mono=True)
        a = ease(part(t, 0.75, 0.9))
        for k, s in enumerate(['bt_navigator:      odom_topic: /odometry/filtered',
                               'controller_server: odom_topic: /odometry/filtered',
                               'velocity_smoother: odom_topic: /odometry/filtered']):
            d.text((200, 450 + k * 34), s, font=f, fill=fade('#222', a))


def mini_costmap(d, ox, oy, title, valid, t):
    d.rounded_rectangle((ox, oy, ox + 560, oy + 460), 10, outline='#ccc', width=2)
    tc(d, ox + 280, oy + 12, title, font(22, True, mono=False), '#222')
    cx, cy = ox + 280, oy + 260
    R = 200
    # camera cone
    p1 = (cx - R * math.sin(CAM_HALF), cy - R * math.cos(CAM_HALF))
    p2 = (cx + R * math.sin(CAM_HALF), cy - R * math.cos(CAM_HALF))
    d.polygon([(cx, cy), p1, p2], fill='#e3ecfb')
    rnd = random.Random(3)
    for k in range(26):
        a = math.radians(35 + k * 11)  # all round the sides and back, not in the camera's view
        r = 100 + rnd.random() * 45
        x, y = cx - r * math.sin(a), cy - r * math.cos(a)
        gone = valid and a < math.radians(35) + math.radians(290) * part(t, 0.15, 0.85)
        if gone:
            d.rectangle((x - 9, y - 9, x + 9, y + 9), outline='#e99', width=1)
        else:
            d.rectangle((x - 9, y - 9, x + 9, y + 9), fill='#333')
    if valid and 0.15 < t < 0.9:
        a = math.radians(35) + math.radians(290) * part(t, 0.15, 0.85)
        d.line([(cx, cy), (cx - R * 1.05 * math.sin(a), cy - R * 1.05 * math.cos(a))], fill='#d33', width=3)
    d.rounded_rectangle((cx - 14, cy - 16, cx + 14, cy + 16), 5, fill='#444')
    d.polygon([(cx, cy - 26), (cx - 7, cy - 16), (cx + 7, cy - 16)], fill='#444')
    msg = 'inf = "nothing there": lidar obstacles erased' if valid else 'inf ignored: lidar obstacles stay'
    tc(d, ox + 280, oy + 420, msg, font(19), '#d33' if valid else '#2a2')


def s_inf(d, img, t):
    mini_costmap(d, 60, 80, 'inf_is_valid: True', True, t)
    mini_costmap(d, 660, 80, 'inf_is_valid: False  (ours)', False, t)


def s_turn(d, img, t):
    cx, cy, R = 640, 470, 260
    d.arc((cx - R, cy - R, cx + R, cy + R), 180, 360, fill='#ccc', width=24)
    d.arc((cx - R, cy - R, cx + R, cy + R), 270, 360, fill='#f4c7c7', width=24)
    for v in [0, 0.5, 1.0, 1.5, 2.0]:
        a = math.pi * (1 - v / 2)
        tc(d, cx + (R + 40) * math.cos(a), cy - (R + 40) * math.sin(a) - 12, f'{v:.1f}', font(20), '#555')
    v = 1.9 - 0.9 * ease(part(t, 0.2, 0.7))
    a = math.pi * (1 - v / 2)
    d.line([(cx, cy), (cx + (R - 30) * math.cos(a), cy - (R - 30) * math.sin(a))], fill='#222', width=6)
    d.ellipse((cx - 14, cy - 14, cx + 14, cy + 14), fill='#222')
    tc(d, cx, cy + 30, f'max turn speed: {v:.1f} rad/s', font(30, True), '#222')
    tc(d, cx, cy + 72, 'wz_max (MPPI) and the velocity smoother', font(20), '#666')


# ---------------------------------------------------------------- scene 4: tracker
GC, GR, GCELL, GX0, GY0 = 22, 16, 26, 354, 110


def gpx(x, y):
    return (GX0 + x * GCELL, GY0 + (GR - y) * GCELL)


def tracker_path(s):
    return (11 + 7.0 * math.sin(s), 8 + 4.8 * math.sin(2 * s + 0.6))


TRACK_SAMPLES = [tracker_path(2 * math.pi * k / 1500) for k in range(1501)]
TRACK_FIRST = {}
for k, (x, y) in enumerate(TRACK_SAMPLES):
    for c in range(int(x) - 1, int(x) + 2):
        for r in range(int(y) - 1, int(y) + 2):
            if math.hypot(c + 0.5 - x, r + 0.5 - y) <= 0.8 and (r, c) not in TRACK_FIRST:
                TRACK_FIRST[(r, c)] = k


def draw_tracker(d, grid_a, k, show_legend):
    for r in range(GR):
        for c in range(GC):
            x, y = gpx(c, r + 1)
            wall = r in (0, GR - 1) or c in (0, GC - 1)
            if wall:
                fill = '#5b4a3a'
            elif TRACK_FIRST.get((r, c), 10 ** 9) <= k:
                fill = '#7ccf6a'
            else:
                fill = '#ffffff'
            d.rectangle((x, y, x + GCELL, y + GCELL), fill=fill, outline=fade('#d8d8d8', grid_a))
    x, y = TRACK_SAMPLES[k]
    p = gpx(x, y)
    rr = 0.8 * GCELL
    d.ellipse((p[0] - rr, p[1] - rr, p[0] + rr, p[1] + rr), outline='#2a6', width=2)
    d.rounded_rectangle((p[0] - 10, p[1] - 10, p[0] + 10, p[1] + 10), 4, fill='#333')
    if show_legend:
        mowed = sum(1 for (r, c), v in TRACK_FIRST.items() if v <= k and 0 < r < GR - 1 and 0 < c < GC - 1)
        total = (GR - 2) * (GC - 2)
        d.text((40, 140), f'mowed {100 * mowed / total:.0f}%', font=font(26, True), fill='#222')
        for i, (cl, s) in enumerate([('#ffffff', 'grass'), ('#7ccf6a', 'mowed'), ('#5b4a3a', 'wall')]):
            d.rectangle((40, 200 + i * 36, 64, 224 + i * 36), fill=cl, outline='#999')
            d.text((76, 200 + i * 36), s, font=font(20), fill='#333')
        d.text((40, 330), '/coverage/grid', font=font(20, mono=True), fill='#555')


def s_track1(d, img, t):
    draw_tracker(d, ease(t * 2), 0, False)
    d.text((40, 140), '1 square = 0.25 m', font=font(24, True), fill='#222')


def s_track2(d, img, t):
    draw_tracker(d, 1, int(ease(t) * 1500), False)
    d.text((40, 140), 'mark squares within', font=font(22), fill='#222')
    d.text((40, 170), '0.2 m of the robot', font=font(22), fill='#222')
    d.text((40, 220), '10 times a second', font=font(22), fill='#555')


def s_track3(d, img, t):
    draw_tracker(d, 1, 1500, True)


# ---------------------------------------------------------------- scene 5: planner
PC, PR, PCELL, PX0, PY0 = 22, 16, 28, 320, 96
FREE, MOWED, BLOCKED = 0, 50, 100


class Planner:
    def __init__(self):
        self.cells = [[FREE] * PC for _ in range(PR)]
        for r in range(PR):
            for c in range(PC):
                if r in (0, PR - 1) or c in (0, PC - 1) or (6 <= r <= 8 and 10 <= c <= 12):
                    self.cells[r][c] = BLOCKED
        self.close = [[any(0 <= r + dr < PR and 0 <= c + dc < PC and self.cells[r + dr][c + dc] == BLOCKED
                           for dr in (-1, 0, 1) for dc in (-1, 0, 1)) for c in range(PC)] for r in range(PR)]
        for r in range(PR):
            for c in range(9, PC):
                if self.cells[r][c] == FREE:
                    self.cells[r][c] = MOWED
        self.robot = [15.5, 7.5]
        self.tried = set()
        self.last_dir = -1

    def inside(self, r, c):
        return 0 <= r < PR and 0 <= c < PC

    def can_drive(self, r, c):
        return self.inside(r, c) and self.cells[r][c] in (FREE, MOWED)

    def is_target(self, r, c):
        return self.inside(r, c) and self.cells[r][c] == FREE and (r, c) not in self.tried and not self.close[r][c]

    def bfs(self):
        start = (int(self.robot[1]), int(self.robot[0]))
        seen = {start: 0}
        q = deque([start])
        order = []
        while q:
            r, c = q.popleft()
            order.append((r, c, seen[(r, c)]))
            if self.is_target(r, c):
                return (r, c), order
            for dr, dc in ((0, self.last_dir), (0, -self.last_dir), (1, 0), (-1, 0)):
                n = (r + dr, c + dc)
                if n not in seen and self.can_drive(*n):
                    seen[n] = seen[(r, c)] + 1
                    q.append(n)
        return None, order

    def stretch(self, r, c):
        best = (0, self.last_dir, c)
        for dd in (self.last_dir, -self.last_dir):
            end, n = c, 0
            while n < 12 and self.is_target(r, end + dd):
                end += dd
                n += 1
            if n > best[0]:
                best = (n, dd, end)
        n, dd, end = best
        if n:
            self.last_dir = dd
        return end, [(r, x) for x in (range(c, end + dd, dd) if n else [c])]

    def path(self, goal):
        start = (int(self.robot[1]), int(self.robot[0]))
        dist, prev, done = {start: 0}, {start: None}, set()
        openl = [start]
        while openl:
            cur = min(openl, key=lambda p: dist[p])
            openl.remove(cur)
            if cur in done:
                continue
            done.add(cur)
            if cur == goal:
                break
            r, c = cur
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    if not dr and not dc:
                        continue
                    n = (r + dr, c + dc)
                    if not self.can_drive(*n) or n in done:
                        continue
                    if dr and dc and (not self.can_drive(r + dr, c) or not self.can_drive(r, c + dc)):
                        continue
                    nd = dist[cur] + (1.414 if dr and dc else 1) + (4 if self.close[n[0]][n[1]] else 0)
                    if n not in dist or nd < dist[n]:
                        dist[n], prev[n] = nd, cur
                        openl.append(n)
        out, cur = [], goal
        while cur:
            out.insert(0, (cur[1] + 0.5, cur[0] + 0.5))
            cur = prev.get(cur)
        out[0] = tuple(self.robot)
        pts = []
        for (x0, y0), (x1, y1) in zip(out, out[1:]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.08))
            pts += [(x0 + (x1 - x0) * j / n, y0 + (y1 - y0) * j / n) for j in range(n)]
        pts.append(out[-1])
        return pts

    def mow_at(self, x, y):
        changed = []
        for r in range(int(y) - 1, int(y) + 2):
            for c in range(int(x) - 1, int(x) + 2):
                if self.inside(r, c) and self.cells[r][c] == FREE and math.hypot(c + 0.5 - x, r + 0.5 - y) <= 0.8:
                    self.cells[r][c] = MOWED
                    changed.append((r, c))
        return changed


# run the whole planner once and record it, so frames can be drawn at any moment
PL = Planner()
INIT_CELLS = [row[:] for row in PL.cells]
FIRST_TARGET, FIRST_ORDER = PL.bfs()
FIRST_GOAL_END, FIRST_STRIPE = PL.stretch(*FIRST_TARGET)
TRAJ, MOW_AT, TRIED_AT, GOAL_AT = [tuple(PL.robot)], {}, {}, []
while True:
    if len(GOAL_AT) == 0:
        target = FIRST_TARGET
        goal = (FIRST_TARGET[0], FIRST_GOAL_END)
    else:
        target, _ = PL.bfs()
        if target is None:
            break
        end, _ = PL.stretch(*target)
        goal = (target[0], end)
    GOAL_AT.append((len(TRAJ), goal))
    for p in PL.path(goal):
        PL.robot = list(p)
        for cell in PL.mow_at(*p):
            MOW_AT[cell] = len(TRAJ)
        TRAJ.append(p)
    PL.tried.add(goal)
    TRIED_AT[goal] = len(TRAJ) - 1
FIRST_DRIVE_END = GOAL_AT[1][0] if len(GOAL_AT) > 1 else len(TRAJ) - 1
CLOSE = PL.close


def ppx(x, y):
    return (PX0 + x * PCELL, PY0 + (PR - y) * PCELL)


def draw_plan(d, k, ring=None, target=False, stripe_n=0, goal=None):
    rings = {}
    if ring is not None:
        for r, c, dd in FIRST_ORDER:
            if dd <= ring:
                rings[(r, c)] = dd
    stripe = set(FIRST_STRIPE[:stripe_n])
    for r in range(PR):
        for c in range(PC):
            v = INIT_CELLS[r][c]
            if v == FREE and MOW_AT.get((r, c), 10 ** 9) <= k:
                v = MOWED
            x, y = ppx(c, r + 1)
            if v == BLOCKED:
                fill = '#5b4a3a'
            elif v == MOWED:
                fill = '#7ccf6a'
            else:
                fill = '#fde3cf' if CLOSE[r][c] else '#ffffff'
            if (r, c) in rings and v != BLOCKED:
                fill = '#c9bdf0' if v == FREE else '#9fb6e8'
            if target and (r, c) == FIRST_TARGET:
                fill = '#ffe066'
            if (r, c) in stripe:
                fill = '#ffad5c'
            d.rectangle((x, y, x + PCELL, y + PCELL), fill=fill, outline='#dddddd')
            if (r, c) in rings and ring is not None and rings[(r, c)] == ring:
                tc(d, x + PCELL / 2, y + 5, str(ring), font(14, True), '#333')
            if TRIED_AT.get((r, c), 10 ** 9) <= k:
                tc(d, x + PCELL / 2, y + 3, 'x', font(18, True), '#a33')
    if goal is not None:
        gp = ppx(goal[1] + 0.5, goal[0] + 0.5)
        d.ellipse((gp[0] - 9, gp[1] - 9, gp[0] + 9, gp[1] + 9), fill='#d0f')
    x, y = TRAJ[min(k, len(TRAJ) - 1)]
    p = ppx(x, y)
    rr = 0.8 * PCELL
    d.ellipse((p[0] - rr, p[1] - rr, p[0] + rr, p[1] + rr), outline='#2a6', width=2)
    d.rounded_rectangle((p[0] - 10, p[1] - 10, p[0] + 10, p[1] + 10), 4, fill='#333')


def plan_legend(d):
    items = [('#ffffff', 'not mowed'), ('#7ccf6a', 'mowed'), ('#5b4a3a', 'fence / tree'),
             ('#fde3cf', 'too close to a wall for a goal'), ('#9fb6e8', 'searched by BFS'),
             ('#ffe066', 'nearest unmowed'), ('#ffad5c', 'stripe')]
    for i, (cl, s) in enumerate(items):
        d.rectangle((20, 110 + i * 34, 42, 132 + i * 34), fill=cl, outline='#999')
        d.text((50, 110 + i * 34), s, font=font(17), fill='#333')


MAX_RING = FIRST_ORDER[-1][2]


def s_plan1(d, img, t):
    ring = int(part(t, 0.1, 1.0) * min(4, MAX_RING))
    draw_plan(d, 0, ring)
    plan_legend(d)


def s_plan2(d, img, t):
    ring = min(MAX_RING, 4 + int(part(t, 0, 0.75) * (MAX_RING - 3)))
    draw_plan(d, 0, ring, target=t > 0.78)
    plan_legend(d)


def s_plan3(d, img, t):
    n = 1 + int(part(t, 0.1, 0.7) * (len(FIRST_STRIPE) - 1))
    draw_plan(d, 0, MAX_RING, True, n, (FIRST_TARGET[0], FIRST_GOAL_END) if t > 0.7 else None)
    plan_legend(d)
    if t > 0.7:
        d.text((20, 380), f'stripe: {len(FIRST_STRIPE) - 1} squares = {(len(FIRST_STRIPE) - 1) * 0.25:.2f} m', font=font(18), fill='#333')


def s_plan4(d, img, t):
    k = int(ease(part(t, 0, 0.85)) * FIRST_DRIVE_END)
    draw_plan(d, k, goal=(FIRST_TARGET[0], FIRST_GOAL_END) if k < FIRST_DRIVE_END - 1 else None)
    plan_legend(d)
    d.text((20, 380), 'goal 1 sent to Nav2', font=font(18, True), fill='#333')
    if k >= FIRST_DRIVE_END - 1:
        d.text((20, 410), 'goal square -> tried (x)', font=font(18), fill='#a33')


def s_plan5(d, img, t):
    k = FIRST_DRIVE_END + int(part(t, 0, 0.92) * (len(TRAJ) - 1 - FIRST_DRIVE_END))
    goal = None
    for start, g in GOAL_AT:
        if start <= k:
            goal = g
    draw_plan(d, k, goal=goal if k < len(TRAJ) - 2 else None)
    plan_legend(d)
    n = sum(1 for s, g in GOAL_AT if s <= k)
    d.text((20, 380), f'goals sent: {n}', font=font(18, True), fill='#333')


# ---------------------------------------------------------------- scene 6: slam drift
def build_drift():
    path = []
    k, y = 0, -3.25
    while y <= 3.3:
        xs = (3.25, -3.25) if k % 2 else (-3.25, 3.25)
        path += [(xs[0], y), (xs[1], y)]
        y += 0.5
        k += 1
    step = 0.02
    truth = []
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        n = math.ceil(math.hypot(x1 - x0, y1 - y0) / step)
        truth += [(x0 + (x1 - x0) * j / n, y0 + (y1 - y0) * j / n) for j in range(n)]
    rnd = random.Random(7)
    slip, burst, bdx, bdy, nxt = [], 0, 0, 0, 2.0
    for i in range(len(truth)):
        dist = i * step
        dx, dy = (rnd.random() - 0.5) * 0.012, (rnd.random() - 0.5) * 0.012
        if dist > nxt and burst == 0:
            burst = round(0.3 / step)
            a = rnd.random() * 2 * math.pi
            bdx, bdy = math.cos(a) * 0.55 / burst, math.sin(a) * 0.55 / burst
            nxt = dist + 2.5 + rnd.random() * 2
        if burst > 0:
            dx += bdx
            dy += bdy
            burst -= 1
        slip.append((dx, dy))
    return truth, slip, step


TRUTH, SLIP, DSTEP = build_drift()


def run_drift(every, half):
    every = round(every / DSTEP)
    est, odom = list(TRUTH[0]), [0.0, 0.0]
    hist, ghosts, boxes, err = [tuple(est)], [], [], [0.0]
    trail = [TRUTH[0]]
    for i in range(len(TRUTH) - 1):
        tx, ty = TRUTH[i + 1]
        px0, py0 = TRUTH[i]
        ox, oy = tx - px0 + SLIP[i][0], ty - py0 + SLIP[i][1]
        odom = [odom[0] + ox, odom[1] + oy]
        est = [est[0] + ox, est[1] + oy]
        if (i + 1) % every == 0:
            ex, ey = est[0] - tx, est[1] - ty
            ok = abs(ex) <= half and abs(ey) <= half
            boxes.append((i + 1, est[0], est[1], ok))
            if ok:
                est = [tx, ty]
            else:
                cl = lambda v: max(-half, min(half, v))
                est = [est[0] - cl(ex), est[1] - cl(ey)]
                ghosts.append((i + 1, est[0] - tx, est[1] - ty))
        hist.append(tuple(est))
        err.append(math.hypot(est[0] - tx, est[1] - ty))
        trail.append((TRUTH[0][0] + odom[0], TRUTH[0][1] + odom[1]))
    return dict(hist=hist, ghosts=ghosts, boxes=boxes, err=err, trail=trail, half=half)


DRIFT_A = run_drift(0.5, 0.25)
DRIFT_B = run_drift(0.2, 0.4)


def draw_drift(d, run, k, ox, oy, s, title, sub):
    d.rectangle((ox, oy, ox + 9 * s, oy + 9 * s), fill='#f3f9ef')
    P = lambda x, y: (ox + (x + 4.5) * s, oy + (4.5 - y) * s)
    for idx, ex, ey in run['ghosts']:
        if idx <= k:
            a, b = P(-4 + ex, 4 + ey), P(4 + ex, -4 + ey)
            d.rectangle((a[0], a[1], b[0], b[1]), outline=fade('#e04040', 0.55), width=2)
    a, b = P(-4, 4), P(4, -4)
    d.rectangle((a[0], a[1], b[0], b[1]), outline='#222', width=4)
    tr = run['trail'][:k + 1:8]
    if len(tr) > 1:
        d.line([P(*q) for q in tr], fill='#aaaaaa', width=2)
    for idx, bx, by, ok in run['boxes']:
        age = k - idx
        if 0 <= age < 90:
            p0, p1 = P(bx - run['half'], by + run['half']), P(bx + run['half'], by - run['half'])
            dashed_rect(d, p0[0], p0[1], p1[0], p1[1], fade('#2a2' if ok else '#e04040', 1 - age / 90), 3)
    tp_ = P(*TRUTH[k])
    ep = P(*run['hist'][k])
    d.ellipse((tp_[0] - 7, tp_[1] - 7, tp_[0] + 7, tp_[1] + 7), fill='#222')
    d.ellipse((ep[0] - 7, ep[1] - 7, ep[0] + 7, ep[1] + 7), fill='#f08c00', outline='white')
    d.text((ox, oy - 52), title, font=font(22, True), fill='#222')
    d.text((ox, oy - 26), sub, font=font(17), fill='#555')
    ng = sum(1 for g in run['ghosts'] if g[0] <= k)
    mean = sum(run['err'][:k + 1]) / (k + 1)
    d.text((ox, oy + 9 * s + 8), f'ghost fences: {ng}   mean error: {mean:.2f} m', font=font(18, mono=True), fill='#333')


def drift_legend(d, x, y):
    items = [('#222', 'real fence / real robot'), ('#e04040', 'fence drawn from a wrong pose'),
             ('#aaaaaa', 'odometry (wheels only)'), ('#f08c00', 'where SLAM thinks the robot is')]
    for i, (c, s) in enumerate(items):
        d.rectangle((x, y + i * 30 + 8, x + 22, y + i * 30 + 14), fill=c)
        d.text((x + 30, y + i * 30), s, font=font(17), fill='#333')
    d.text((x, y + 130), 'dashed box = search area at a match', font=font(17), fill='#333')
    d.text((x, y + 156), 'green = found it, red = outside the box', font=font(17), fill='#333')


IMG_BEFORE = Image.open('diagrams/map_before_slam_tuning.png').convert('RGB')
IMG_AFTER = Image.open('diagrams/map_after_slam_tuning.png').convert('RGB')


def paste_fit(img, src, box_, a=1.0):
    x0, y0, x1, y1 = box_
    sc = min((x1 - x0) / src.width, (y1 - y0) / src.height)
    im = src.resize((int(src.width * sc), int(src.height * sc)), Image.NEAREST)
    px_, py_ = x0 + (x1 - x0 - im.width) // 2, y0 + (y1 - y0 - im.height) // 2
    if a < 1:
        im = Image.blend(Image.new('RGB', im.size, 'white'), im, a)
    img.paste(im, (px_, py_))


def s_ghost(d, img, t):
    paste_fit(img, IMG_BEFORE, (340, 80, 940, 600), ease(t * 3))
    if t > 0.4:
        d.text((960, 300), 'copies of the fence,', font=font(22), fill='#d33')
        d.text((960, 330), 'shifted and rotated', font=font(22), fill='#d33')


def s_suspects(d, img, t):
    rows = [('Is the camera filter causing it?', 'same with it off', False),
            ('Is the robot tilting?', 'under 3 degrees', False),
            ('Is the heading wrong?', 'under 2 degrees', False),
            ('Is the position wrong?', 'wheels slip: odometry 1 to 4 m off', True)]
    for i, (q, a, yes) in enumerate(rows):
        al = ease((t * 1.15 - i * 0.22) * 5)
        if al <= 0:
            continue
        y = 140 + i * 105
        d.rounded_rectangle((180, y, 1100, y + 80), 10, fill=fade('#fde2e2' if yes else '#f4f4f4', al), outline=fade('#ddd', al))
        d.text((210, y + 14), q, font=font(26, True), fill=fade('#222', al))
        d.text((210, y + 48), a, font=font(20), fill=fade('#555', al))
        tc(d, 1040, y + 20, 'YES' if yes else 'no', font(30, True), fade('#d33' if yes else '#888', al))


def s_drift1(d, img, t):
    k = int(part(t, 0.05, 1.0) * (len(TRUTH) - 1) * 0.45)
    draw_drift(d, DRIFT_A, k, 300, 120, 52, 'Before', 'match every 0.5 m, search +-0.25 m')
    drift_legend(d, 800, 160)


def s_drift2(d, img, t):
    k = int(part(t, 0.03, 0.97) * (len(TRUTH) - 1))
    draw_drift(d, DRIFT_A, k, 70, 125, 50, 'Before', 'match every 0.5 m, search +-0.25 m')
    draw_drift(d, DRIFT_B, k, 700, 125, 50, 'After', 'match every 0.2 m, search +-0.4 m')


def load_timeline(p):
    rows = []
    for line in open(p):
        m = re.search(r't=\s*([\d.]+).*slam err ([\d.]+) m', line)
        if m and float(m.group(1)) > 0:
            rows.append((float(m.group(1)), float(m.group(2))))
    return sorted(rows)


TL_A = load_timeline('data/drift_timeline.txt')
TL_B = load_timeline('data/drift_timeline_tuned.txt')


def s_chart(d, img, t):
    L, T_, Wc, Hc = 140, 120, 1000, 400
    tmin = min(TL_A[0][0], TL_B[0][0])
    tmax = max(TL_A[-1][0], TL_B[-1][0])
    X = lambda v: L + (v - tmin) / (tmax - tmin) * Wc
    Y = lambda v: T_ + Hc - min(v, 1.0) * Hc
    for v in [0, 0.25, 0.5, 0.75, 1.0]:
        d.line([(L, Y(v)), (L + Wc, Y(v))], fill='#eeeeee', width=1)
        d.text((L - 56, Y(v) - 10), f'{v:.2f}', font=font(17), fill='#666')
    d.line([(L, T_), (L, T_ + Hc), (L + Wc, T_ + Hc)], fill='#999', width=2)
    for v in range(20, int(tmax) + 1, 20):
        tc(d, X(v), T_ + Hc + 8, str(v), font(16), '#666')
    d.text((L + Wc / 2 - 50, T_ + Hc + 32), 'sim time (s)', font=font(18), fill='#555')
    d.text((40, T_ - 40), 'SLAM error (m), measured in the simulator', font=font(20, True), fill='#333')
    show = tmin + (tmax - tmin) * ease(part(t, 0.05, 0.8))
    for rows, c, name, mean, worst, yoff in [(TL_A, '#d9534f', 'before', 0.24, 0.82, 0), (TL_B, '#2a7de1', 'after', 0.09, 0.28, 34)]:
        pts = [(X(a), Y(b)) for a, b in rows if a <= show]
        if len(pts) > 1:
            d.line(pts, fill=c, width=4, joint='curve')
        if t > 0.8:
            d.rectangle((760, 140 + yoff, 790, 146 + yoff), fill=c)
            d.text((800, 130 + yoff), f'{name}: mean {mean:.2f} m, worst {worst:.2f} m', font=font(20, True), fill='#222')


def s_maps(d, img, t):
    paste_fit(img, IMG_BEFORE, (60, 110, 610, 590))
    d.text((260, 76), 'before', font=font(26, True), fill='#d33')
    a = ease(part(t, 0.3, 0.6))
    if a > 0:
        paste_fit(img, IMG_AFTER, (670, 110, 1220, 590), a)
        d.text((880, 76), 'after', font=font(26, True), fill=fade('#2a2', a))


# ---------------------------------------------------------------- scene 7, 8
TERM = ['$ cd src',
        '$ ros2 pkg create roomba_coverage --build-type ament_python \\',
        '      --dependencies rclpy nav_msgs nav2_msgs tf2_ros',
        '# setup.py: entry_points -> coverage_tracker, coverage_planner',
        '$ colcon build --symlink-install --packages-select roomba_coverage',
        '$ source install/local_setup.zsh      # every new terminal',
        '$ ros2 run roomba_coverage coverage_tracker']


def s_term(d, img, t):
    d.rounded_rectangle((80, 110, 1200, 560), 12, fill='#1e1e1e')
    total = sum(len(s) for s in TERM)
    shown = int(part(t, 0.02, 0.9) * total)
    y = 140
    for s in TERM:
        n = max(0, min(len(s), shown))
        shown -= len(s)
        col = '#7fbf7f' if s.startswith('#') else '#e8e8e8'
        d.text((110, y), s[:n], font=font(22, mono=True), fill=col)
        y += 56


def s_steps(d, img, t):
    steps = ['Send one hard-coded goal, print the result',
             'Write BFS on a small grid, no ROS',
             'Plug in the real grid, show the goal in RViz',
             'Add one safety rule at a time, as things break']
    for i, s in enumerate(steps):
        a = ease((t * 1.2 - i * 0.2) * 5)
        if a > 0:
            y = 150 + i * 100
            d.ellipse((180, y, 236, y + 56), fill=fade('#85b', a))
            tc(d, 208, y + 12, str(i + 1), font(28, True), '#ffffff')
            d.text((270, y + 12), s, font=font(28), fill=fade('#222', a))


def s_limits(d, img, t):
    items = [('Slow', 'about 0.12 m/s, lots of turning on the spot'),
             ('Front only', 'the camera checks 56 degrees in front'),
             ('No blade yet', "the team's grass and blade code isn't merged")]
    for i, (a_, b_) in enumerate(items):
        al = ease((t * 1.2 - i * 0.22) * 5)
        if al > 0:
            y = 160 + i * 120
            d.text((200, y), a_, font=font(34, True), fill=fade('#222', al))
            d.text((200, y + 46), b_, font=font(24), fill=fade('#555', al))


def s_end(d, img, t):
    a = ease(t * 3)
    tc(d, W / 2, 230, 'ros2 launch roomba_sensors lawn.launch.py', font(34, mono=True), fade('#222', a))
    tc(d, W / 2, 310, 'coverage:=False   drive with RViz goals instead', font(22, mono=True), fade('#666', a))
    tc(d, W / 2, 345, 'depth_veto:=False   turn the camera check off', font(22, mono=True), fade('#666', a))
    tc(d, W / 2, 440, 'Notes, diagrams and animations: docs/devlog', font(24), fade('#555', a))


# ---------------------------------------------------------------- the script
# (scene title, function, spoken text, caption text or None to reuse the spoken text)
BEATS = [
    ('', s_title, 'This video walks through what changed in the robot mower, how each part works, and how you would build it yourself.', None),
    ('Overview', s_pipeline, 'The robot senses with a lidar, a depth camera, and its wheels. SLAM works out where it is. A new planner picks where to mow next, and Nav 2 drives there.',
     'The robot senses with a lidar, a depth camera, and its wheels. SLAM works out where it is. A new planner picks where to mow next, and Nav2 drives there.'),
    ('1. Phantom walls', s_side1, 'The first problem is phantom walls. The lidar only sees one flat slice, about a quarter of a meter above the grass.', None),
    ('1. Phantom walls', s_side2, "Where the lawn rises, that slice runs into the grass about two meters ahead. SLAM can't tell grass from a wall, so it draws a wall there.", None),
    ('1. Phantom walls', s_side3, 'The camera sits higher, and looks over the bump. We keep only camera points between 0.18 and 1 meter above the lidar. The grass gets thrown away, and the fence is kept.', None),
    ('2. The depth veto (scan_filter.py)', s_top1, 'Seen from above, the lidar fires 3000 beams all the way around. The camera only covers the 56 degrees in front.', None),
    ('2. The depth veto (scan_filter.py)', s_top2, 'For each beam the camera can see, we compare the two. If the camera also sees something tall at about the same distance, the beam is kept. If not, the lidar hit the ground, and the beam is dropped.', None),
    ('2. The depth veto (scan_filter.py)', s_top3, "The ground hit in front is gone. The one behind the robot stays, because the camera can't see back there. When we're not sure, we keep the beam.", None),
    ('3. Nav2 fixes (nav2_params.yaml)', s_odom, 'Nav 2 was reading odometry from a topic called odom, but nothing publishes it. The real topic is odometry filtered, so all three settings now point there.',
     'Nav2 was reading odometry from /odom, but nothing publishes it. The real topic is /odometry/filtered, so all three settings now point there.'),
    ('3. Nav2 fixes (nav2_params.yaml)', s_inf, "We also added the camera to both costmaps. The key setting is inf is valid, false. In the camera scan, infinity means the camera wasn't looking that way. If Nav 2 read it as empty space, it would erase every obstacle behind the robot.",
     "We also added the camera to both costmaps. The key setting is inf_is_valid: False. In the camera scan, inf means the camera wasn't looking that way. If Nav2 read it as empty space, it would erase every obstacle behind the robot."),
    ('3. Nav2 fixes (nav2_params.yaml)', s_turn, 'Last, turning is capped at one radian per second, down from 1.9, because fast spins made SLAM lose track.', None),
    ('4. Coverage tracker (coverage_tracker.py)', s_track1, 'The coverage tracker splits the lawn into squares, a quarter meter wide.', None),
    ('4. Coverage tracker (coverage_tracker.py)', s_track2, 'Ten times a second, it asks where the robot is, and marks every square within twenty centimeters as mowed.', None),
    ('4. Coverage tracker (coverage_tracker.py)', s_track3, 'Once a second, it publishes the grid. White is grass, green is mowed, and dark is a wall.', None),
    ('5. Coverage planner (coverage_planner.py)', s_plan1, "The planner decides where to go next. It runs a breadth first search from the robot's square. It checks every square one step away, then two steps, then three.", None),
    ('5. Coverage planner (coverage_planner.py)', s_plan2, 'It only spreads through squares the robot can drive on, so it goes around the tree. The first unmowed square it reaches is the closest one by driving distance.', None),
    ('5. Coverage planner (coverage_planner.py)', s_plan3, 'Then it stretches the goal along the row, as long as the next square is still unmowed, up to three meters. That is what makes stripes.', None),
    ('5. Coverage planner (coverage_planner.py)', s_plan4, 'It sends the goal to Nav 2 and waits. When Nav 2 answers, the goal square is marked as tried, so the robot never gets stuck on the same spot.',
     'It sends the goal to Nav2 and waits. When Nav2 answers, the goal square is marked as tried, so the robot never gets stuck on the same spot.'),
    ('5. Coverage planner (coverage_planner.py)', s_plan5, 'Repeat that, and the lawn fills in, stripe by stripe. Squares right next to walls are skipped, because a goal there would push the robot into the wall.', None),
    ('6. Fixing SLAM drift (my_slam.yaml)', s_ghost, 'Testing turned up one more problem. The SLAM map grew extra copies of the fence.', None),
    ('6. Fixing SLAM drift (my_slam.yaml)', s_suspects, "We tested each suspect. The camera filter wasn't the cause. The robot barely tilts. The heading was fine. But the wheels slip on grass, so odometry drifts by meters.", None),
    ('6. Fixing SLAM drift (my_slam.yaml)', s_drift1, 'SLAM only matched a scan every half meter, and only searched a quarter meter around its guess. When the wheels slipped more than that, the right answer was outside the box, and the scan was drawn in the wrong place.', None),
    ('6. Fixing SLAM drift (my_slam.yaml)', s_drift2, 'So now we match every twenty centimeters, and search forty centimeters around the guess. Same drive, same slip, and no ghost fences.', None),
    ('6. Fixing SLAM drift (my_slam.yaml)', s_chart, 'Measured in the simulator, the average error dropped from 24 to 9 centimeters, and the worst from 82 to 28.', None),
    ('6. Fixing SLAM drift (my_slam.yaml)', s_maps, 'Here is the map before, and after. One clean fence.', None),
    ('7. Doing it yourself', s_term, 'To add nodes like these, make a package with ross 2 package create, add each node to setup dot pie, build with colcon, and source the workspace in every new terminal.',
     'To add nodes like these, make a package with ros2 pkg create, add each node to setup.py, build with colcon, and source the workspace in every new terminal.'),
    ('7. Doing it yourself', s_steps, 'Build each node in small steps. Get one thing working, check it in R viz, then add the next rule.',
     'Build each node in small steps. Get one thing working, check it in RViz, then add the next rule.'),
    ("What's left", s_limits, "Still to do: the robot is slow, about twelve centimeters per second. The camera only checks the front. And the team's blade code isn't merged yet.", None),
    ('', s_end, 'Everything starts with one command. Thanks for watching.', None),
]


def duration(path):
    out = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0', path],
                         capture_output=True, text=True).stdout
    return float(out.strip())


def make_audio(beats, build, prefix):
    # one clip per line, named by its text, so only changed lines get re-recorded
    files, durs = [], []
    for _, _, speech, _ in beats:
        key = hashlib.md5(f'{VOICE}{RATE}{speech}'.encode()).hexdigest()[:10]
        p = os.path.join(build, f'{prefix}_{key}.aiff')
        if not os.path.exists(p):
            subprocess.run(['say', '-v', VOICE, '-r', RATE, '-o', p, speech], check=True)
        files.append(p)
        durs.append(duration(p) + GAP)
    return files, durs


def frame(beat, t, progress):
    title, fn, speech, cap = beat
    img = Image.new('RGB', (W, H), 'white')
    d = ImageDraw.Draw(img)
    if title:
        d.text((40, 20), title, font=font(24, True), fill='#333')
        d.line([(40, 58), (W - 40, 58)], fill='#e5e5e5', width=2)
    fn(d, img, t)
    d.rectangle((0, 624, W, H), fill='#f2f2f2')
    lines = wrap(d, cap or speech, font(23), W - 120)
    y = 624 + (92 - 29 * len(lines)) / 2
    for ln in lines:
        tc(d, W / 2, y, ln, font(23), '#222')
        y += 29
    d.rectangle((0, H - 4, int(W * progress), H), fill='#4a9')
    return img


def render(beats, out, build, stills=False):
    prefix = os.path.splitext(os.path.basename(out))[0]
    files, durs = make_audio(beats, build, prefix)
    total = sum(durs)
    print(f'{out}: {len(beats)} lines, {total:.0f} s')
    if stills:
        sdir = os.path.join(build, f'stills_{prefix}')
        os.makedirs(sdir, exist_ok=True)
        for i, b in enumerate(beats):
            frame(b, 0.95, 0.5).save(os.path.join(sdir, f'beat{i:02d}.png'))
        return
    # one audio track: each line padded to its slot
    inputs, filt = [], []
    for i, (f, dd) in enumerate(zip(files, durs)):
        inputs += ['-i', f]
        filt.append(f'[{i}:a]aresample=44100,apad=whole_dur={dd:.3f}[a{i}]')
    filt.append(''.join(f'[a{i}]' for i in range(len(durs))) + f'concat=n={len(durs)}:v=0:a=1[out]')
    audio = os.path.join(build, f'{prefix}_narration.m4a')
    subprocess.run(['ffmpeg', '-y', '-v', 'error', *inputs, '-filter_complex', ';'.join(filt), '-map', '[out]',
                    '-c:a', 'aac', '-b:a', '128k', audio], check=True)
    ff = subprocess.Popen(['ffmpeg', '-y', '-v', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}',
                           '-r', str(FPS), '-i', '-', '-i', audio, '-c:v', 'libx264', '-preset', 'medium',
                           '-crf', '22', '-pix_fmt', 'yuv420p', '-c:a', 'copy', '-shortest', '-movflags', '+faststart', out],
                          stdin=subprocess.PIPE)
    done = 0.0
    for i, (b, dd) in enumerate(zip(beats, durs)):
        n = int(round(dd * FPS))
        for f in range(n):
            ff.stdin.write(frame(b, f / max(1, n - 1), (done + f / FPS) / total).tobytes())
        done += n / FPS
        print(f'  line {i + 1}/{len(beats)}', flush=True)
    ff.stdin.close()
    ff.wait()
    print('wrote', out)


if __name__ == '__main__':
    render(BEATS, 'video/lecture.mp4', BUILD, STILLS)
