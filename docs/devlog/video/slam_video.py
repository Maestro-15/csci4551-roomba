# makes video/slam_fix.mp4: why the SLAM map grew ghost fences, and the fix
# run from docs/devlog:  python3 video/slam_video.py BUILD_DIR [--stills]
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(__file__))
from make_video import (BUILD, DSTEP, SLIP, STILLS, W, arrow, box, dashed, dashed_rect, ease, fade,  # noqa: E402
                        font, part, render, s_chart, s_drift2, s_ghost, s_maps, s_turn, tc)


# ---------------------------------------------------------------- a small room for scan matching
# walls in metres, room 6 x 4 with a box in it
WALLS = [((-3, -2), (3, -2)), ((3, -2), (3, 2)), ((3, 2), (-3, 2)), ((-3, 2), (-3, -2)),
         ((0.8, 0.3), (1.6, 0.3)), ((1.6, 0.3), (1.6, 1.0)), ((1.6, 1.0), (0.8, 1.0)), ((0.8, 1.0), (0.8, 0.3))]
TRUE = (-0.6, -0.3)
RX, RY, RS = 250, 340, 110  # room drawn with origin here, 110 px per metre


def rp(x, y):
    return (RX + 300 + x * RS, RY - y * RS)


def ray(px_, py_, a):
    best = math.inf
    dx, dy = math.cos(a), math.sin(a)
    for (x0, y0), (x1, y1) in WALLS:
        ex, ey = x1 - x0, y1 - y0
        den = dx * ey - dy * ex
        if abs(den) < 1e-9:
            continue
        t = ((x0 - px_) * ey - (y0 - py_) * ex) / den
        u = ((x0 - px_) * dy - (y0 - py_) * dx) / den
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


# the scan, as offsets from the robot (that's all a lidar knows)
SCAN = []
for k in range(120):
    a = 2 * math.pi * k / 120
    r = ray(TRUE[0], TRUE[1], a)
    SCAN.append((r * math.cos(a), r * math.sin(a)))


def seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    px_, py_ = p
    ex, ey = bx - ax, by - ay
    t = max(0, min(1, ((px_ - ax) * ex + (py_ - ay) * ey) / (ex * ex + ey * ey)))
    return math.hypot(px_ - ax - t * ex, py_ - ay - t * ey)


def score(pose):
    # how well the scan lines up: 1.0 when every point sits exactly on a wall
    total = 0.0
    for sx, sy in SCAN:
        p = (pose[0] + sx, pose[1] + sy)
        dist = min(seg_dist(p, a, b) for a, b in WALLS)
        total += math.exp(-(dist / 0.05) ** 2)
    return total / len(SCAN)


def candidates(guess, half, step=0.05):
    n = int(round(half / step))
    return [(guess[0] + i * step, guess[1] + j * step) for j in range(-n, n + 1) for i in range(-n, n + 1)]


def search(guess, half):
    best, best_s, hist = None, -1, []
    for c in candidates(guess, half):
        s = score(c)
        if s > best_s:
            best, best_s = c, s
        hist.append((c, s, best, best_s))
    return hist


GUESS_OK = (TRUE[0] + 0.15, TRUE[1] - 0.10)
GUESS_BAD = (TRUE[0] + 0.38, TRUE[1] - 0.10)
HIST_OK = search(GUESS_OK, 0.25)
HIST_BAD = search(GUESS_BAD, 0.25)
HIST_BIG = search(GUESS_BAD, 0.40)


def draw_room(d, ghost=None):
    for a, b in WALLS:
        d.line([rp(*a), rp(*b)], fill='#222', width=5)
    if ghost:
        gx, gy = ghost
        for a, b in WALLS:
            d.line([rp(a[0] + gx, a[1] + gy), rp(b[0] + gx, b[1] + gy)], fill=fade('#e04040', 0.7), width=3)


def draw_scan(d, pose, color, r=4):
    for sx, sy in SCAN:
        x, y = rp(pose[0] + sx, pose[1] + sy)
        d.ellipse((x - r, y - r, x + r, y + r), fill=color)


def robot_at(d, pose, color='#333', label=None, where=(16, 8)):
    x, y = rp(*pose)
    d.rounded_rectangle((x - 11, y - 11, x + 11, y + 11), 4, fill=color)
    if label:
        d.text((x + where[0], y + where[1]), label, font=font(18, True), fill=color)


def match_panel(d, hist, guess, half, t, title):
    k = min(len(hist) - 1, int(part(t, 0.1, 0.8) * len(hist)))
    cur, s, best, best_s = hist[k]
    done = t > 0.82
    draw_room(d)
    p0, p1 = rp(guess[0] - half, guess[1] + half), rp(guess[0] + half, guess[1] - half)
    dashed_rect(d, p0[0], p0[1], p1[0], p1[1], '#2a6fdb', 3)
    robot_at(d, TRUE, '#222', 'real', (-70, 14))
    robot_at(d, guess, '#999', 'odometry guess', (18, -34))
    if not done:
        draw_scan(d, cur, '#f08c00')
        cx, cy = rp(*cur)
        d.ellipse((cx - 5, cy - 5, cx + 5, cy + 5), fill='#f08c00')
    else:
        ok = math.hypot(best[0] - TRUE[0], best[1] - TRUE[1]) < 0.04
        draw_scan(d, best, '#2a2' if ok else '#e04040')
        robot_at(d, best, '#2a2' if ok else '#e04040', 'match', (18, 14))
    d.text((40, 90), title, font=font(24, True), fill='#333')
    d.text((40, 140), 'trying spot', font=font(19), fill='#555')
    d.text((40, 166), f'{k + 1} of {len(hist)}', font=font(22, True, mono=True), fill='#333')
    d.text((40, 210), 'fit now', font=font(19), fill='#555')
    d.rectangle((40, 238, 40 + 160 * s, 256), fill='#f08c00')
    d.rectangle((40, 238, 200, 256), outline='#999')
    d.text((40, 270), 'best so far', font=font(19), fill='#555')
    d.rectangle((40, 298, 40 + 160 * best_s, 316), fill='#2a2')
    d.rectangle((40, 298, 200, 316), outline='#999')


def s_title(d, img, t):
    a = ease(t * 3)
    tc(d, W / 2, 220, 'Fixing SLAM drift', font(54, True), fade('#222', a))
    tc(d, W / 2, 295, 'why the map grew ghost fences, and how we proved the fix', font(30), fade('#555', a))
    tc(d, W / 2, 360, 'my_slam.yaml', font(22, mono=True), fade('#888', a))


def s_sources(d, img, t):
    box(d, 120, 140, 440, 110, 'Odometry', 'counts wheel turns: "I moved 0.5 m"', '#eeeeee', '#888', ease(t * 3))
    if t > 0.35:
        a = ease(part(t, 0.35, 0.55))
        box(d, 720, 140, 440, 110, 'Scan matching', 'lines the lidar scan up with the map', '#e3f5e1', '#4a4', a)
        arrow(d, (560, 195), (720, 195), fade('#444', a), 3)
        d.text((585, 160), 'a guess', font=font(18), fill=fade('#555', a))
    if t > 0.6:
        a = ease(part(t, 0.6, 0.8))
        box(d, 720, 330, 440, 100, 'Pose in the map', 'where the scan gets drawn', '#fff4d6', '#c90', a)
        arrow(d, (940, 250), (940, 330), fade('#444', a), 3)
        d.text((950, 275), 'the correction', font=font(18), fill=fade('#555', a))


def s_match(d, img, t):
    match_panel(d, HIST_OK, GUESS_OK, 0.25, t, 'Scan matching')


def s_slip(d, img, t):
    x0, y0 = 160, 380
    n = int(ease(t) * 400)
    tx = [(x0 + i * 2.4, y0) for i in range(n + 1)]
    ox = [(x0 + i * 2.4 * 0.93, y0 - (i / 400) ** 2 * 150) for i in range(n + 1)]
    if len(tx) > 1:
        d.line(tx, fill='#222', width=4)
        d.line(ox, fill='#999', width=4)
    d.rounded_rectangle((tx[-1][0] - 12, y0 - 12, tx[-1][0] + 12, y0 + 12), 4, fill='#222')
    d.rounded_rectangle((ox[-1][0] - 12, ox[-1][1] - 12, ox[-1][0] + 12, ox[-1][1] + 12), 4, fill='#999')
    d.text((tx[-1][0] - 40, y0 + 22), 'real', font=font(20, True), fill='#222')
    d.text((ox[-1][0] - 60, ox[-1][1] - 40), 'odometry', font=font(20, True), fill='#888')
    d.text((160, 120), 'wheels spin on grass or slide sideways', font=font(26), fill='#333')
    d.text((160, 160), 'odometry has no way to know', font=font(26), fill='#333')


def load_odom(p):
    rows = []
    for line in open(p):
        m = re.search(r't=\s*([\d.]+).*odom err ([\d.]+) m', line)
        if m and float(m.group(1)) > 0:
            rows.append((float(m.group(1)), float(m.group(2))))
    return sorted(rows)


ODOM_A = load_odom('data/drift_timeline.txt')
ODOM_B = load_odom('data/drift_timeline_tuned.txt')


def s_odom_err(d, img, t):
    L, T_, Wc, Hc = 160, 110, 960, 400
    tmin, tmax = 20, 155
    X = lambda v: L + (v - tmin) / (tmax - tmin) * Wc
    Y = lambda v: T_ + Hc - v / 6 * Hc
    for v in range(0, 7):
        d.line([(L, Y(v)), (L + Wc, Y(v))], fill='#eeeeee')
        d.text((L - 40, Y(v) - 10), f'{v} m', font=font(17), fill='#666')
    d.line([(L, T_), (L, T_ + Hc), (L + Wc, T_ + Hc)], fill='#999', width=2)
    for v in range(20, 156, 20):
        tc(d, X(v), T_ + Hc + 8, str(v), font(16), '#666')
    d.text((L + Wc / 2 - 50, T_ + Hc + 30), 'sim time (s)', font=font(18), fill='#555')
    d.text((L, T_ - 36), 'odometry error vs Gazebo truth, two real runs', font=font(20, True), fill='#333')
    show = tmin + (tmax - tmin) * ease(part(t, 0.05, 0.8))
    for rows, c in ((ODOM_A, '#999'), (ODOM_B, '#666')):
        pts = [(X(a), Y(b)) for a, b in rows if a <= show]
        if len(pts) > 1:
            d.line(pts, fill=c, width=4)


def s_box_ok(d, img, t):
    match_panel(d, HIST_OK, GUESS_OK, 0.25, t, 'Real spot inside the box')


def s_box_bad(d, img, t):
    match_panel(d, HIST_BAD, GUESS_BAD, 0.25, t, 'Real spot outside the box')
    if t > 0.85:
        best = HIST_BAD[-1][2]
        draw_room(d, ghost=(best[0] - TRUE[0], best[1] - TRUE[1]))
        d.text((40, 360), 'scan drawn here:', font=font(19), fill='#e04040')
        d.text((40, 386), 'a ghost wall', font=font(22, True), fill='#e04040')


def slip_bars(d, every_m, half, t, title):
    every = round(every_m / DSTEP)
    total_m = 12.0
    n = round(total_m / DSTEP)
    bars = []
    for s in range(0, n, every):
        ex = sum(SLIP[i][0] for i in range(s, min(n, s + every)))
        ey = sum(SLIP[i][1] for i in range(s, min(n, s + every)))
        bars.append(max(abs(ex), abs(ey)))
    L, base, Wc = 120, 470, 1040
    sc = 600
    d.text((L, 90), title, font=font(24, True), fill='#333')
    d.text((L, 124), 'each bar = wheel slip that built up since the last match', font=font(19), fill='#555')
    d.line([(L, base), (L + Wc, base)], fill='#999', width=2)
    show = int(len(bars) * ease(part(t, 0.05, 0.8)))
    bw = Wc / len(bars)
    over = 0
    for i, b in enumerate(bars[:show]):
        bad = b > half
        over += bad
        x = L + i * bw
        d.rectangle((x + 1, base - b * sc, x + bw - 1, base), fill='#e04040' if bad else '#7aa3e8')
    dashed(d, (L, base - half * sc), (L + Wc, base - half * sc), '#2a2', 3)
    d.text((L + Wc - 230, base - half * sc - 30), f'search box: +-{half} m', font=font(19, True), fill='#2a2')
    for m in range(0, 13, 2):
        x = L + m / total_m * Wc
        d.text((x - 10, base + 8), f'{m} m', font=font(16), fill='#777')
    d.text((L, base + 40), f'matches: {show}   slipped past the box: {over}', font=font(22, True, mono=True), fill='#333')


def s_interval(d, img, t):
    slip_bars(d, 0.5, 0.25, t, 'Before: match every 0.5 m')


def s_often(d, img, t):
    slip_bars(d, 0.2, 0.25, t, 'Part 1: match every 0.2 m')


def s_bigger(d, img, t):
    if t < 0.45:
        slip_bars(d, 0.2, 0.25, 1, 'Part 2: bigger search box')
    else:
        slip_bars(d, 0.2, 0.4, 1, 'Part 2: bigger search box')


def s_bigger_match(d, img, t):
    match_panel(d, HIST_BIG, GUESS_BAD, 0.40, t, 'Same slip, box +-0.4 m')


def s_yaml(d, img, t):
    rows = [('minimum_travel_distance', '0.5', '0.2', 'match after this much driving (m)'),
            ('minimum_travel_heading', '0.5', '0.2', 'or this much turning (rad)'),
            ('correlation_search_space_dimension', '0.5', '0.8', 'search box width (m), so +-0.4')]
    d.rounded_rectangle((60, 120, W - 60, 470), 10, fill='#1e1e1e')
    for i, (k, a, b, note) in enumerate(rows):
        al = ease((t * 1.2 - i * 0.2) * 5)
        y = 160 + i * 100
        d.text((90, y), k + ':', font=font(26, mono=True), fill=fade('#d8d8d8', al, '#1e1e1e'))
        d.text((720, y), a, font=font(26, mono=True), fill=fade('#e08080', al, '#1e1e1e'))
        d.text((790, y), '->', font=font(26, mono=True), fill=fade('#888', al, '#1e1e1e'))
        d.text((860, y), b, font=font(26, True, mono=True), fill=fade('#9fe39f', al, '#1e1e1e'))
        d.text((90, y + 40), note, font=font(19), fill=fade('#aaa', al, '#1e1e1e'))


def s_measure(d, img, t):
    box(d, 80, 160, 330, 100, 'Gazebo', 'true pose, stamped t = 118.6 s', '#eeeeee', '#888', ease(t * 3))
    if t > 0.25:
        a = ease(part(t, 0.25, 0.45))
        box(d, 475, 160, 330, 100, 'TF lookup', 'map -> base_link at t = 118.6 s', '#fff4d6', '#c90', a)
        arrow(d, (410, 210), (475, 210), fade('#444', a), 3)
    if t > 0.5:
        a = ease(part(t, 0.5, 0.7))
        box(d, 870, 160, 330, 100, 'Error', 'distance between the two', '#e3f5e1', '#4a4', a)
        arrow(d, (805, 210), (870, 210), fade('#444', a), 3)
    if t > 0.7:
        d.text((80, 330), 'every 2 s, about 70 samples per run, same for odometry (odom -> base_link)', font=font(22), fill='#444')


def s_timing(d, img, t):
    cx, cy = 640, 360
    th1 = math.radians(30)
    th2 = th1 + math.radians(9) * (1 - ease(part(t, 0.6, 0.85)))
    for th, c, lab in ((th1, '#222', 'truth, read at 12:00:00.00'), (th2, '#f08c00', 'TF "now", read 0.15 s later')):
        x1, y1 = cx + 260 * math.cos(th), cy - 260 * math.sin(th)
        arrow(d, (cx, cy), (x1, y1), c, 6, 20)
    d.rounded_rectangle((cx - 22, cy - 22, cx + 22, cy + 22), 6, fill='#333')
    if t < 0.6:
        d.text((120, 120), 'robot turning at 1 rad/s', font=font(26, True), fill='#333')
        d.text((120, 160), 'read 0.15 s apart = 9 degrees of fake error', font=font(24), fill='#f08c00')
    else:
        d.text((120, 120), 'look both up at the same timestamp', font=font(26, True), fill='#333')
        d.text((120, 160), 'real heading error: under 2 degrees', font=font(24), fill='#2a2')


def s_cost(d, img, t):
    items = [('More CPU', 'scan matching runs about 2.5 times as often'),
             ('More scans in the graph', 'SLAM stores and optimises more poses'),
             ('Still fine here', 'the simulator ran at 0.97 of real time on this Mac')]
    for i, (a_, b_) in enumerate(items):
        al = ease((t * 1.2 - i * 0.22) * 5)
        y = 150 + i * 120
        d.text((200, y), a_, font=font(34, True), fill=fade('#222', al))
        d.text((200, y + 46), b_, font=font(24), fill=fade('#555', al))


def s_lesson(d, img, t):
    steps = ['List the suspects', 'Measure each one against ground truth', 'Change one thing', 'Measure again']
    for i, s in enumerate(steps):
        a = ease((t * 1.2 - i * 0.2) * 5)
        if a > 0:
            y = 160 + i * 100
            d.ellipse((240, y, 296, y + 56), fill=fade('#c90', a))
            tc(d, 268, y + 12, str(i + 1), font(28, True), '#ffffff')
            d.text((330, y + 12), s, font=font(30), fill=fade('#222', a))


BEATS = [
    ('', s_title, 'This video explains why our SLAM map grew ghost copies of the fence, how we fixed it, and how we proved the fix worked.', None),
    ('The symptom', s_ghost, 'Here is the problem. After a few minutes of mowing, the map had extra copies of the fence, shifted and rotated.', None),
    ('How SLAM knows where it is', s_sources, 'SLAM combines two things. Odometry counts wheel turns, and makes a guess at how far the robot moved. Scan matching then lines the lidar scan up with the map, to correct that guess.', None),
    ('Scan matching', s_match, 'Scan matching tries the scan at many spots near the guess. For each spot, it checks how many points land on a wall. The spot with the best fit wins, and the robot snaps there.', None),
    ('Wheel slip', s_slip, "On grass, the wheels slip. They spin without moving the robot as far, or the robot slides sideways. Odometry can't tell, so its guess drifts away from the truth.", None),
    ('Wheel slip', s_odom_err, 'In our runs, odometry was off by one to four meters after about two minutes. SLAM has to correct all of that.', None),
    ('The search box', s_box_ok, 'But slam toolbox only searches a small box around the guess, plus or minus a quarter meter. When the real spot is inside the box, the match finds it.', None),
    ('The search box', s_box_bad, "When the wheels slipped more than that, the real spot is outside the box. The best fit inside the box is wrong. The scan gets drawn in the wrong place, and that's a ghost wall.", None),
    ('How often it matched', s_interval, 'It also only matched every half meter of driving. Each bar here is the slip that built up between two matches, from the same slip model as the animation. Red bars went past the box.', None),
    ('The fix', s_often, 'The fix has two parts. First, match more often: every 0.2 meters, and every 0.2 radians of turning. Less slip builds up between matches, so the bars get shorter. But a few still go past the box.', None),
    ('The fix', s_bigger, 'Second, search a bigger box: plus or minus 0.4 meters. Now the bars that are left fit under the line.', None),
    ('The fix', s_bigger_match, 'Here is the same bad guess from before, with the bigger box. The real spot is inside now, so the match finds it.', None),
    ('The fix', s_yaml, 'In the config file, that is three numbers. Minimum travel distance and heading go from 0.5 to 0.2. The search space goes from 0.5 to 0.8.', None),
    ('Same drive, both ways', s_drift2, 'Here is the same drive with the same slip, under both settings. The old settings leave ghost fences. The new ones keep the map clean.', None),
    ('Turning', s_turn, 'We also capped turning at one radian per second. A fast spin swings the whole scan between matches, which makes matching harder.', None),
    ('Proving it', s_measure, 'To prove the fix, we needed the truth. Gazebo knows exactly where the robot is. Every two seconds, we read Gazebo\'s pose and its timestamp, and asked TF where SLAM thought the robot was at that same moment.', None),
    ('Proving it', s_timing, 'The timestamp matters. Our first try read both values "now", a fraction of a second apart, while the robot turned. That showed fake errors up to 18 degrees. Matching the timestamps showed the real heading error was under 2 degrees.', None),
    ('Results', s_chart, 'Here are the measured results. Average SLAM error dropped from 24 centimeters to 9, and the worst from 82 to 28, even though odometry was worse in the second run.', None),
    ('Results', s_maps, 'And here is the map, before and after. One clean fence.', None),
    ('The cost', s_cost, 'The cost is more work: scans are matched about two and a half times as often. On this Mac, the simulator still ran close to real time.', None),
    ('The lesson', s_lesson, 'The lesson: list the suspects, measure each one against ground truth, change one thing, and measure again.', None),
]

if __name__ == '__main__':
    render(BEATS, 'video/slam_fix.mp4', BUILD, STILLS)
