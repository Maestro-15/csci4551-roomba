# makes video/bfs.mp4: how breadth-first search picks the next place to mow
# run from docs/devlog:  python3 video/bfs_video.py BUILD_DIR [--stills]
import math
import os
import sys
from collections import deque

sys.path.insert(0, os.path.dirname(__file__))
from make_video import (BUILD, STILLS, W, arrow, dashed, ease, fade, font, part, render,  # noqa: E402
                        s_plan3, tc)


# ---------------------------------------------------------------- grid helpers
class Grid:
    def __init__(self, cols, rows, cell, x0, y0, walls=(), mowed=(), unmowed=None):
        self.cols, self.rows, self.cell, self.x0, self.y0 = cols, rows, cell, x0, y0
        self.walls = set(walls)
        if unmowed is not None:
            self.mowed = {(r, c) for r in range(rows) for c in range(cols)} - set(unmowed) - self.walls
        else:
            self.mowed = set(mowed)

    def px(self, r, c):
        # row 0 at the top here, easier to read
        return (self.x0 + c * self.cell, self.y0 + r * self.cell)

    def center(self, r, c):
        x, y = self.px(r, c)
        return (x + self.cell / 2, y + self.cell / 2)

    def inside(self, r, c):
        return 0 <= r < self.rows and 0 <= c < self.cols

    def drivable(self, r, c):
        return self.inside(r, c) and (r, c) not in self.walls

    def bfs(self, start, order=((0, 1), (0, -1), (1, 0), (-1, 0)), stop_at_unmowed=True):
        dist = {start: 0}
        q = deque([start])
        trace, found = [], None
        while q:
            cur = q.popleft()
            added = []
            if stop_at_unmowed and cur != start and cur not in self.mowed:
                found = cur
                trace.append((cur, added, list(q), dict(dist)))
                break
            for dr, dc in order:
                n = (cur[0] + dr, cur[1] + dc)
                if n not in dist and self.drivable(*n):
                    dist[n] = dist[cur] + 1
                    q.append(n)
                    added.append(n)
            trace.append((cur, added, list(q), dict(dist)))
        return dist, found, trace

    def draw(self, d, rings=None, upto=None, highlight=(), robot=None, labels=True, colors=None, mowed_color='#7ccf6a'):
        for r in range(self.rows):
            for c in range(self.cols):
                x, y = self.px(r, c)
                if (r, c) in self.walls:
                    fill = '#5b4a3a'
                elif (r, c) in self.mowed:
                    fill = mowed_color
                else:
                    fill = '#ffffff'
                if rings and (r, c) in rings and (upto is None or rings[(r, c)] <= upto) and (r, c) not in self.walls:
                    fill = '#9fb6e8' if (r, c) in self.mowed else '#c9bdf0'
                if colors and (r, c) in colors:
                    fill = colors[(r, c)]
                d.rectangle((x, y, x + self.cell, y + self.cell), fill=fill, outline='#d0d0d0')
                if labels and rings and (r, c) in rings and (upto is None or rings[(r, c)] <= upto) and (r, c) not in self.walls:
                    tc(d, x + self.cell / 2, y + self.cell / 2 - self.cell * 0.22, str(rings[(r, c)]),
                       font(max(12, int(self.cell * 0.38)), True), '#333')
        for (r, c), col in highlight:
            x, y = self.px(r, c)
            d.rectangle((x + 2, y + 2, x + self.cell - 2, y + self.cell - 2), outline=col, width=4)
        if robot:
            cx, cy = self.center(*robot)
            s = self.cell * 0.32
            d.rounded_rectangle((cx - s, cy - s, cx + s, cy + s), 5, fill='#333')


def path_to(dist, goal, grid):
    # walk back down the step numbers from the goal to the robot
    path = [goal]
    cur = goal
    while dist[cur] > 0:
        for dr, dc in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            n = (cur[0] + dr, cur[1] + dc)
            if dist.get(n) == dist[cur] - 1:
                cur = n
                break
        path.append(cur)
    return path[::-1]


def draw_path(d, grid, path, color, upto=1.0, width=5):
    pts = [grid.center(*p) for p in path]
    n = max(1, int(len(pts) * upto))
    if n > 1:
        d.line(pts[:n], fill=color, width=width, joint='curve')


# ---------------------------------------------------------------- scenario: wall between robot and grass
WALL = {(r, 8) for r in range(2, 12)}
UNMOWED = {(r, c) for r in range(12) for c in range(9, 18)} | {(1, 3), (1, 4)}
GA = Grid(18, 12, 36, 316, 100, WALL, unmowed=UNMOWED)
ROBOT_A = (6, 6)
SQ_A, SQ_B = (6, 9), (1, 4)
DIST_A, FOUND_A, _ = GA.bfs(ROBOT_A, stop_at_unmowed=False)
PATH_A = path_to(DIST_A, SQ_A, GA)
PATH_B = path_to(DIST_A, SQ_B, GA)


def label_sq(d, grid, sq, text, color):
    x, y = grid.px(*sq)
    d.rectangle((x + 2, y + 2, x + grid.cell - 2, y + grid.cell - 2), outline=color, width=4)
    tc(d, x + grid.cell / 2, y + 6, text, font(20, True), color)


def side_legend(d, items, x=30, y=110):
    for i, (col, s) in enumerate(items):
        d.rectangle((x, y + i * 36, x + 22, y + 22 + i * 36), fill=col, outline='#999')
        d.text((x + 32, y + i * 36), s, font=font(19), fill='#333')


LEG_A = [('#ffffff', 'not mowed'), ('#7ccf6a', 'mowed'), ('#5b4a3a', 'wall')]


def s_title(d, img, t):
    a = ease(t * 3)
    tc(d, W / 2, 220, 'Breadth-first search', font(54, True), fade('#222', a))
    tc(d, W / 2, 295, 'how the mower picks where to go next', font(30), fade('#555', a))
    tc(d, W / 2, 360, 'coverage_planner.py, nearest_unmowed()', font(22, mono=True), fade('#888', a))


def s_problem(d, img, t):
    GA.draw(d, robot=ROBOT_A)
    side_legend(d, LEG_A)
    if t > 0.45:
        label_sq(d, GA, SQ_A, 'A', '#d33')
        label_sq(d, GA, SQ_B, 'B', '#2a6fdb')


def s_straight(d, img, t):
    GA.draw(d, robot=ROBOT_A)
    side_legend(d, LEG_A)
    label_sq(d, GA, SQ_A, 'A', '#d33')
    label_sq(d, GA, SQ_B, 'B', '#2a6fdb')
    a, b = GA.center(*ROBOT_A), GA.center(*SQ_A)
    dashed(d, a, b, '#d33', 4)
    d.text((30, 260), 'straight line to A: 3', font=font(21, True), fill='#d33')
    if t > 0.35:
        wx, wy = GA.center(6, 8)
        d.line([(wx - 14, wy - 14), (wx + 14, wy + 14)], fill='#d33', width=5)
        d.line([(wx - 14, wy + 14), (wx + 14, wy - 14)], fill='#d33', width=5)
    if t > 0.5:
        draw_path(d, GA, PATH_A, '#d33', part(t, 0.5, 0.9))
        d.text((30, 292), f'driving to A: {DIST_A[SQ_A]} steps', font=font(21, True), fill='#d33')


def s_driving(d, img, t):
    GA.draw(d, robot=ROBOT_A)
    side_legend(d, LEG_A)
    label_sq(d, GA, SQ_A, 'A', '#d33')
    label_sq(d, GA, SQ_B, 'B', '#2a6fdb')
    draw_path(d, GA, PATH_A, fade('#d33', 0.35))
    draw_path(d, GA, PATH_B, '#2a6fdb', part(t, 0.1, 0.5))
    d.text((30, 260), f'driving to A: {DIST_A[SQ_A]} steps', font=font(21, True), fill='#d33')
    if t > 0.45:
        d.text((30, 292), f'driving to B: {DIST_A[SQ_B]} steps', font=font(21, True), fill='#2a6fdb')
    if t > 0.65:
        d.text((30, 340), 'B is closer', font=font(26, True), fill='#2a6fdb')
        d.text((30, 372), 'by driving distance', font=font(21), fill='#2a6fdb')


# rings on an open grid
GO = Grid(17, 11, 40, 300, 90)
GO.mowed = {(r, c) for r in range(11) for c in range(17)}
DIST_O, _, _ = GO.bfs((5, 8), stop_at_unmowed=False)


def s_rings(d, img, t):
    upto = int(part(t, 0.05, 0.95) * 8)
    GO.draw(d, DIST_O, upto, robot=(5, 8))
    d.text((30, 120), f'ring {upto}', font=font(30, True), fill='#333')
    d.text((30, 170), 'number = steps', font=font(20), fill='#555')
    d.text((30, 196), 'from the robot', font=font(20), fill='#555')


def s_walls(d, img, t):
    upto = int(part(t, 0.05, 0.85) * DIST_A[SQ_B])
    GA.draw(d, DIST_A, upto, robot=ROBOT_A)
    side_legend(d, LEG_A + [('#9fb6e8', 'searched')])
    d.text((30, 280), f'ring {upto}', font=font(30, True), fill='#333')
    if upto >= DIST_A[SQ_B]:
        label_sq(d, GA, SQ_B, 'B', '#2a6fdb')
        d.text((30, 330), 'first unmowed', font=font(21, True), fill='#2a6fdb')
        d.text((30, 358), 'square reached', font=font(21, True), fill='#2a6fdb')


# ---------------------------------------------------------------- the queue, step by step
GQ = Grid(8, 6, 56, 60, 110, walls={(1, 4), (2, 4), (3, 4)}, unmowed={(0, 6), (5, 7), (4, 6)})
START_Q = (3, 2)
_, FOUND_Q, TRACE_Q = GQ.bfs(START_Q)


def draw_queue(d, items, dist, x0=560, y0=180, popped=None, added=()):
    d.text((x0, y0 - 56), 'queue', font=font(24, True), fill='#333')
    d.text((x0, y0 - 26), 'front', font=font(17), fill='#888')
    d.text((x0 + 610, y0 - 26), 'back', font=font(17), fill='#888')
    if popped is not None:
        d.rounded_rectangle((x0, y0 + 110, x0 + 140, y0 + 160), 8, fill='#ffe066', outline='#c90', width=2)
        tc(d, x0 + 70, y0 + 122, f'{popped}', font(20, mono=True), '#222')
        d.text((x0 + 150, y0 + 124), '<- taken from the front', font=font(18), fill='#555')
    for i, it in enumerate(items[:9]):
        x = x0 + i * 72
        new = it in added
        d.rounded_rectangle((x, y0, x + 66, y0 + 70), 8, fill='#c9f2c0' if new else '#e9e2fb', outline='#85b', width=2)
        tc(d, x + 33, y0 + 8, f'{it[0]},{it[1]}', font(17, mono=True), '#222')
        tc(d, x + 33, y0 + 38, f'ring {dist[it]}', font(15), '#555')
    if len(items) > 9:
        d.text((x0 + 9 * 72, y0 + 22), '...', font=font(24), fill='#555')


def queue_frame(d, k, show_seen=False):
    cur, added, q, dist = TRACE_Q[k]
    colors = {cur: '#ffe066'}
    for a in added:
        colors[a] = '#c9f2c0'
    GQ.draw(d, dist, None, robot=START_Q, colors=colors, mowed_color='#e8f5e3')
    if show_seen:
        for (r, c) in dist:
            x, y = GQ.px(r, c)
            d.ellipse((x + 6, y + 6, x + 16, y + 16), fill='#85b')
    draw_queue(d, q, dist, popped=cur, added=added)
    d.text((560, 420), f'step {k + 1}', font=font(22, True), fill='#333')
    if added:
        d.text((560, 452), f'added to the back: {", ".join(f"{a[0]},{a[1]}" for a in added)}', font=font(18), fill='#2a7')


def s_queue(d, img, t):
    k = min(len(TRACE_Q) - 1, int(part(t, 0.05, 0.95) * 6))
    queue_frame(d, k)


def s_seen(d, img, t):
    k = min(len(TRACE_Q) - 1, 6 + int(part(t, 0.05, 0.95) * 5))
    queue_frame(d, k, show_seen=True)
    d.text((560, 500), 'purple dot = in "seen", never added again', font=font(18), fill='#85b')


def s_fifo(d, img, t):
    k = min(len(TRACE_Q) - 1, 11 + int(part(t, 0.05, 0.9) * (len(TRACE_Q) - 12)))
    cur, added, q, dist = TRACE_Q[k]
    queue_frame(d, k, show_seen=True)
    rings_in_q = [dist[i] for i in q]
    if rings_in_q:
        d.text((560, 500), 'rings in the queue: ' + ' '.join(map(str, rings_in_q[:14])), font=font(20, mono=True), fill='#333')
        d.text((560, 532), 'never goes down: closer squares always come out first', font=font(18), fill='#555')
    if k == len(TRACE_Q) - 1 and FOUND_Q:
        x, y = GQ.px(*FOUND_Q)
        d.rectangle((x + 2, y + 2, x + GQ.cell - 2, y + GQ.cell - 2), outline='#2a6fdb', width=5)


# ---------------------------------------------------------------- the real code
CODE = '''def nearest_unmowed(self, start):
    # bfs so we go around walls instead of through them
    seen = {start}
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        if self.is_target(row, col):
            return row, col
        for dr, dc in ((0, self.last_dir), (0, -self.last_dir), (1, 0), (-1, 0)):
            nxt = (row + dr, col + dc)
            if nxt not in seen and self.can_drive(*nxt):
                seen.add(nxt)
                queue.append(nxt)
    return None'''.split('\n')

CODE2 = '''def can_drive(self, row, col):
    if not self.inside(row, col) or self.cells[row, col] not in (FREE, MOWED):
        return False
    return self.cost_at(*self.cell_center(row, col)) < self.pass_cost

def is_target(self, row, col):
    if not self.inside(row, col) or self.cells[row, col] != FREE:
        return False
    if self.cell_id(row, col) in self.tried:
        return False
    return 0 <= self.cost_at(*self.cell_center(row, col)) < self.goal_cost'''.split('\n')


def draw_code(d, lines, hl, x=60, y=100, size=18, notes=None, note_x=1010):
    lh = int(size * 1.6)
    d.rounded_rectangle((x - 20, y - 16, W - 40, y + lh * len(lines) + 12), 10, fill='#1e1e1e')
    for i, ln in enumerate(lines):
        if i in hl:
            d.rectangle((x - 20, y + i * lh - 4, W - 40, y + i * lh + lh - 6), fill='#3a3d1e')
        d.text((x, y + i * lh), ln, font=font(size, mono=True), fill='#ffe98a' if i in hl else '#d8d8d8')
    for i, s in (notes or []):
        d.text((note_x, y + i * lh + 2), '<- ' + s, font=font(16), fill='#9fe39f')


def s_code1(d, img, t):
    draw_code(d, CODE, {2, 3}, notes=[(2, 'squares already added'), (3, 'squares to check')])


def s_code2(d, img, t):
    draw_code(d, CODE, {4, 5, 6, 7}, notes=[(5, 'oldest square'), (6, 'unmowed + allowed?'), (7, 'yes: the answer')])


def s_code3(d, img, t):
    draw_code(d, CODE, {8, 9, 10, 11, 12}, notes=[(8, '4 neighbours'), (10, 'new + drivable?'), (12, 'to the back')])


def s_code4(d, img, t):
    draw_code(d, CODE, {13}, notes=[(13, 'nothing left to mow')])


def s_checks(d, img, t):
    hl = {0, 1, 2, 3} if t < 0.5 else {5, 6, 7, 8, 9, 10}
    notes = [(1, 'grass or mowed'), (3, 'robot fits there')] if t < 0.5 else \
        [(6, 'unmowed grass'), (8, 'not tried before'), (10, 'not near a wall')]
    draw_code(d, CODE2, hl, size=17, notes=notes)


# tie-break: two squares the same distance away
GT = Grid(15, 7, 48, 280, 160, unmowed={(3, 2), (3, 12)})
DIST_T, FOUND_T, _ = GT.bfs((3, 7), order=((0, 1), (0, -1), (1, 0), (-1, 0)))


def s_order(d, img, t):
    upto = min(5, int(part(t, 0.05, 0.6) * 5))
    GT.draw(d, DIST_T, upto, robot=(3, 7))
    cx, cy = GT.center(3, 7)
    arrow(d, (cx - 40, 130), (cx + 80, 130), '#85b', 5, 16)
    d.text((cx + 95, 118), 'last stripe went this way', font=font(19), fill='#85b')
    label_sq(d, GT, (3, 2), '5', '#888')
    label_sq(d, GT, (3, 12), '5', '#888')
    if t > 0.62:
        x, y = GT.px(*FOUND_T)
        d.rectangle((x + 2, y + 2, x + GT.cell - 2, y + GT.cell - 2), outline='#2a6fdb', width=6)
        d.text((280, 520), 'both are 5 steps away. the one in the stripe direction is checked first, so it wins.',
               font=font(20), fill='#2a6fdb')


def s_work(d, img, t):
    a = ease(t * 3)
    tc(d, W / 2, 170, 'each square enters the queue at most once', font(32, True), fade('#222', a))
    tc(d, W / 2, 240, 'work grows with the number of squares, not the number of paths', font(24), fade('#555', a))
    n = int(1190 * ease(part(t, 0.2, 0.8)))
    tc(d, W / 2, 330, f'{n}', font(80, True), '#85b')
    tc(d, W / 2, 430, 'squares in our real coverage grid (34 x 35)', font(22), '#555')


TOY = ['....#....',
       '..R.#..G.',
       '....#....',
       '.........']


def toy_dist():
    start = next((r, c) for r, row in enumerate(TOY) for c, ch in enumerate(row) if ch == 'R')
    dist = {start: 0}
    q = deque([start])
    while q:
        r, c = q.popleft()
        for dr, dc in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            n = (r + dr, c + dc)
            if 0 <= n[0] < len(TOY) and 0 <= n[1] < len(TOY[0]) and TOY[n[0]][n[1]] != '#' and n not in dist:
                dist[n] = dist[(r, c)] + 1
                q.append(n)
    return dist


TOY_D = toy_dist()


def s_try(d, img, t):
    d.text((80, 100), 'grid (R robot, G grass, # wall)', font=font(22, True), fill='#333')
    for i, row in enumerate(TOY):
        d.text((80, 140 + i * 44), ' '.join(f'{ch:>2}' for ch in row), font=font(28, mono=True), fill='#222')
    if t > 0.35:
        d.text((660, 100), 'steps from R, printed by your BFS', font=font(22, True), fill='#333')
        for r, row in enumerate(TOY):
            s = ' '.join(f"{'#' if ch == '#' else TOY_D.get((r, c), '.'):>2}" for c, ch in enumerate(row))
            d.text((660, 140 + r * 44), s, font=font(28, mono=True), fill='#2a6fdb')
    if t > 0.65:
        d.text((80, 360), 'check a few numbers by hand, then plug it into the node', font=font(24), fill='#555')
        d.text((80, 400), f'G is {TOY_D[(1, 7)]} steps away: the robot has to go round the wall', font=font(24), fill='#555')


BEATS = [
    ('', s_title, 'This video explains breadth first search, the method the mower uses to decide where to go next.', None),
    ('The problem', s_problem, "The robot is here. Some of the lawn is mowed, and some isn't. It should go to the closest unmowed square. But closest how?", None),
    ('The problem', s_straight, "In a straight line, square A is only three squares away. But there's a wall in the way. The robot would have to drive all the way around it, thirteen steps.", None),
    ('The problem', s_driving, 'Square B looks further away, but the robot can reach it in seven steps. What we want is the closest square by driving distance. Breadth first search finds exactly that.', None),
    ('Rings', s_rings, 'Breadth first search works in rings. First, every square one step from the robot. Then every square two steps away. Then three. Like a ripple spreading out on a pond.', None),
    ('Rings', s_walls, 'The ripple only spreads into squares the robot can drive on. Walls stop it, so it flows around them. The first unmowed square the ripple touches is the answer: square B.', None),
    ('The queue', s_queue, 'To spread in rings, it keeps a queue: a line of squares waiting to be checked. Each step takes the square at the front, and adds its new neighbors to the back.', None),
    ('The seen set', s_seen, "It also keeps a set called seen, with every square it has already added. A square that's already in seen is never added again, so nothing is checked twice.", None),
    ('Why it works', s_fifo, 'The queue is first in, first out. So every square two steps away comes out before any square three steps away. That means the first unmowed square to come out is always the closest one.', None),
    ('The real code', s_code1, 'Here is the real code. It starts with the robot square in both the seen set and the queue.', None),
    ('The real code', s_code2, "Each loop takes the oldest square from the front. If it's a target, that's the answer, and the function returns it.", None),
    ('The real code', s_code3, "If not, it looks at the four neighbors. Each neighbor that isn't in seen, and that the robot can drive on, is added to seen and to the back of the queue.", None),
    ('The real code', s_code4, "If the queue runs empty, every reachable square has been checked, and there's nothing left to mow.", None),
    ('What counts', s_checks, "Two small checks decide what counts. Can drive means the square is grass or already mowed, and the robot fits there. Is target means unmowed grass, not tried before, and not too close to a wall.", None),
    ('Ties', s_order, 'The neighbor order breaks ties. It checks along the last stripe direction first, so when two squares are equally close, the robot keeps going the way it was going.', None),
    ('Then: stripes', s_plan3, 'Breadth first search only finds the nearest square. The planner then stretches the goal along the row, and that is what turns single squares into stripes.', None),
    ('Cost', s_work, 'Each square goes into the queue at most once. So on our real lawn, with about twelve hundred squares, the search never does more than about twelve hundred steps.', None),
    ('Try it yourself', s_try, 'To try it yourself, write breadth first search on a tiny grid in plain Python, with no ROS. Print the step count for every square, check a few by hand, then plug it into the node.', None),
]

if __name__ == '__main__':
    render(BEATS, 'video/bfs.mp4', BUILD, STILLS)
