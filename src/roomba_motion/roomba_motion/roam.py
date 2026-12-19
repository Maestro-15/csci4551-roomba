# dodge stuff and back up if we get stuck

import math


SAFE_DISTANCE = 0.328 * 2
FORWARD_SPEED = 0.3
TURN_SPEED = 0.8
EXTRA_TURN_TIME = 0.5
STUCK_TIME = 2.0
STUCK_PROGRESS = 0.25
BACKUP_SPEED = 0.3
BACKUP_TIME = 1.0
ESCAPE_TURN_TIME = 1.5


class Roamer:
    def __init__(self):
        self.direction = None
        self.clear_since = None
        self.escape_until = 0.0
        self.watch_time = None
        self.watch_distance = None

    def stuck(self, now, front):
        # if the wheels spin but the wall stays just as far away ur prob stuck
        if not math.isfinite(front):
            self.watch_time = None
            return False

        if self.watch_time is None:
            self.watch_time = now
            self.watch_distance = front
            return False

        elapsed = now - self.watch_time
        if elapsed < STUCK_TIME:
            return False

        should_have_moved = FORWARD_SPEED * elapsed
        actually_moved = abs(front - self.watch_distance)
        self.watch_time = now
        self.watch_distance = front
        return actually_moved < STUCK_PROGRESS * should_have_moved

    def step(self, now, front, low, open_direction):
        # pick the speed and turn then log whats going on
        if now < self.escape_until:
            if now < self.escape_until - ESCAPE_TURN_TIME:
                return -BACKUP_SPEED, 0.0, 'BACKING UP'
            return 0.0, self.direction * TURN_SPEED, 'ESCAPE TURN'

        escape_side = 1.0 if open_direction < 180 else -1.0
        about_to_bonk = front < SAFE_DISTANCE or low < SAFE_DISTANCE
        if about_to_bonk:
            self.watch_time = None
            self.clear_since = None
            # stick with one turn so we dont wiggle back and forth
            if self.direction is None:
                self.direction = escape_side
            status = 'TURNING LEFT' if self.direction > 0 else 'TURNING RIGHT'
            return 0.0, self.direction * TURN_SPEED, status

        if self.direction is not None:
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since < EXTRA_TURN_TIME:
                return 0.0, self.direction * TURN_SPEED, 'TURNING MORE'

        self.direction = None
        self.clear_since = None
        if self.stuck(now, front):
            self.direction = escape_side
            self.escape_until = now + BACKUP_TIME + ESCAPE_TURN_TIME
            self.watch_time = None
            # we start backing up on the next reading
            return FORWARD_SPEED, 0.0, 'STUCK'
        return FORWARD_SPEED, 0.0, 'FORWARD'
