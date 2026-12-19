# figure out where to drive and when to cut

import math


SPEED = 0.5
LOOKAHEAD = 0.6
ARRIVE = 0.15
STOP_DISTANCE = 0.45
BLADE_ON = 3


def angle_to_turn(target, yaw):
    # if u face 179 degrees and need to face minus 179 just turn 2 degrees
    difference = target - yaw
    return math.atan2(math.sin(difference), math.cos(difference))


def limit_turn(rate):
    return max(-1.2, min(1.2, rate))


def drive_to(pose, target_x, target_y, speed):
    x, y, yaw = pose
    heading = math.atan2(target_y - y, target_x - x)
    how_much_spin = angle_to_turn(heading, yaw)
    turn = limit_turn(2.5 * how_much_spin)
    forward = 0.0
    if abs(how_much_spin) < 0.5:
        forward = speed * math.cos(how_much_spin)
    return forward, turn


class Mower:
    def __init__(self, pattern, spacing):
        self.pattern = pattern
        self.rows = pattern.rows(spacing)
        self.index = 0
        self.state = 'GOTO'

    def follow_row(self, pose):
        # work out the speed turn and blade for this tick
        x, y, yaw = pose
        start, row_y, end, _ = self.rows[self.index]
        going_right = end > start

        # get to the start of the row first
        if self.state == 'GOTO':
            distance = math.hypot(start - x, row_y - y)
            if distance >= ARRIVE:
                speed = min(SPEED, distance)
                forward, turn = drive_to(pose, start, row_y, speed)
                return forward, turn, 0
            self.state = 'ALIGN'

        # if ur already facing the right way u can start mowing rn
        if self.state == 'ALIGN':
            heading = 0.0 if going_right else math.pi
            how_much_spin = angle_to_turn(heading, yaw)
            if abs(how_much_spin) >= 0.08:
                return 0.0, limit_turn(2.0 * how_much_spin), 0
            self.state = 'ROW'

        # when u go left x gets smaller even though ur moving forward
        direction = 1 if going_right else -1
        how_far_along = (x - start) * direction
        length = abs(end - start)
        if how_far_along >= length - 0.05:
            self.index += 1
            self.state = 'GOTO' if self.index < len(self.rows) else 'DONE'
            return 0.0, 0.0, 0

        # chase the carrot but cut the grass under u
        carrot_distance = min(how_far_along + LOOKAHEAD, length)
        carrot_x = start + direction * carrot_distance
        forward, turn = drive_to(pose, carrot_x, row_y, SPEED)
        blade = BLADE_ON if self.pattern.is_black(x, y) else 0
        return forward, turn, blade

    def step(self, pose, front, low):
        if pose is None:
            return 0.0, 0.0, 0, 'waiting for SLAM pose'
        if self.state == 'DONE':
            return 0.0, 0.0, 0, 'DONE'

        forward, turn, blade = self.follow_row(pose)
        row = self.index + 1
        status = f'{self.state} row {row}/{len(self.rows)}'
        about_to_bonk = min(front, low) < STOP_DISTANCE
        if about_to_bonk and forward > 0:
            # u still gotta turn or ur stuck staring at the fence
            forward = 0.0
            blade = 0
            status = (f'BLOCKED {self.state} row {row}, turning only, front '
                      f'{front:.2f} low {low:.2f}')
        return forward, turn, blade, status
