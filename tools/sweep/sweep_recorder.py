# records one sweep run: coverage % and robot pose, once a second of sim time
# stops by itself after SIM_SECONDS of sim time, counted from the first coverage message
#   python3 sweep_recorder.py OUT_DIR SIM_SECONDS
import csv
import json
import math
import os
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

OUT = sys.argv[1]
SIM_SECONDS = float(sys.argv[2])
MILESTONES = [10, 25, 50, 75, 90]


class SweepRecorder(Node):
    def __init__(self):
        super().__init__('sweep_recorder',
                         parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.percent = None
        self.speed = 0.0
        self.t0 = None
        self.wall0 = None
        self.last = None
        self.distance = 0.0
        self.reached = {}
        self.file = open(os.path.join(OUT, 'timeline.csv'), 'w', newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['t', 'percent', 'x', 'y', 'yaw', 'speed'])
        self.create_subscription(Float32, '/coverage/percent', self.on_percent, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_timer(1.0, self.sample)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_percent(self, msg):
        self.percent = msg.data
        if self.t0 is None:
            self.t0 = self.now()
            self.wall0 = time.time()

    def on_odom(self, msg):
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def sample(self):
        if self.t0 is None:
            return
        t = self.now() - self.t0
        try:
            tr = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            x, y = tr.transform.translation.x, tr.transform.translation.y
            q = tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except TransformException:
            x = y = yaw = float('nan')
        if self.last and not math.isnan(x):
            self.distance += math.hypot(x - self.last[0], y - self.last[1])
        if not math.isnan(x):
            self.last = (x, y)
        self.csv.writerow([f'{t:.1f}', f'{self.percent:.3f}', f'{x:.3f}', f'{y:.3f}', f'{yaw:.3f}', f'{self.speed:.3f}'])
        self.file.flush()
        for m in MILESTONES:
            if m not in self.reached and self.percent >= m:
                self.reached[m] = round(t, 1)
        if t >= SIM_SECONDS:
            self.finish(t)

    def finish(self, t):
        wall = time.time() - self.wall0
        result = {
            'final_percent': round(self.percent, 3),
            'sim_seconds': round(t, 1),
            'wall_seconds': round(wall, 1),
            'real_time_factor': round(t / wall, 3) if wall > 0 else None,
            'distance_m': round(self.distance, 2),
            'time_to_percent': {str(m): self.reached.get(m) for m in MILESTONES},
        }
        json.dump(result, open(os.path.join(OUT, 'recorder.json'), 'w'), indent=1)
        self.file.close()
        raise SystemExit


def main():
    rclpy.init()
    node = SweepRecorder()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass


if __name__ == '__main__':
    main()
