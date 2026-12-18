# records one sweep run: coverage % and robot pose, once a second of sim time
# stops by itself after SIM_SECONDS of sim time, counted from the first coverage message
#   python3 sweep_recorder.py OUT_DIR SIM_SECONDS
# also writes truth.csv (the robot's real pose from Gazebo, 10 per second) and coverage_grid.npz
# (the tracker's last grid), so mowing_accuracy.py can check which "mowed" cells really were
import csv
import json
import math
import os
import re
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

OUT = sys.argv[1]
SIM_SECONDS = float(sys.argv[2])
MILESTONES = [10, 25, 50, 75, 90]


class GazeboTruth:
    # the robot's real pose, read from `gz topic` in a thread and written to truth.csv
    def __init__(self, path):
        self.file = open(path, 'w')
        self.file.write('t,x,y\n')
        self.last_t = -1.0
        self.proc = subprocess.Popen(['gz', 'topic', '-e', '-t', '/world/lawn_world/dynamic_pose/info'],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        block = []
        for line in self.proc.stdout:
            if line.startswith('header {') and block:
                self.parse(''.join(block))
                block = []
            block.append(line)

    def parse(self, msg):
        st = re.search(r'stamp \{\s*sec: (\d+)\s*(?:nsec: (\d+))?', msg)
        if not st:
            return
        t = int(st.group(1)) + int(st.group(2) or 0) * 1e-9
        if t - self.last_t < 0.1:
            return
        for b in msg.split('pose {')[1:]:
            if 'name: "rosbot"' not in b.split('\n')[1]:
                continue
            pos = b.split('orientation {')[0]
            num = lambda k: float(m.group(1)) if (m := re.search(rf'\b{k}: (-?[\d.e+-]+)', pos)) else 0.0
            self.file.write(f'{t:.2f},{num("x"):.3f},{num("y"):.3f}\n')
            self.file.flush()
            self.last_t = t

    def close(self):
        self.proc.terminate()
        self.file.close()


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
        self.grid = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/coverage/grid', lambda m: setattr(self, 'grid', m), latched)
        self.truth = GazeboTruth(os.path.join(OUT, 'truth.csv'))
        self.done = False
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

    def finish(self, t=None):
        if self.done or self.t0 is None:
            return
        self.done = True
        if t is None:
            t = self.now() - self.t0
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
        g = self.grid
        if g:
            np.savez(os.path.join(OUT, 'coverage_grid.npz'),
                     data=np.array(g.data, dtype=np.int16).reshape(g.info.height, g.info.width),
                     res=g.info.resolution, ox=g.info.origin.position.x, oy=g.info.origin.position.y)
        self.file.close()
        self.truth.close()
        raise SystemExit


def main():
    rclpy.init()
    node = SweepRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # stopped early (the planner finished, or the wall-clock limit): save what we have
        try:
            node.finish()
        except SystemExit:
            pass
    except SystemExit:
        pass


if __name__ == '__main__':
    main()
