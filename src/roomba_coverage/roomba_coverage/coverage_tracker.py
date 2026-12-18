import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

# values in /coverage/grid
UNKNOWN = -1
FREE = 0
MOWED = 50
BLOCKED = 100


class CoverageTracker(Node):
    def __init__(self):
        super().__init__('coverage_tracker')
        self.cell = self.declare_parameter('cell_size', 0.25).value
        self.mow_radius = self.declare_parameter('mow_radius', 0.2).value
        self.map = None
        self.mowed = set()  # (ix, iy) of every cell we drove over

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # slam_toolbox publishes /map as transient local
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.pubGrid = self.create_publisher(OccupancyGrid, '/coverage/grid', latched)
        self.pubPercent = self.create_publisher(Float32, '/coverage/percent', 10)

        self.create_timer(0.1, self.mark_mowed)
        self.create_timer(1.0, self.publish_grid)

    def on_map(self, msg):
        self.map = msg

    def mark_mowed(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return
        x = t.transform.translation.x
        y = t.transform.translation.y
        c = self.cell
        r = self.mow_radius
        for ix in range(math.floor((x - r) / c), math.floor((x + r) / c) + 1):
            for iy in range(math.floor((y - r) / c), math.floor((y + r) / c) + 1):
                if math.hypot((ix + 0.5) * c - x, (iy + 0.5) * c - y) <= r:
                    self.mowed.add((ix, iy))

    def classify(self, m):
        # slam map is 5 cm, our cells are 25 cm, so each cell holds 5x5 map pixels
        res = m.info.resolution
        w = m.info.width
        h = m.info.height
        ox = m.info.origin.position.x
        oy = m.info.origin.position.y
        c = self.cell
        ix0 = math.floor(ox / c)
        iy0 = math.floor(oy / c)
        nx = math.ceil((ox + w * res) / c) - ix0
        ny = math.ceil((oy + h * res) / c) - iy0

        data = np.array(m.data, dtype=np.int16).reshape(h, w)
        col = (np.floor((ox + (np.arange(w) + 0.5) * res) / c) - ix0).astype(int)
        row = (np.floor((oy + (np.arange(h) + 0.5) * res) / c) - iy0).astype(int)
        cols, rows = np.meshgrid(col, row)

        # count pixels per cell
        total = np.zeros((ny, nx))
        free = np.zeros((ny, nx))
        wall = np.zeros((ny, nx))
        np.add.at(total, (rows, cols), 1)
        np.add.at(free, (rows, cols), (data >= 0) & (data <= 25))
        np.add.at(wall, (rows, cols), data >= 65)

        state = np.full((ny, nx), UNKNOWN, dtype=np.int8)
        state[free >= 0.5 * total] = FREE
        state[wall > 0] = BLOCKED
        return state, ix0, iy0

    def publish_grid(self):
        if self.map is None:
            return
        state, ix0, iy0 = self.classify(self.map)
        ny, nx = state.shape
        for ix, iy in self.mowed:
            col = ix - ix0
            row = iy - iy0
            if 0 <= col < nx and 0 <= row < ny and state[row, col] != BLOCKED:
                state[row, col] = MOWED

        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(self.cell)
        msg.info.width = nx
        msg.info.height = ny
        msg.info.origin.position.x = ix0 * self.cell
        msg.info.origin.position.y = iy0 * self.cell
        msg.info.origin.orientation.w = 1.0
        msg.data = state.flatten().tolist()
        self.pubGrid.publish(msg)

        mowed = int(np.sum(state == MOWED))
        left = int(np.sum(state == FREE))
        percent = 100.0 * mowed / max(1, mowed + left)
        self.pubPercent.publish(Float32(data=percent))
        self.get_logger().info(f'mowed {percent:.1f}% ({left} cells left)', throttle_duration_sec=10.0)


def main():
    rclpy.init()
    rclpy.spin(CoverageTracker())
