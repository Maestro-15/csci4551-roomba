import math
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

FREE = 0
MOWED = 50


class CoveragePlanner(Node):
    def __init__(self):
        super().__init__('coverage_planner')
        # costmap values: 0 open, 99 robot touches wall, 100 wall, -1 unknown
        self.goal_cost = self.declare_parameter('goal_cost', 60).value
        self.pass_cost = self.declare_parameter('pass_cost', 99).value
        self.max_run = self.declare_parameter('max_run', 3.0).value  # metres
        self.goal_timeout = self.declare_parameter('goal_timeout', 60.0).value

        self.grid = None
        self.cells = None
        self.costmap = None
        self.costs = None
        self.tried = set()  # cells already sent as goals
        self.busy = False
        self.goal_handle = None
        self.goal_cell = None
        self.goal_start = None
        self.last_dir = 1  # +1 or -1 along x
        self.said_done = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(OccupancyGrid, '/coverage/grid', self.on_grid, 1)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, 1)
        self.pubGoal = self.create_publisher(PoseStamped, '/coverage/next_goal', 1)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(1.0, self.tick)

    def on_grid(self, msg):
        self.grid = msg
        self.cells = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)

    def on_costmap(self, msg):
        self.costmap = msg
        self.costs = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)

    def cell_center(self, row, col):
        info = self.grid.info
        return (info.origin.position.x + (col + 0.5) * info.resolution,
                info.origin.position.y + (row + 0.5) * info.resolution)

    def world_to_cell(self, x, y):
        info = self.grid.info
        return (math.floor((y - info.origin.position.y) / info.resolution),
                math.floor((x - info.origin.position.x) / info.resolution))

    def cell_id(self, row, col):
        # same id even after the grid grows
        info = self.grid.info
        return (round(info.origin.position.x / info.resolution) + col,
                round(info.origin.position.y / info.resolution) + row)

    def cost_at(self, x, y):
        info = self.costmap.info
        col = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)
        if 0 <= row < info.height and 0 <= col < info.width:
            return int(self.costs[row, col])
        return -1

    def inside(self, row, col):
        return 0 <= row < self.cells.shape[0] and 0 <= col < self.cells.shape[1]

    def can_drive(self, row, col):
        if not self.inside(row, col) or self.cells[row, col] not in (FREE, MOWED):
            return False
        return self.cost_at(*self.cell_center(row, col)) < self.pass_cost

    def is_target(self, row, col):
        if not self.inside(row, col) or self.cells[row, col] != FREE:
            return False
        if self.cell_id(row, col) in self.tried:
            return False
        return 0 <= self.cost_at(*self.cell_center(row, col)) < self.goal_cost

    def nearest_unmowed(self, start):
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
        return None

    def stretch(self, row, col):
        # keep going along x while the next cell is unmowed, that makes a stripe
        max_cells = int(self.max_run / self.grid.info.resolution)
        best_len, best_dir, best_end = 0, self.last_dir, col
        for d in (self.last_dir, -self.last_dir):
            end = col
            length = 0
            while length < max_cells and self.is_target(row, end + d):
                end += d
                length += 1
            if length > best_len:
                best_len, best_dir, best_end = length, d, end
        return best_end, best_dir, best_len

    def pick_goal(self, rx, ry):
        start = self.world_to_cell(rx, ry)
        if not self.inside(*start):
            return None
        target = self.nearest_unmowed(start)
        if target is None:
            return None
        row, col = target
        end, d, length = self.stretch(row, col)
        if length > 0:
            self.last_dir = d
        x, y = self.cell_center(row, end)
        yaw = math.atan2(y - ry, x - rx)  # face where we drive so it doesn't spin at the end
        return row, end, x, y, yaw

    def tick(self):
        if self.busy:
            elapsed = (self.get_clock().now() - self.goal_start).nanoseconds * 1e-9
            if self.goal_handle is not None and elapsed > self.goal_timeout:
                self.get_logger().warn(f'goal took {elapsed:.0f} s, cancelling')
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
            return
        if self.grid is None or self.costmap is None:
            self.get_logger().info('waiting for coverage grid and costmap', throttle_duration_sec=5.0)
            return
        if not self.nav.server_is_ready():
            self.get_logger().info('waiting for nav2', throttle_duration_sec=5.0)
            return
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return

        goal = self.pick_goal(t.transform.translation.x, t.transform.translation.y)
        if goal is None:
            if not self.said_done:
                self.get_logger().info('nothing left to mow')
                self.said_done = True
            return
        self.said_done = False
        self.send(*goal)

    def send(self, row, col, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self.pubGoal.publish(pose)

        self.goal_cell = self.cell_id(row, col)
        self.goal_start = self.get_clock().now()
        self.busy = True
        self.get_logger().info(f'next goal ({x:.2f}, {y:.2f})')
        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.nav.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            # nav2 says no while it is still starting up, just try again
            self.get_logger().warn('nav2 rejected the goal')
            self.busy = False
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f'goal ended with status {status}, skipping it')
        self.tried.add(self.goal_cell)
        self.goal_handle = None
        self.busy = False


def main():
    rclpy.init()
    rclpy.spin(CoveragePlanner())
