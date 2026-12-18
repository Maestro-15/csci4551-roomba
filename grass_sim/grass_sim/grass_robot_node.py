import math
import threading

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Int8

from grass_interfaces.msg import GrassCellUpdate, GrassCellUpdateArray
from grass_sim.config_loader import load_config, load_heightmap
from grass_sim.grass_grid import generate_cell_grid


_STATE_NAMES = {
    0: 'uncut',
    1: 'high_cut',
    2: 'medium_cut',
    3: 'low_cut',
}


class GrassRobotNode(Node):
    """Detect grass cells beneath the mower and publish cell updates.

    This node does not edit Gazebo models or own the receiver's grass state.
    It publishes only cells whose state should advance to a shorter cut.
    """

    def __init__(self):
        super().__init__('grass_robot_node')

        self.declare_parameter('pose_topic', '/odometry/filtered')
        self.declare_parameter('cut_state_topic', '/mower/cut_state')
        self.declare_parameter('update_topic', '/grass/cell_updates')
        self.declare_parameter('robot_radius', 0.25)
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)
        self.declare_parameter('frame_id', 'world')

        self.config = load_config()
        heightmap = load_heightmap(self.config)
        self.cell_grid = generate_cell_grid(self.config, heightmap)

        self.world_width = float(self.config['terrain']['size']['x'])
        self.world_height = float(self.config['terrain']['size']['y'])
        self.cell_size = float(self.config['grass']['cell_size'])
        self.rows = len(self.cell_grid)
        self.cols = len(self.cell_grid[0]) if self.rows else 0

        if not self.rows or not self.cols:
            raise RuntimeError('Grass grid is empty; cannot publish cell updates.')

        self.action = 0
        self.lock = threading.Lock()
        # Local bookkeeping prevents sending the same cut repeatedly.
        # The receiving grass manager remains the authoritative owner of its map.
        self.sent_states = {}

        self.update_pub = self.create_publisher(
            GrassCellUpdateArray,
            str(self.get_parameter('update_topic').value),
            10,
        )
        self.create_subscription(
            Int8,
            str(self.get_parameter('cut_state_topic').value),
            self.on_cut_state,
            10,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter('pose_topic').value),
            self.on_odometry,
            10,
        )
        self.get_logger().info(
            f'Grass robot node ready: grid={self.rows}x{self.cols}, '
            f'cell_size={self.cell_size:.3f} m.'
        )

    def on_cut_state(self, msg):
        with self.lock:
            self.action = max(0, min(3, int(msg.data)))

    def odom_to_world(self, ox, oy):
        """Transform local odometry into the configured world spawn frame."""
        sx = float(self.get_parameter('spawn_x').value)
        sy = float(self.get_parameter('spawn_y').value)
        yaw = float(self.get_parameter('spawn_yaw').value)
        c, s = math.cos(yaw), math.sin(yaw)
        return sx + c * ox - s * oy, sy + s * ox + c * oy

    def state_height(self, state):
        name = _STATE_NAMES[state]
        return float(self.config['grass']['states'][name])

    def on_odometry(self, msg):
        with self.lock:
            action = self.action
        if action == 0:
            return

        ox = float(msg.pose.pose.position.x)
        oy = float(msg.pose.pose.position.y)
        robot_x, robot_y = self.odom_to_world(ox, oy)
        radius = max(0.0, float(self.get_parameter('robot_radius').value))

        # Grid row 0 is the north/top row; positive world y points upward.
        col_min = max(0, math.floor((robot_x - radius + self.world_width / 2)
                                    / self.cell_size))
        col_max = min(self.cols - 1, math.floor((robot_x + radius + self.world_width / 2)
                                                / self.cell_size))
        row_min = max(0, math.floor((self.world_height / 2 - (robot_y + radius))
                                    / self.cell_size))
        row_max = min(self.rows - 1, math.floor((self.world_height / 2 - (robot_y - radius))
                                                / self.cell_size))

        updates = []
        for row in range(row_min, row_max + 1):
            for col in range(col_min, col_max + 1):
                cell = self.cell_grid[row][col]
                if math.hypot(float(cell.x) - robot_x,
                              float(cell.y) - robot_y) > radius:
                    continue

                previous = self.sent_states.get((row, col), 0)
                if action <= previous:
                    continue

                update = GrassCellUpdate()
                update.row = row
                update.column = col
                update.state = action
                update.height = self.state_height(action)
                updates.append(update)
                self.sent_states[(row, col)] = action

        if not updates:
            return

        batch = GrassCellUpdateArray()
        batch.header.stamp = self.get_clock().now().to_msg()
        batch.header.frame_id = str(self.get_parameter('frame_id').value)
        batch.cells = updates
        self.update_pub.publish(batch)
        self.get_logger().debug(f'Published {len(updates)} grass-cell update(s).')


def main(args=None):
    rclpy.init(args=args)
    node = GrassRobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
