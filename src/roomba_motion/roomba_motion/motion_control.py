# ros sends us sensor readings and we send back how fast to drive and turn

import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Int8

from .mowing import Mower
from .roam import Roamer


def lawn_pose(pose, spawn_x, spawn_y, spawn_yaw):
    # we just need which way the mower is facing
    q = pose.orientation
    sin_yaw = 2 * (q.w * q.z + q.x * q.y)
    cos_yaw = 1 - 2 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(sin_yaw, cos_yaw)

    # turn the map to match how u spawned then shift it to where u started
    x = pose.position.x
    y = pose.position.y
    cosine = math.cos(spawn_yaw)
    sine = math.sin(spawn_yaw)
    lawn_x = spawn_x + cosine * x - sine * y
    lawn_y = spawn_y + sine * x + cosine * y
    return lawn_x, lawn_y, yaw + spawn_yaw


class MotionControl(Node):
    def __init__(self):
        super().__init__('motion_control')
        self.mode = self.declare_parameter('mode', 'roam').value
        topic = self.declare_parameter('cmd_topic', '/cmd_vel_smoothed').value
        self.velocity = self.create_publisher(TwistStamped, topic, 10)

        self.front = 0.0
        self.low = float('inf')
        self.open_direction = 0.0
        self.create_subscription(LaserScan, '/scan_filtered', self.scan, qos_profile_sensor_data)
        self.create_subscription(Float32, '/low_obstacle_distance', self.depth, 10)

        if self.mode == 'roam':
            self.roamer = Roamer()
        if self.mode == 'pattern':
            self.setup_pattern()

    def scan(self, msg):
        # the stuff right in front of u is split between both ends of the scan
        ranges = msg.ranges
        self.front = min(ranges[:250] + ranges[-250:])
        roomiest_beam = ranges.index(max(ranges))
        angle = msg.angle_min + roomiest_beam * msg.angle_increment
        self.open_direction = math.degrees(angle) % 360
        if self.mode == 'roam':
            self.roam()

    def depth(self, msg):
        self.low = msg.data
        if self.mode == 'roam':
            self.roam()

    def drive(self, forward, turn):
        cmd = TwistStamped()
        cmd.header.frame_id = 'base_link'
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.twist.linear.x = forward
        cmd.twist.angular.z = turn
        self.velocity.publish(cmd)

    def roam(self):
        now = time.monotonic()
        forward, turn, status = self.roamer.step(now, self.front, self.low, self.open_direction)
        self.drive(forward, turn)
        print(f'{status:13s} front {self.front:.2f} | low {self.low:.2f}')

    def setup_pattern(self):
        from .pattern import Pattern, load_mask

        text = self.declare_parameter('pattern_text', 'UMN').value
        image = self.declare_parameter('pattern_image', '').value
        size = self.declare_parameter('pattern_size', 5.0).value
        spacing = self.declare_parameter('row_spacing', 0.2).value
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)

        mask = load_mask(image, text)
        pattern = Pattern(mask, size)
        self.mower = Mower(pattern, spacing)
        self.pose = None
        self.last_log = ''
        self.blade = self.create_publisher(Int8, '/mower/cut_state', 10)
        self.create_subscription(Odometry, '/grass/robot_pose', self.update_pose, 10)
        self.create_timer(0.1, self.mow)
        self.get_logger().info(
            f'Pattern {pattern.width:.1f} x {pattern.height:.1f} m, {len(self.mower.rows)} rows')

    def update_pose(self, msg):
        x = self.get_parameter('spawn_x').value
        y = self.get_parameter('spawn_y').value
        yaw = self.get_parameter('spawn_yaw').value
        self.pose = lawn_pose(msg.pose.pose, x, y, yaw)

    def mow(self):
        was_done = self.mower.state == 'DONE'
        forward, turn, blade, status = self.mower.step(self.pose, self.front, self.low)
        if not was_done and self.mower.state == 'DONE':
            self.get_logger().info('Pattern finished')
        self.drive(forward, turn)
        self.blade.publish(Int8(data=blade))
        if status != self.last_log:
            self.get_logger().info(status)
            self.last_log = status


def main():
    rclpy.init()
    node = MotionControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
