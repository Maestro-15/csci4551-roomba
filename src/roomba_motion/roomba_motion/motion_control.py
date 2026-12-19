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
SAFE_DISTANCE = 0.328 * 2
BEAMS_30_DEGREES = 250
FORWARD_SPEED = 0.3
TURN_SPEED = 0.8
STUCK_TIME = 2.0
STUCK_PROGRESS = 0.25
EXTRA_TURN_TIME = 0.5
BACKUP_SPEED = 0.3
BACKUP_TIME = 1.0
ESCAPE_TURN_TIME = 1.5

PATTERN_SPEED = 0.5
LOOKAHEAD = 0.6
ARRIVE = 0.15
PATTERN_STOP = 0.45
BLADE_ON = 3


class MotionControl(Node):
    def __init__(self):
        super().__init__('motion_control')
        self.declare_parameter('mode', 'roam')
        self.declare_parameter('cmd_topic', '/cmd_vel_smoothed')
        self.mode = str(self.get_parameter('mode').value)

        self.create_subscription(LaserScan, '/scan_filtered', self.onScan, qos_profile_sensor_data)
        self.create_subscription(Float32, '/low_obstacle_distance', self.onLowObstacle, 10)
        self.publisher = self.create_publisher(
            TwistStamped, str(self.get_parameter('cmd_topic').value), 10)
        self.front_obstacle_distance = 0.0
        self.open_direction = 0.0
        self.turn_direction = None
        self.low_obstacle = float('inf')
        self.watch_time = None
        self.watch_distance = None
        self.escape_until = 0.0
        self.clear_since = None

        if self.mode == 'pattern':
            self.setupPattern()

    def onScan(self, scan):
        n = len(scan.ranges)
        ahead = scan.ranges[:BEAMS_30_DEGREES] + scan.ranges[-BEAMS_30_DEGREES:]
        self.front_obstacle_distance = min(ahead)
        big = scan.ranges.index(max(scan.ranges))
        self.open_direction = math.degrees(scan.angle_min + big * scan.angle_increment) % 360
        if n and self.mode == 'roam':
            self.decide()

    def onLowObstacle(self, msg):
        self.low_obstacle = msg.data
        if self.mode == 'roam':
            self.decide()

    def publishCmd(self, cmd):
        cmd.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(cmd)

    def decide(self):
        cmd = TwistStamped()
        cmd.header.frame_id = 'base_link'

        now = time.monotonic()

        if now < self.escape_until:
            if now < self.escape_until - ESCAPE_TURN_TIME:
                cmd.twist.linear.x = -BACKUP_SPEED
                state = 'BACKING UP'
            else:
                cmd.twist.angular.z = self.turn_direction * TURN_SPEED
                state = 'ESCAPE TURN'
        elif self.front_obstacle_distance < SAFE_DISTANCE or self.low_obstacle < SAFE_DISTANCE:
            self.watch_time = None
            self.clear_since = None
            if self.turn_direction is None:
                self.turn_direction = 1.0 if self.open_direction < 180 else -1.0
            cmd.twist.angular.z = self.turn_direction * TURN_SPEED
            state = 'TURNING LEFT' if self.turn_direction > 0 else 'TURNING RIGHT'
        elif self.turn_direction is not None and self.stillTurning(now):
            cmd.twist.angular.z = self.turn_direction * TURN_SPEED
            state = 'TURNING MORE'
        else:
            self.turn_direction = None
            self.clear_since = None
            cmd.twist.linear.x = FORWARD_SPEED
            state = 'FORWARD'
            if self.isStuck(now):
                self.turn_direction = 1.0 if self.open_direction < 180 else -1.0
                self.escape_until = now + BACKUP_TIME + ESCAPE_TURN_TIME
                self.watch_time = None
                state = 'STUCK'

        self.publishCmd(cmd)
        print(f'{state:13s} front {self.front_obstacle_distance:.2f} | '
              f'low {self.low_obstacle:.2f}')

    def stillTurning(self, now):
        if self.clear_since is None:
            self.clear_since = now
        return now - self.clear_since < EXTRA_TURN_TIME

    def isStuck(self, now):
        front = self.front_obstacle_distance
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
        should_move = FORWARD_SPEED * elapsed
        moved = abs(front - self.watch_distance)
        self.watch_time = now
        self.watch_distance = front
        return moved < STUCK_PROGRESS * should_move


    def setupPattern(self):
        from roomba_motion.pattern import Pattern, load_mask
        self.declare_parameter('pattern_text', 'UMN')
        self.declare_parameter('pattern_image', '')
        self.declare_parameter('pattern_size', 5.0)
        self.declare_parameter('row_spacing', 0.2)
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)
        image_path = str(self.get_parameter('pattern_image').value)
        text = str(self.get_parameter('pattern_text').value)
        size = float(self.get_parameter('pattern_size').value)
        spacing = float(self.get_parameter('row_spacing').value)

        mask = load_mask(image_path, text)
        self.pattern = Pattern(mask, size)
        self.segments = self.pattern.rows(spacing)
        self.seg = 0
        self.state = 'GOTO'
        self.pose = None
        self.last_log = ''
        self.blade_pub = self.create_publisher(Int8, '/mower/cut_state', 10)
        self.create_subscription(Odometry, '/grass/robot_pose', self.onPose, 10)
        self.create_timer(0.1, self.patternStep)
        self.get_logger().info(
            f'Pattern {self.pattern.width:.1f} x {self.pattern.height:.1f} m, '
            f'{len(self.segments)} rows')

    def onPose(self, msg):
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        sin_yaw = 2 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(sin_yaw, cos_yaw)

        # SLAM starts at the robot's spawn point. The pattern uses lawn coordinates.
        spawn_x = float(self.get_parameter('spawn_x').value)
        spawn_y = float(self.get_parameter('spawn_y').value)
        spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        cos_spawn = math.cos(spawn_yaw)
        sin_spawn = math.sin(spawn_yaw)
        lawn_x = spawn_x + cos_spawn * position.x - sin_spawn * position.y
        lawn_y = spawn_y + sin_spawn * position.x + cos_spawn * position.y
        self.pose = (lawn_x, lawn_y, yaw + spawn_yaw)

    def patternStep(self):
        cmd = TwistStamped()
        cmd.header.frame_id = 'base_link'
        blade = 0

        if self.pose is None or self.state == 'DONE':
            status = 'waiting for SLAM pose' if self.pose is None else 'DONE'
        else:
            x, y, yaw = self.pose
            start_x, start_y, end_x, end_y = self.segments[self.seg]
            row_dx = end_x - start_x
            row_dy = end_y - start_y

            # If we arrive already lined up, we can start mowing on this same tick.
            if self.state == 'GOTO':
                to_start_x = start_x - x
                to_start_y = start_y - y
                distance = math.hypot(to_start_x, to_start_y)
                if distance < ARRIVE:
                    self.state = 'ALIGN'
                else:
                    heading = math.atan2(to_start_y, to_start_x)
                    speed = min(PATTERN_SPEED, distance)
                    self.steer(cmd, heading - yaw, speed)

            if self.state == 'ALIGN':
                row_heading = math.atan2(row_dy, row_dx)
                turn_needed = wrap(row_heading - yaw)
                if abs(turn_needed) < 0.08:
                    self.state = 'ROW'
                else:
                    cmd.twist.angular.z = clamp(2.0 * turn_needed, 1.2)

            if self.state == 'ROW':
                row_length = math.hypot(row_dx, row_dy)
                direction_x = row_dx / row_length
                direction_y = row_dy / row_length

                # Count progress along the row, ignoring any sideways drift.
                progress_x = (x - start_x) * direction_x
                progress_y = (y - start_y) * direction_y
                progress = progress_x + progress_y
                if progress >= row_length - 0.05:
                    self.seg += 1
                    self.state = 'GOTO' if self.seg < len(self.segments) else 'DONE'
                    if self.state == 'DONE':
                        self.get_logger().info('Pattern finished')
                else:
                    # The carrot is the point we chase, at most LOOKAHEAD metres ahead.
                    carrot_distance = min(progress + LOOKAHEAD, row_length)
                    carrot_x = start_x + direction_x * carrot_distance
                    carrot_y = start_y + direction_y * carrot_distance
                    heading = math.atan2(carrot_y - y, carrot_x - x)
                    self.steer(cmd, heading - yaw, PATTERN_SPEED)

                    # Cut at the robot's position, not at the carrot.
                    if self.pattern.is_black(x, y):
                        blade = BLADE_ON

            status = f'{self.state} row {self.seg + 1}/{len(self.segments)}'
            blocked = min(self.front_obstacle_distance, self.low_obstacle) < PATTERN_STOP
            if blocked and cmd.twist.linear.x > 0:
                cmd.twist.linear.x = 0.0
                blade = 0
                status = (f'BLOCKED {self.state} row {self.seg + 1}, turning only, front '
                          f'{self.front_obstacle_distance:.2f} low {self.low_obstacle:.2f}')
        self.publishCmd(cmd)
        self.blade_pub.publish(Int8(data=blade))
        if status != self.last_log:
            self.get_logger().info(status)
            self.last_log = status

    def steer(self, cmd, heading_err, speed):
        err = wrap(heading_err)
        cmd.twist.angular.z = clamp(2.5 * err, 1.2)
        if abs(err) < 0.5:
            cmd.twist.linear.x = speed * math.cos(err)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, limit):
    return max(-limit, min(limit, v))


def main():
    rclpy.init()
    node = MotionControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
