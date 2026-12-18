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
        mask = load_mask(str(self.get_parameter('pattern_image').value),
                         str(self.get_parameter('pattern_text').value))
        self.pattern = Pattern(mask, float(self.get_parameter('pattern_size').value))
        self.segments = self.pattern.rows(float(self.get_parameter('row_spacing').value))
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
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        sx = float(self.get_parameter('spawn_x').value)
        sy = float(self.get_parameter('spawn_y').value)
        syaw = float(self.get_parameter('spawn_yaw').value)
        c, s = math.cos(syaw), math.sin(syaw)
        self.pose = (sx + c * p.x - s * p.y, sy + s * p.x + c * p.y, yaw + syaw)

    def patternStep(self):
        cmd, blade = TwistStamped(), 0
        cmd.header.frame_id = 'base_link'
        if self.pose is None or self.state == 'DONE':
            status = 'waiting for SLAM pose' if self.pose is None else 'DONE'
        else:
            x, y, yaw = self.pose
            xa, ya, xb, yb = self.segments[self.seg]
            if self.state == 'GOTO':
                dist = math.hypot(xa - x, ya - y)
                if dist < ARRIVE:
                    self.state = 'ALIGN'
                else:
                    self.steer(cmd, math.atan2(ya - y, xa - x) - yaw, min(PATTERN_SPEED, dist))
            if self.state == 'ALIGN':
                err = wrap(math.atan2(yb - ya, xb - xa) - yaw)
                if abs(err) < 0.08:
                    self.state = 'ROW'
                else:
                    cmd.twist.angular.z = clamp(2.0 * err, 1.2)
            if self.state == 'ROW':
                length = math.hypot(xb - xa, yb - ya)
                ux, uy = (xb - xa) / length, (yb - ya) / length
                along = (x - xa) * ux + (y - ya) * uy
                if along >= length - 0.05:
                    self.seg += 1
                    self.state = 'GOTO' if self.seg < len(self.segments) else 'DONE'
                    if self.state == 'DONE':
                        self.get_logger().info('Pattern finished')
                else:
                    t = min(along + LOOKAHEAD, length)
                    self.steer(cmd, math.atan2(ya + uy * t - y, xa + ux * t - x) - yaw,
                               PATTERN_SPEED)
                    blade = BLADE_ON if self.pattern.is_black(x, y) else 0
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
