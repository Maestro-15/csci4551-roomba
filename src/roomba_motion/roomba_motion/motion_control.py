import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32
SAFE_DISTANCE = 0.328 * 2
BEAMS_30_DEGREES = 250
FORWARD_SPEED = 0.3     # slower gives the 6.5 Hz camera more looks before reaching a low object
TURN_SPEED = 0.8
STUCK_TIME = 2.0        # seconds going FORWARD with no progress before we call it stuck
STUCK_PROGRESS = 0.25   # stuck if the front distance changed by less than this share of what we drove
EXTRA_TURN_TIME = 0.5   # keep turning this long after the path looks clear, so the body clears it
BACKUP_SPEED = 0.3
BACKUP_TIME = 1.0       # seconds backing up once stuck
ESCAPE_TURN_TIME = 1.5  # seconds turning after backing up


class MotionControl(Node):
    def __init__(self):
        super().__init__('motion_control')
        self.create_subscription(Float32, '/front_obstacle_distance', self.frontObstacleDistace, 10)
        self.create_subscription(Float32, '/open_direction', self.openDirection, 10)
        self.create_subscription(Float32, '/low_obstacle_distance', self.onLowObstacle, 10)
        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.front_obstacle_distance = 0.0 
        self.open_direction = 0.0
        self.turn_direction = None  # keeps one direction until the path is clear
        self.low_obstacle = float('inf')
        self.watch_time = None       # when we started watching for progress
        self.watch_distance = None   # front distance at that moment
        self.escape_until = 0.0      # while now < this, we are escaping
        self.clear_since = None      # when the path became clear after a turn

    def frontObstacleDistace(self, msg):
        self.front_obstacle_distance = msg.data
        self.decide()

    def openDirection(self, msg):
        self.open_direction = msg.data

    def onLowObstacle(self, msg):
        self.low_obstacle = msg.data
        self.decide()

    def decide(self):
        cmd = TwistStamped()
        cmd.header.frame_id = 'base_link'

        now = time.monotonic()

        if now < self.escape_until:  # stuck: back up first, then turn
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
                self.turn_direction = 1.0 if self.open_direction < 180 else -1.0  # + is left, - is right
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

        self.publisher.publish(cmd)
        print(f'{state:13s} front {self.front_obstacle_distance:.2f} | '
              f'low {self.low_obstacle:.2f}')

    def stillTurning(self, now):
        # The path just became clear. Keep turning for EXTRA_TURN_TIME so the robot's
        # corners clear a low object the camera can no longer see.
        if self.clear_since is None:
            self.clear_since = now
        return now - self.clear_since < EXTRA_TURN_TIME

    def isStuck(self, now):
        # The wheels keep reporting movement when they slip, so check the LiDAR instead.
        # Every STUCK_TIME seconds, compare how much the front distance changed with how
        # far we should have driven. Much less means something is holding the robot,
        # even if it is still creeping.
        front = self.front_obstacle_distance
        if not math.isfinite(front):  # nothing in range ahead, so no way to tell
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


def main():
    rclpy.init()
    node = MotionControl()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
