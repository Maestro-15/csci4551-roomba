import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

MIN_RANGE = 0.2       # metres; used measure tool on rviz to get this
CAM_MIN_RANGE = 1.0   # camera min_dist in the urdf
CAM_HALF_FOV = math.radians(28)  # camera is 60 deg wide, keep away from the edges
MATCH_TOL = 0.3       # how much further the camera hit can be than the lidar hit
MAX_DEPTH_AGE = 0.3   # seconds
WINDOW = 4            # depth beams to check on each side


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def camera_sees(angle):
    # laser frame is turned 180, front is at +-pi
    return abs(angle) > math.pi - CAM_HALF_FOV


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.depth = None
        self.use_veto = self.declare_parameter('depth_veto', True).value
        self.pubLaser = self.create_publisher(LaserScan, '/scan_filtered', 10)
        self.subDepth = self.create_subscription(LaserScan, '/depth_scan', self.on_depthscan, qos_profile_sensor_data)
        self.subLaser = self.create_subscription(LaserScan, '/scan', self.on_laserscan, qos_profile_sensor_data)

    def compare_timestamps(self, msg1, msg2):
        return abs(stamp_to_sec(msg1.header.stamp) - stamp_to_sec(msg2.header.stamp)) < MAX_DEPTH_AGE

    def depth_fresh(self, msg):
        if self.depth is None:
            return False
        if len(self.depth.ranges) != len(msg.ranges):
            # beam i has to mean the same angle in both scans
            self.get_logger().warn(f'depth has {len(self.depth.ranges)} beams, lidar has {len(msg.ranges)}',
                                   throttle_duration_sec=5.0)
            return False
        return self.compare_timestamps(msg, self.depth)

    def on_laserscan(self, msg):
        fresh = self.use_veto and self.depth_fresh(msg)
        n = len(msg.ranges)
        out = []
        dropped = 0
        for i, r in enumerate(msg.ranges):
            if r < MIN_RANGE:  # robot body
                out.append(math.inf)
                continue
            angle = msg.angle_min + i * msg.angle_increment
            if not fresh or not math.isfinite(r) or r < CAM_MIN_RANGE or not camera_sees(angle):
                out.append(r)  # camera can't judge this beam
                continue
            # straight ahead is split between i=0 and i=n-1, so wrap with % n
            d = min(self.depth.ranges[(i + k) % n] for k in range(-WINDOW, WINDOW + 1))
            if d <= r + MATCH_TOL:
                out.append(r)  # camera sees something tall there too
            else:
                out.append(math.inf)  # nothing tall, so it hit the ground
                dropped += 1
        msg.ranges = out
        self.pubLaser.publish(msg)
        if dropped:
            self.get_logger().info(f'dropped {dropped} ground hits', throttle_duration_sec=2.0)

    def on_depthscan(self, msg):
        self.depth = msg


def main():
    rclpy.init()
    rclpy.spin(ScanFilter())
