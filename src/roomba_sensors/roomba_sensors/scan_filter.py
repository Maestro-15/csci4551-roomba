import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

MIN_RANGE = 0.2   # metres; used measure tool on rviz to get this


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.pub = self.create_publisher(LaserScan, '/scan_filtered', 10)
        self.sub = self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        msg.ranges = [math.inf if r < MIN_RANGE else r for r in msg.ranges]
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(ScanFilter())