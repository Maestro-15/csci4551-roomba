import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class SlamPoseRelay(Node):

    def __init__(self):
        super().__init__('slam_pose_relay')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        pings_per_sec = self.declare_parameter('rate', 20.0).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Odometry, '/grass/robot_pose', 10)
        self.create_timer(1.0 / pings_per_sec, self.publish)

    def publish(self):
        # basically asking the mower wya on the map rn
        if not self.tf_buffer.can_transform(self.map_frame, self.base_frame, Time()):
            # no pose yet so just try again next tick
            self.get_logger().info(
                f'Waiting for {self.map_frame} -> {self.base_frame}...',
                throttle_duration_sec=5)
            return
        wya = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())

        # keep the time slam saw u even if we send this a bit later
        grass_update = Odometry()
        grass_update.header.stamp = wya.header.stamp
        grass_update.header.frame_id = self.map_frame
        grass_update.child_frame_id = self.base_frame

        # the grass needs to know where u are and which way ur facing
        spot = wya.transform.translation
        pose = grass_update.pose.pose
        pose.position.x = spot.x
        pose.position.y = spot.y
        pose.position.z = spot.z
        pose.orientation = wya.transform.rotation
        self.pub.publish(grass_update)


def main(args=None):
    rclpy.init(args=args)
    node = SlamPoseRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
