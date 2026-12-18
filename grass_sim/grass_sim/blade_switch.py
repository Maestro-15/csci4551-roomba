import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8


class BladeSwitch(Node):
    """Publish the mower's selected grass-cutting level.

    Levels: 0 = off, 1 = high, 2 = medium, 3 = low.
    """

    def __init__(self):
        super().__init__('blade_switch')
        self.declare_parameter('level', 0)
        self.publisher = self.create_publisher(Int8, '/mower/cut_state', 10)
        self.timer = self.create_timer(0.2, self.publish_level)
        self.get_logger().info('Blade switch ready; level 0 means blade off.')

    def publish_level(self):
        raw_level = int(self.get_parameter('level').value)
        level = max(0, min(3, raw_level))
        if level != raw_level:
            self.get_logger().warn(
                f'Cut level {raw_level} is outside 0..3; publishing {level}.'
            )
        msg = Int8()
        msg.data = level
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BladeSwitch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
