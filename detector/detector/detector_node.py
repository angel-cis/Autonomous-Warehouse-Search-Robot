import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class PersonDetector(Node):

    def __init__(self):
        super().__init__('person_detector')

        self.frame_count = 0

        self.image_sub = self.create_subscription(
            Image,
            '/rgbd_camera/image',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('Person detector started')

    def image_callback(self, msg):
        self.frame_count += 1

        if self.frame_count % 30 == 0:
            self.get_logger().info(
                f'Received {self.frame_count} frames '
                f'({msg.width}x{msg.height}, {msg.encoding})'
            )


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()