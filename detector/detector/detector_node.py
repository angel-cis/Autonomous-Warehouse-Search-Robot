import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class PersonDetector(Node):
    """
    Scaffold for the person detector: it runs no model and publishes nothing.

    For now it only logs that camera frames arrive, on a hard-coded topic; the
    image_topic and model parameters in warehouse.yaml are not read yet.

    When finished, it must publish vision_msgs/Detection2DArray on
    /people/detections, keeping only class "person" (or COCO id "0") above
    min_confidence. Each message must carry its input image's header
    unchanged: person_localizer matches depth and TF by that stamp and frame.
    """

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
        """
        Count frames and log one line for every 30.

        This only shows that the camera topic is live. The image itself is
        not used yet.
        """
        self.frame_count += 1

        if self.frame_count % 30 == 0:
            self.get_logger().info(
                f'Received {self.frame_count} frames '
                f'({msg.width}x{msg.height}, {msg.encoding})'
            )


def main(args=None):
    """
    Run the detector until Ctrl+C.

    rclpy's signal handler may already have shut the context down by then,
    and a second shutdown() raises, so it is only called while ROS is up.
    """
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