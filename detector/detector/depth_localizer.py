import rclpy
import numpy as np

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray



class DepthLocalizer(Node):
    def __init__(self):
        super().__init__('depth_localizer')

        self.bridge = CvBridge()
        self.depth_image = None
        self.camera_info = None


        ##cam depth Subscriber
        self.create_subscription(
            Image,
            '/rgbd_camera/depth_image',
            self.depth_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            CameraInfo,
            '/rgbd_camera/camera_info',
            self.info_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Detection2DArray,
            '/person_detections',
            self.detection_callback,
            10
        )
        self.get_logger().info('Depth localizer started')


    def depth_callback(self, msg):
        self.depth_image = (
            self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='passthrough'
        ).copy()
        )
    def info_callback(self, msg):
        self.camera_info = msg


    def detection_callback(self, msg):
        if self.depth_image is None or self.camera_info is None:
            return

        depth = self.depth_image
        fx = self.camera_info.k[0]
        fy = self.camera_info.k[4]
        cx = self.camera_info.k[2]
        cy = self.camera_info.k[5]

        if fx == 0 or fy == 0:
            return

        for detection in msg.detections:
            u = detection.bbox.center.position.x
            v = detection.bbox.center.position.y
            # Sample a small central area of the bounding box
            half_width = max(2, int(detection.bbox.size_x * 0.1))
            half_height = max(2, int(detection.bbox.size_y * 0.1))

            x1 = max(0, int(u) - half_width)
            x2 = min(depth.shape[1], int(u) + half_width + 1)
            y1 = max(0, int(v) - half_height)
            y2 = min(depth.shape[0], int(v) + half_height + 1)

            samples = depth[y1:y2, x1:x2]
            valid = samples[
                np.isfinite(samples) & (samples > 0)
            ]

            if valid.size == 0:
                self.get_logger().warn('No valid depth for person')
                continue

            z = float(np.median(valid))

            # Optical camera coordinates:
            # X = right, Y = down, Z = forward
            x = (u - cx) * z / fx
            y = (v - cy) * z / fy

            self.get_logger().info(
                f'Person relative to camera: '
                f'X={x:.2f}m, Y={y:.2f}m, Z={z:.2f}m'
            )



def main(args=None):
    rclpy.init(args=args)
    node = DepthLocalizer()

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