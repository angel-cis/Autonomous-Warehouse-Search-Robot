import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from cv_bridge import CvBridge
from ultralytics import YOLO
    


class PersonDetector(Node):

    def __init__(self):
        super().__init__('person_detector')

        self.frame_count = 0
        self.bridge = CvBridge()
        self.model = YOLO('yolo26n.pt')

        self.image_sub = self.create_subscription(
            Image,
            '/rgbd_camera/image',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('Person detector started')

    def image_callback(self, msg):
        self.frame_count += 1

        frame = self.bridge.imgmsg_to_cv2(#Converts ROS img to openCv img
            msg, desired_encoding='bgr8'
        )

        results = self.model.predict(#Run YOLO detecting only people
            source=frame, 
            classes=[0], 
            conf=0.5,
            imgsz=320,
            verbose=False
        )

        for box in results[0].boxes:
            confidence = float(box.conf[0])
            x1,y1,x2,y2 = box.xyxy[0].tolist()

            self.get_logger().info(
                f'Person detected! '
                f'Confidence: {confidence:.2f}, '
                f'Box: ({x1:.0f}, {y1:.0f}) '
                f'to ({x2:.0f}, {y2:.0f})'
            )

        if self.frame_count % 30 == 0:
            self.get_logger().info(
                f'Processed {self.frame_count} frames'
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