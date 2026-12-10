import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from cv_bridge import CvBridge
from ultralytics import YOLO
from vision_msgs.msg import (
    Detection2DArray,
    Detection2D,
    ObjectHypothesisWithPose
)
    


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
        self.bridge = CvBridge()
        self.model = YOLO('yolo26n.pt')

        self.image_sub = self.create_subscription(
            Image,
            '/rgbd_camera/image',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.detection_pub = self.create_publisher(
            Detection2DArray,
            '/people/detections',
            10
        )

        self.get_logger().info('Person detector started')

    def image_callback(self, msg):
        """
        Count frames and log one line for every 30.

        This only shows that the camera topic is live. The image itself is
        not used yet.
        """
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

        detection_array =Detection2DArray()
        detection_array.header = msg.header

        for box in results[0].boxes:
            confidence = float(box.conf[0])
            x1,y1,x2,y2 = box.xyxy[0].tolist()

            # making ros2 detection
            detection = Detection2D()
            detection.header = msg.header

            # convert yolo box to center coords
            detection.bbox.center.position.x = (x1 + x2) / 2.0
            detection.bbox.center.position.y = (y1 + y2) / 2.0
            detection.bbox.center.theta = 0.0

            detection.bbox.size_x = x2 - x1
            detection.bbox.size_y = y2 - y1

            
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = 'person'
            hypothesis.hypothesis.score = confidence

            detection.results.append(hypothesis)

            # add peerson to detection array
            detection_array.detections.append(detection)



            # self.get_logger().info(
            #     f'Person detected! '
            #     f'Confidence: {confidence:.2f}, '
            #     f'Box: ({x1:.0f}, {y1:.0f}) '
            #     f'to ({x2:.0f}, {y2:.0f})'
            # )

        # if self.frame_count % 30 == 0:
        #     self.get_logger().info(
        #         f'Processed {self.frame_count} frames'
        #     )

        self.detection_pub.publish(detection_array)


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