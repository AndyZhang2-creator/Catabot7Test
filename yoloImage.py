import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from yolo_msgs.msg import DetectionArray
from stereo_msgs.msg import DisparityImage
from cv_bridge import CvBridge
import cv2

from message_filters import Subscriber, ApproximateTimeSynchronizer


class LeftAndDisparitySubscriber(Node):
    def __init__(self):
        super().__init__('left_and_disparity_subscriber')

        # Subscribe to left camera and yolo detections
        self.left_sub = Subscriber(self, Image, '/left/camera/image_raw')
        self.yolo_sub = Subscriber(self, DetectionArray, '/yolo/detections')

        # Synchronize left image and yolo detections loosely
        self.ts = ApproximateTimeSynchronizer(
            [self.left_sub, self.yolo_sub],
            queue_size=10,
            slop=10.0  # increase if needed for loose sync
        )
        self.ts.registerCallback(self.synced_callback)

        self.br = CvBridge()
        self.get_logger().info('LeftAndDisparitySubscriber initialized.')

    def camera_callback(self, msg):
        print("camera received")

    def yolo_callback(self, msg):
        print("yolo received")

    def synced_callback(self, left_msg, yolo_msg):
        print("callback start")
        self.get_logger().info('Synchronized left image and yolo detection received.')

        # Convert left image
        left_image = self.br.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')

        # Get YOLO detections
        detections = yolo_msg.detections
        for obj in detections:
            x_pos = obj.bbox.center.position.x
            y_pos = obj.bbox.center.position.y
            x_size = obj.bbox.size.x
            y_size = obj.bbox.size.y
            class_name = obj.class_name
            score = round(obj.score * 100, 1)

            # Draw bounding box and labels
            top_left = (int(x_pos - x_size / 2), int(y_pos - y_size / 2))
            bottom_right = (int(x_pos + x_size / 2), int(y_pos + y_size / 2))
            label_pos = (top_left[0], top_left[1] + 12)
            score_pos = (top_left[0] + 100, top_left[1] + 12)

            cv2.rectangle(left_image, top_left, bottom_right, (255, 0, 0), 2)
            cv2.putText(left_image, class_name, label_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (225, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(left_image, str(score), score_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (225, 0, 0), 2, cv2.LINE_AA)

        # Show image
        cv2.imshow("Left | Detections", left_image)
        cv2.waitKey(1)

        print("callback end")


def main(args=None):
    rclpy.init(args=args)
    node = LeftAndDisparitySubscriber()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

