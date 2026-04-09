import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from stereo_msgs.msg import DisparityImage
from cv_bridge import CvBridge
import cv2
import numpy as np
from message_filters import Subscriber, ApproximateTimeSynchronizer
import time

class LeftAndDisparityViewer(Node):
    def __init__(self):
        super().__init__('left_and_disparity_viewer')

        # Subscribers
        self.left_sub = Subscriber(self, Image, '/left/camera/image_raw')
        self.disparity_sub = Subscriber(self, DisparityImage, '/disparity')

        # Time synchronizer
        self.ts = ApproximateTimeSynchronizer(
            [self.left_sub, self.disparity_sub],
            queue_size=5,
            slop=0.1
        )
        self.ts.registerCallback(self.synced_callback)

        self.br = CvBridge()
        self.get_logger().info('Left and Disparity Viewer initialized.')

    def synced_callback(self, left_msg, disparity_msg):
        start_time = time.process_time()
        # Convert ROS messages to OpenCV images
        left_image = self.br.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')
        disparity_raw = self.br.imgmsg_to_cv2(disparity_msg.image, desired_encoding='passthrough')

        # Handle invalid values (NaN or inf)
        disparity = np.nan_to_num(disparity_raw, nan=0.0, posinf=0.0, neginf=0.0)

        # Normalize disparity to 8-bit image for visualization
        disp_normalized = cv2.normalize(disparity, None, 0, 255, cv2.NORM_MINMAX)
        disp_uint8 = disp_normalized.astype(np.uint8)
        disp_color = cv2.applyColorMap(disp_uint8, cv2.COLORMAP_JET)
        
        # Resize for display (optional)
        left_resized = cv2.resize(left_image, (640, 480))
        disp_resized = cv2.resize(disp_color, (640, 480))

        # Combine and show
        combined = cv2.hconcat([left_resized, disp_resized])
        cv2.imshow("Left Image | Disparity Map", combined)
        cv2.waitKey(1)
        
        end_time = time.process_time()
        print("time calculated {}".format(end_time-start_time))


def main(args=None):
    rclpy.init(args=args)
    node = LeftAndDisparityViewer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

