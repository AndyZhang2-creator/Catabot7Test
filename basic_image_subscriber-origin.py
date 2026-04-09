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

        # Subscribe to left camera and disparity map (DisparityImage)
        self.left_sub = Subscriber(self, Image, '/left/camera/image_raw')
        self.disparity_sub = Subscriber(self, DisparityImage, '/disparity')
        self.yolo_sub = Subscriber(self, DetectionArray, '/yolo/detections')
    
    
        # Time synchronizer (adjust slop if needed)
        #self.ts = ApproximateTimeSynchronizer(
        #    [self.left_sub, self.disparity_sub, self.yolo_sub],
        #    queue_size=10,
        #    slop=0.3  # increase if needed for loose sync
        #)
        self.ts = ApproximateTimeSynchronizer(
            [self.left_sub, self.yolo_sub],
            queue_size=10,
            slop=10  # increase if needed for loose sync
        )
        self.ts.registerCallback(self.synced_callback)

        self.br = CvBridge()

        self.get_logger().info('LeftAndDisparitySubscriber initialized.')

    #def synced_callback(self, left_msg, disparity_msg, yolo_msg):
    def synced_callback(self, left_msg, yolo_msg):
        print("callback start")
        self.get_logger().info('Synchronized left image and disparity map received.')

        # Convert left image
        left_image = self.br.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')

        # Convert disparity image inside DisparityImage.msg
        #disparity_image_msg = disparity_msg.image
        #disparity_image = self.br.imgmsg_to_cv2(disparity_image_msg, desired_encoding='passthrough')

        # Normalize disparity for display
        #disp_normalized = cv2.normalize(disparity_image, None, 0, 255, cv2.NORM_MINMAX)
        #disp_normalized = disp_normalized.astype('uint8')
        #disp_colored = cv2.applyColorMap(disp_normalized, cv2.COLORMAP_JET)
        
        # get yolo detection
        detections = yolo_msg.detections
        for obj in detections:
            x_center = int(obj.bbox.center.position.x)
            y_center = int(obj.bbox.center.position.y)
            width = int(obj.bbox.size.x)
            height = int(obj.bbox.size.y)

            xmin = x_center - width // 2
            ymin = y_center - height // 2
            xmax = x_center + width // 2
            ymax = y_center + height // 2

            class_name = obj.class_name
            confidence = round(obj.score * 100.0, 1)


            cv2.rectangle(left_image, (xmin, ymin), (xmax, ymax), (0, 255, 0), 2)
            # Combine and display
        #combined = cv2.hconcat([left_image, disp_colored])
        #cv2.imshow("Left | Disparity", combined)
        cv2.imshow("Left | Disparity", left_image)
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

