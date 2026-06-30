import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from stereo_msgs.msg import DisparityImage
from cv_bridge import CvBridge
import math
import cv2
import numpy as np
from message_filters import Subscriber, ApproximateTimeSynchronizer
from yolo_msgs.msg import DetectionArray  # Replace with the correct message import
import time
#from std_msgs.msg import Float32MultiArray

class LeftAndDisparityViewer(Node):
    def __init__(self):
        super().__init__('left_and_disparity_viewer')

        # Subscribers for image and disparity
        self.left_sub = Subscriber(self, Image, '/left/camera/image_raw')
        self.disparity_sub = Subscriber(self, DisparityImage, '/disparity')
       # self.pub = self.create_publisher(Float32MultiArray, "/output/vec", 10)
       
        # Time synchronizer for image + disparity
        self.ts = ApproximateTimeSynchronizer(
            [self.left_sub, self.disparity_sub],
            queue_size=5,
            slop=3
        )
        self.ts.registerCallback(self.synced_callback)

        self.br = CvBridge()
        
        # Stereo camera params (tune these)
        self.focal_length = 2320.0
        self.baseline = 0.06

        self.get_logger().info('Left and Disparity Viewer initialized.')\
         # YOLO detection subscriber (not time-synced)
       
        
        self.create_subscription(
            DetectionArray,  # Replace with actual type
            '/yolo/detections',
            self.detections_callback,
            10
        )
        self.latest_detections = None
        

    def detections_callback(self, msg):
        self.latest_detections = msg
        print("receiving yolo")

    def synced_callback(self, left_msg, disparity_msg):
        print("image callback")
        dataArray = []
        
        start_time = time.process_time()

        # Convert ROS images to OpenCV format
        left_image = self.br.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')
        disparity_raw = self.br.imgmsg_to_cv2(disparity_msg.image, desired_encoding='passthrough')

        # Clean up disparity values
        disparity_image = np.nan_to_num(disparity_raw, nan=0.0, posinf=0.0, neginf=0.0)

        # Normalize disparity image
        disp_normalized = cv2.normalize(disparity_image, None, 0, 255, cv2.NORM_MINMAX)
        disp_uint8 = disp_normalized.astype(np.uint8)
        disp_color = cv2.applyColorMap(disp_uint8, cv2.COLORMAP_JET)

        # Resize for display
        left_resized = cv2.resize(left_image, (640, 480))
     
        disp_resized = cv2.resize(disp_color, (640, 480))
        
        # --- YOUR ORIGINAL DETECTION DRAWING LOGIC ---
        if self.latest_detections:
            detections = self.latest_detections.detections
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
                disparity_array = np.array(disparity_image, dtype = np.float32)
                roi_disparity = disparity_array[ymin : ymax, xmin : xmax]
                valid_disparities = roi_disparity[roi_disparity > 0]
                if valid_disparities.size > 0:
                    disp_value = np.max(valid_disparities)
                    print ("disparity is")
                    print(disp_value)
                else:
                    print("no disp value")
                


                
                depth = (self.focal_length * self.baseline) / disp_value
                depth_text = f"{depth:.2f}m"
            
                angleX = 180/math.pi*math.atan((x_center-1639.5)/2216.33)

                # Draw bounding box and label
                cv2.rectangle(left_resized, (xmin, ymin), (xmax, ymax), (0, 255, 0), 2)
                label = f"{class_name} ({confidence}%) {depth_text}"
                cv2.putText(left_resized, label, (xmin, ymin - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                            
                #making the array
                
                
                dataArray.append(float(depth))
                dataArray.append(float(angleX))
                
        # --- END OF DETECTION DRAWING ---

        # Show combined view
       # msg = Float32MultiArray
       # msg.data = dataArray
       # self.pub.publish(dataArray)
        combined = cv2.hconcat([left_resized, disp_resized])
        cv2.imshow("Left Image | Disparity Map", combined)
        cv2.waitKey(1)

        end_time = time.process_time()
        print("Processing time: {:.3f} sec".format(end_time - start_time))
        self.latest_detections = False

def main(args=None):
    rclpy.init(args=args)
    node = LeftAndDisparityViewer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

