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
from std_msgs.msg import Float32MultiArray

class LeftAndDisparityViewer(Node):
    def __init__(self):
        super().__init__('left_and_disparity_viewer')

        # Subscribers for image and disparity
        self.left_sub = Subscriber(self, Image, '/left/camera/image_raw')
        self.disparity_sub = Subscriber(self, DisparityImage, '/disparity')
        self.pub = self.create_publisher(Float32MultiArray, "/output/vec", 10)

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

        self.get_logger().info('Left and Disparity Viewer initialized.')

        # YOLO detection subscriber (not time-synced)
        self.create_subscription(
            DetectionArray,
            '/yolo/detections',
            self.detections_callback,
            10
        )
        self.latest_detections = None

        # GPS from mavlink_gps_node — [lat, lon, alt, heading, speed, fix_type, sats]
        # Defaults to all zeros until a fix is received
        self.latest_gps = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.create_subscription(
            Float32MultiArray,
            '/mavlink/gps',
            self.gps_callback,
            10
        )
        

    def gps_callback(self, msg):
        if len(msg.data) == 7:
            self.latest_gps = list(msg.data)

    def detections_callback(self, msg):
        self.latest_detections = msg
        print("receiving yolo")

    def synced_callback(self, left_msg, disparity_msg):
        print("image callback")
        # GPS always occupies indices 0-6 so the consumer can parse regardless
        # of how many objects are detected this frame
        dataArray = list(self.latest_gps)
        
        start_time = time.process_time()

        # Convert disparity image
        disparity_raw = self.br.imgmsg_to_cv2(disparity_msg.image, desired_encoding='passthrough')

        # Clean up disparity values
        disparity_image = np.nan_to_num(disparity_raw, nan=0.0, posinf=0.0, neginf=0.0)
        
        
        
        if self.latest_detections:
            detections = self.latest_detections.detections
            for obj in detections:
            
                #defines the constants for each yolo box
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
                #disparity and the depth esimation calculations
                disparity_array = np.array(disparity_image, dtype=np.float32)
                roi_disparity = disparity_array[ymin:ymax, xmin:xmax]
                valid_disparities = roi_disparity[roi_disparity > 0]

                if valid_disparities.size > 0:
                    disp_value = np.max(valid_disparities)
                    print("disparity is")
                    print(disp_value)
                    depth = (self.focal_length * self.baseline) / disp_value
                else:
                    print("no disp value")
                    depth = 0.0  # fallback if no valid disparity
                    
                depth_text = f"{depth:.2f}m"
                #solves for the angle
                angleX =  math.atan((x_center-319.5) / 432.46)
                # solvers for the width
                if angleX > 0:
                    ObjSide = 1
                    angle = math.atan((xmin-319.5) / 432.46)
                elif angleX < 0:
                    angle = math.atan((xmax-319.5) / 432.46)
                    ObjSide = 0
                ObjWidth = 2*depth*math.sqrt((math.cos(angleX)**2)/(math.cos(angle)**2) + 1 -2*(math.cos(angleX)*math.cos(angleX-angle)/(math.cos(angle))))
                print(ObjWidth)
                #check for the angle of each side of the box
                angleLeft =  math.atan((xmin-319.5) / 432.46)
                angleRight =  math.atan((xmax-319.5) / 432.46)
                # check if there is and intersections
                #dis_from_center = abs((depth*math.sin(2*angleX))/(2*math.cos(angle)))
                dis_from_center = abs((depth*math.cos(angleX)*math.sin(angle))/(math.cos(angle)))
                if depth < 6:
                    print("distance from center", dis_from_center)
                   # if xmin < 320 and xmax > 320:
                       # collide = 1
                    if dis_from_center > 0.4:
                        collide = 0
                    else:
                        collide = 1
                        
                else:
                    collide = 3
                
                # Add to data array
                dataArray.append(float(depth))
                dataArray.append(float(angleX))
                dataArray.append(float(ObjWidth))
                dataArray.append(float(collide))
                dataArray.append(float(ObjSide))
                dataArray.append(float(angleLeft))
                dataArray.append(float(angleRight))

        # ✅ Create and publish Float32MultiArray correctly
        msg = Float32MultiArray()
        msg.data = dataArray
        self.pub.publish(msg)

        end_time = time.process_time()
        print("Processing time: {:.3f} sec".format(end_time - start_time))
        self.latest_detections = None


def main(args=None):
    rclpy.init(args=args)
    node = LeftAndDisparityViewer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

