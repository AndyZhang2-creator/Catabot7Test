import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Temperature
from stereo_msgs.msg import DisparityImage
from cv_bridge import CvBridge
import math
import cv2
import numpy as np
from collections import deque
from yolo_msgs.msg import DetectionArray  # Replace with the correct message import
import time
from std_msgs.msg import Float32MultiArray

STATE_PREFIX = 8
OBJ_STRIDE = 7

# ----------------------------------------------------------------------------
# Math notes (audited 2026-05-13)
#
# Depth (pin-hole stereo, rectified): Z = f_px * B / disparity_px
#   f_px  = horizontal focal length in pixels of the left camera (NOT the
#           DisparityImage.f field, which is currently hard-coded to 2320 by
#           disparity_node.py and is wrong for this 800x600 IMX219). We read
#           fx from /left/camera/camera_info.
#   B     = stereo baseline in metres. We take the larger of
#           DisparityImage.t (currently 0.06 m, set by disparity_node.py) and
#           the value derived from the rectified P matrix of the right camera
#           (P[0,3] = -fx*B). On this rig both give ~0.06 m.
#
# Horizontal angle of a pixel column x (radians, +ve to the right):
#   angle(x) = atan((x - cx) / fx)
#
# Lateral offset (metres) of a point at depth Z and horizontal angle a:
#   lateral = Z * tan(a)  =  Z * (x - cx) / fx
#
# Object width (metres) at depth Z spanning [xmin, xmax]:
#   W = Z * (xmax - xmin) / fx
#
# Disparity inside the bbox: we use the MEDIAN of valid (>0, non-NaN, within
# [min_disparity, max_disparity]) pixels. Mean/max are dominated by speckle.
# ----------------------------------------------------------------------------


class LeftAndDisparityViewer(Node):
    def __init__(self):
        super().__init__('left_and_disparity_viewer')

        self.pub = self.create_publisher(Float32MultiArray, "/output/vec", 10)

        # Disparity subscriber (direct — no left/disparity time-sync).
        # disparity_node.py copies the LEFT frame's header onto every
        # DisparityImage, so /disparity already carries the left timestamp.
        # The old code re-synced /disparity against /left/camera/image_raw with
        # an ApproximateTimeSynchronizer (queue=5, slop=3 s) but never used the
        # raw left frame for anything. That sync stage only added latency, CPU,
        # and frame drops (it had to find a left frame within 3 s of each
        # disparity msg). Subscribing to /disparity directly is exact and
        # cheaper. (2026-06-23)
        self.create_subscription(
            DisparityImage,
            '/disparity',
            self.disparity_callback,
            10
        )

        self.br = CvBridge()

        # --- Camera intrinsics ---------------------------------------------
        # Defaults from /home/catabot-7/.ros/camera_info/imx219__*_800x600.yaml
        # (raw, unrectified K matrix of the left camera). Disparity is computed
        # on the raw images by disparity_node.py, so we use the raw K here.
        # These are overwritten as soon as the first CameraInfo arrives.
        self.fx = 541.08816
        self.fy = 542.11472
        self.cx = 388.98497
        self.cy = 298.756
        self.img_w = 800
        self.img_h = 600
        self.cam_info_ready = False
        self.create_subscription(
            CameraInfo,
            '/left/camera/camera_info',
            self.camera_info_callback,
            10
        )

        # Stereo baseline (m). disparity_node.py publishes 0.06 in
        # DisparityImage.t; we trust it as the physical baseline but clamp
        # to a sane range so a missing value can't poison depth.
        self.baseline_default = 0.06

        # Collision logic thresholds (m)
        self.collide_depth_thresh = 6.0   # nearer than this => check lateral
        self.collide_lateral_thresh = 0.4

        self.get_logger().info('image_sub_sync up: fx={:.2f} cx={:.2f} (defaults, awaiting CameraInfo)'.format(self.fx, self.cx))

        # YOLO detection subscriber. We buffer recent messages and match the
        # one nearest to each disparity frame's stamp (within max_age). YOLO
        # publishes much slower (~0.6 Hz) than disparity (~15 Hz), so the
        # buffer lets us reuse a single detection across many disparity frames
        # without overshooting into stale data if YOLO drops out.
        self.create_subscription(
            DetectionArray,
            '/yolo/detections',
            self.detections_callback,
            10
        )
        self.detections_buffer = deque(maxlen=10)
        self.detections_max_age_sec = 2.0

        # GPS from mavlink_gps_node — [lat, lon, alt, heading, speed, fix_type, sats]
        # Defaults to all zeros until a fix is received
        self.latest_gps = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.create_subscription(
            Float32MultiArray,
            '/mavlink/gps',
            self.gps_callback,
            10
        )

        # Atlas EZO-RTD temperature probe. /output/vec index 7 is Celsius.
        self.latest_rtd_temp_c = math.nan
        self.create_subscription(
            Temperature,
            '/atlas/rtd/temperature',
            self.rtd_callback,
            10
        )

    # ------------------------------------------------------------------
    def camera_info_callback(self, msg):
        # K = [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        try:
            k = msg.k
            if k[0] > 0.0 and k[4] > 0.0:
                self.fx = float(k[0])
                self.fy = float(k[4])
                self.cx = float(k[2])
                self.cy = float(k[5])
            if msg.width > 0 and msg.height > 0:
                self.img_w = int(msg.width)
                self.img_h = int(msg.height)
            if not self.cam_info_ready:
                self.get_logger().info(
                    'CameraInfo received: fx={:.2f} fy={:.2f} cx={:.2f} cy={:.2f} ({}x{})'
                    .format(self.fx, self.fy, self.cx, self.cy, self.img_w, self.img_h)
                )
                self.cam_info_ready = True
        except Exception as e:
            self.get_logger().warn('bad CameraInfo: {}'.format(e))

    def gps_callback(self, msg):
        if len(msg.data) == 7:
            self.latest_gps = list(msg.data)

    def rtd_callback(self, msg):
        self.latest_rtd_temp_c = float(msg.temperature)

    @staticmethod
    def _stamp_to_ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def detections_callback(self, msg):
        self.detections_buffer.append((self._stamp_to_ns(msg.header.stamp), msg))

    def _match_detections(self, disp_stamp):
        """Return (detections_msg, age_sec) for the YOLO message whose stamp is
        nearest this disparity stamp, or (None, None) if none within max_age."""
        if not self.detections_buffer:
            return None, None
        target_ns = self._stamp_to_ns(disp_stamp)
        max_age_ns = int(self.detections_max_age_sec * 1e9)
        best = None
        best_dt = max_age_ns + 1
        for ts, msg in self.detections_buffer:
            dt = abs(target_ns - ts)
            if dt < best_dt:
                best_dt = dt
                best = msg
        if best is None:
            return None, None
        return best, best_dt / 1e9

    # ------------------------------------------------------------------
    def disparity_callback(self, disparity_msg):
        # State always occupies indices 0-7 so consumers can parse regardless
        # of how many objects are detected this frame:
        # [lat, lon, alt, heading, speed, fix_type, sats, rtd_temp_c]
        dataArray = list(self.latest_gps)
        dataArray.append(float(self.latest_rtd_temp_c))

        start_time = time.process_time()

        # --- Effective intrinsics this frame -------------------------------
        fx = self.fx
        cx = self.cx

        # Baseline: prefer DisparityImage.t if it looks physical (1mm..1m).
        T = float(disparity_msg.t) if disparity_msg.t else 0.0
        baseline = T if 0.001 <= abs(T) <= 1.0 else self.baseline_default

        # Valid disparity bounds from the message (StereoBM publishes these).
        d_min = float(disparity_msg.min_disparity) if disparity_msg.min_disparity > 0 else 1.0
        d_max = float(disparity_msg.max_disparity) if disparity_msg.max_disparity > 0 else 1e6
        if d_min < 1.0:
            d_min = 1.0  # avoid div-by-zero / infinite depth

        # --- Decode disparity image ----------------------------------------
        disparity_raw = self.br.imgmsg_to_cv2(disparity_msg.image, desired_encoding='passthrough')
        disparity_image = np.nan_to_num(disparity_raw, nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
        dh, dw = disparity_image.shape[:2]

        # --- Iterate detections --------------------------------------------
        matched, det_age = self._match_detections(disparity_msg.header.stamp)
        if matched is not None:
            detections = matched.detections
            for obj in detections:
                # YOLO bbox in pixels of the input image (yolo_ros rescales
                # back to the source image dimensions).
                x_center = float(obj.bbox.center.position.x)
                y_center = float(obj.bbox.center.position.y)
                width = float(obj.bbox.size.x)
                height = float(obj.bbox.size.y)

                # If the YOLO image is a different size than our disparity
                # image, rescale (defensive — yolo_ros normally outputs in
                # source dims so sx=sy=1).
                sx = dw / float(self.img_w) if self.img_w > 0 else 1.0
                sy = dh / float(self.img_h) if self.img_h > 0 else 1.0
                x_center *= sx
                y_center *= sy
                width *= sx
                height *= sy

                xmin = int(max(0, x_center - width / 2.0))
                ymin = int(max(0, y_center - height / 2.0))
                xmax = int(min(dw, x_center + width / 2.0))
                ymax = int(min(dh, y_center + height / 2.0))
                if xmax <= xmin or ymax <= ymin:
                    continue

                # --- Disparity stats in ROI ----------------------------
                roi = disparity_image[ymin:ymax, xmin:xmax]
                valid_mask = np.isfinite(roi) & (roi >= d_min) & (roi <= d_max)
                valid = roi[valid_mask]
                if valid.size >= 4:
                    disp_value = float(np.median(valid))
                    depth = (fx * baseline) / disp_value
                else:
                    disp_value = 0.0
                    depth = 0.0  # fallback if no valid disparity

                # --- Angles (radians, +ve = right of optical axis) -----
                angleX     = math.atan((x_center - cx) / fx)
                angleLeft  = math.atan((xmin     - cx) / fx)
                angleRight = math.atan((xmax     - cx) / fx)

                # ObjSide: 1 = object is to the right of image centre,
                #          0 = to the left, 0.5 = straddling centre.
                if xmin >= cx:
                    ObjSide = 1.0
                elif xmax <= cx:
                    ObjSide = 0.0
                else:
                    ObjSide = 0.5

                # Object width in metres (small-angle valid, exact for
                # fronto-parallel object): W = Z * (xmax - xmin) / fx
                if depth > 0.0:
                    ObjWidth = depth * (xmax - xmin) / fx
                else:
                    ObjWidth = 0.0

                # --- Collision check (lateral in metres) ---------------
                if depth > 0.0 and depth < self.collide_depth_thresh:
                    # Lateral offset of the bbox CENTRE at this depth.
                    lateral = abs(depth * math.tan(angleX))
                    # Object also "collides" if the bbox straddles the
                    # optical axis even though its centre is offset.
                    straddles = (xmin <= cx <= xmax)
                    if straddles or lateral <= self.collide_lateral_thresh:
                        collide = 1.0
                    else:
                        collide = 0.0
                elif depth <= 0.0:
                    # No depth estimate -> mark as unknown/far.
                    collide = 3.0
                else:
                    collide = 3.0

                # Add to data array. Downstream obstacle_publisher.py depends
                # on objects remaining 7 floats wide after the fixed prefix.
                dataArray.append(float(depth))
                dataArray.append(float(angleX))
                dataArray.append(float(ObjWidth))
                dataArray.append(float(collide))
                dataArray.append(float(ObjSide))
                dataArray.append(float(angleLeft))
                dataArray.append(float(angleRight))

        # Publish Float32MultiArray
        msg = Float32MultiArray()
        msg.data = dataArray
        self.pub.publish(msg)

        end_time = time.process_time()
        # Throttle log to once per ~2s to avoid flooding.
        now = time.monotonic()
        if not hasattr(self, '_last_log') or now - self._last_log > 2.0:
            n_obj = (len(dataArray) - STATE_PREFIX) // OBJ_STRIDE
            yolo_age = 'none' if det_age is None else '{:.2f}s'.format(det_age)
            rtd = 'nan' if math.isnan(self.latest_rtd_temp_c) else '{:.2f}C'.format(self.latest_rtd_temp_c)
            self.get_logger().info(
                'pub {} obj(s); yolo_age={}; rtd={}; fx={:.1f} cx={:.1f} B={:.3f}m proc={:.1f}ms'
                .format(n_obj, yolo_age, rtd, fx, cx, baseline, (end_time - start_time) * 1000.0)
            )
            self._last_log = now


def main(args=None):
    rclpy.init(args=args)
    node = LeftAndDisparityViewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
