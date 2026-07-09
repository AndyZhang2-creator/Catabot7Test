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
from std_msgs.msg import Float32MultiArray, Float64

STATE_PREFIX = 9
OBJ_STRIDE = 7

# ----------------------------------------------------------------------------
# Math notes (audited 2026-06-30 — RECTIFIED pipeline)
#
# disparity_node.py now STEREO-RECTIFIES both images before StereoBM, so the
# disparity map lives in the rectified-left frame and disparity -> 0 at infinity.
# Two image frames are in play and must not be mixed:
#   * RAW-left frame  : the YOLO boxes (YOLO runs on /left/camera/image_raw) and
#                       the raw left intrinsics fx_raw=K[0], cx_raw=K[2].
#   * RECTIFIED frame : the /disparity map and the rectified intrinsics
#                       fx_rect=P[0,0]~=574.107, cx_rect=P[0,2]~=417.638.
#
# Depth (pin-hole stereo, rectified): Z = fx_rect * B / disparity_px
#   fx_rect = DisparityImage.f (disparity_node sets it to P_left[0,0]); fall
#             back to our cached P_left[0,0] if the field is missing.
#   B       = DisparityImage.t = -P_right[0,3]/P_right[0,0] ~= 0.05898 m.
#   NO disparity-offset term is needed because the images are rectified. On raw
#   images depth would saturate near fx*B/(cx_L - cx_R) ~= 3 m — that was the bug.
#   The ROI must be sampled at the RECTIFIED location of the box, so we map the
#   raw YOLO box into the rectified frame (cv2.undistortPoints with the left
#   K,D,R,P) before indexing /disparity. See _raw_to_rect.
#
# Bearing / width / lateral are computed in the RECTIFIED-left frame too (using
# the rectified box from _raw_to_rect and rectified intrinsics), so the whole
# per-object vector is internally consistent with the rectified depth. A
# raw-frame bearing would be offset ~2.4 deg by the left camera's rectification
# rotation, biasing lateral by ~0.25 m at 6 m (vs the 0.4 m collision gate):
#   angle(x) = atan((x_rect - cx_rect) / fx_rect)       # radians, +ve right
#   lateral  = Z * tan(angle) = Z * (x_rect - cx_rect) / fx_rect
#   W        = Z * (xmax_rect - xmin_rect) / fx_rect     # object width, metres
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
        # Disparity is computed on RECTIFIED images by disparity_node.py, so
        # depth uses the RECTIFIED focal (P[0,0]) and the disparity map lives in
        # the rectified-left frame. YOLO still runs on the RAW left image, so its
        # boxes are mapped raw->rectified (see _raw_to_rect) before indexing the
        # disparity map AND before computing bearings/widths, so the whole
        # per-object vector lives in the rectified frame.
        # Defaults below come from
        # /home/catabot-7/.ros/camera_info/imx219__*_80000_*_800x600.yaml (left)
        # and are overwritten as soon as the first CameraInfo arrives.
        self.fx_raw = 541.08816
        self.fy_raw = 542.11472
        self.cx_raw = 388.98497
        self.cy_raw = 298.756
        self.fx_rect = 574.10668    # P_left[0,0]
        self.cx_rect = 417.63829    # P_left[0,2]
        # Raw left K, D and the left rectification R, P — used to map raw YOLO
        # box pixels into the rectified frame via cv2.undistortPoints.
        self.K_l = np.array([[541.08816, 0.0, 388.98497],
                             [0.0, 542.11472, 298.756],
                             [0.0, 0.0, 1.0]], dtype=np.float64)
        self.D_l = np.array([-0.008823, 0.021767, -0.000008, 0.001528, 0.0],
                            dtype=np.float64)
        self.R_l = np.array([[0.99910459, 0.00522773, -0.04198446],
                             [-0.00525553, 0.99998604, -0.00055172],
                             [0.04198099, 0.00077188, 0.99911811]], dtype=np.float64)
        self.P_l = np.array([[574.10668, 0.0, 417.63829, 0.0],
                             [0.0, 574.10668, 296.42923, 0.0],
                             [0.0, 0.0, 1.0, 0.0]], dtype=np.float64)
        self.img_w = 800
        self.img_h = 600
        self.cam_info_ready = False
        self.create_subscription(
            CameraInfo,
            '/left/camera/camera_info',
            self.camera_info_callback,
            10
        )

        # Stereo baseline (m). disparity_node.py publishes the rectified
        # baseline -P_right[0,3]/P_right[0,0] (~0.05898) in DisparityImage.t; we
        # trust it but clamp to a sane range so a missing value can't poison depth.
        self.baseline_default = 0.05898

        # Collision logic thresholds (m)
        self.collide_depth_thresh = 6.0   # nearer than this => check lateral
        self.collide_lateral_thresh = 0.4

        self.get_logger().info('image_sub_sync up: fx_raw={:.2f} cx_raw={:.2f} fx_rect={:.2f} (defaults, awaiting CameraInfo)'.format(self.fx_raw, self.cx_raw, self.fx_rect))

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

        # Atlas EZO-DO dissolved oxygen probe (atlas_do_node.py).
        # /output/vec index 8 is mg/L.
        self.latest_do_mgl = math.nan
        self.create_subscription(
            Float64,
            '/atlas/do/dissolved_oxygen',
            self.do_callback,
            10
        )

    # ------------------------------------------------------------------
    def camera_info_callback(self, msg):
        # K = [fx, 0, cx, 0, fy, cy, 0, 0, 1]  (raw, distorted left camera)
        # P = [fx', 0, cx', 0, 0, fy', cy', 0, 0, 0, 1, 0]  (rectified left)
        try:
            k = msg.k
            if k[0] > 0.0 and k[4] > 0.0:
                self.fx_raw = float(k[0])
                self.fy_raw = float(k[4])
                self.cx_raw = float(k[2])
                self.cy_raw = float(k[5])
                self.K_l = np.array(k, dtype=np.float64).reshape(3, 3)
            if len(msg.d) >= 1:
                self.D_l = np.array(msg.d, dtype=np.float64).reshape(-1)
            if len(msg.r) == 9:
                self.R_l = np.array(msg.r, dtype=np.float64).reshape(3, 3)
            if len(msg.p) == 12 and msg.p[0] > 0.0:
                self.P_l = np.array(msg.p, dtype=np.float64).reshape(3, 4)
                self.fx_rect = float(msg.p[0])
                self.cx_rect = float(msg.p[2])
            if msg.width > 0 and msg.height > 0:
                self.img_w = int(msg.width)
                self.img_h = int(msg.height)
            if not self.cam_info_ready:
                self.get_logger().info(
                    'CameraInfo received: fx_raw={:.2f} cx_raw={:.2f} '
                    'fx_rect={:.2f} cx_rect={:.2f} ({}x{})'
                    .format(self.fx_raw, self.cx_raw, self.fx_rect,
                            self.cx_rect, self.img_w, self.img_h)
                )
                self.cam_info_ready = True
        except Exception as e:
            self.get_logger().warn('bad CameraInfo: {}'.format(e))

    def _raw_to_rect(self, pts_xy):
        """Map raw-left pixel coords -> rectified-left pixel coords using the
        left camera's K, D, R, P. Lets raw YOLO boxes index the rectified
        disparity map at the right place. pts_xy: iterable of (x, y)."""
        src = np.asarray(pts_xy, dtype=np.float32).reshape(-1, 1, 2)
        dst = cv2.undistortPoints(src, self.K_l, self.D_l, R=self.R_l, P=self.P_l)
        return dst.reshape(-1, 2)

    def gps_callback(self, msg):
        if len(msg.data) == 7:
            self.latest_gps = list(msg.data)

    def rtd_callback(self, msg):
        self.latest_rtd_temp_c = float(msg.temperature)

    def do_callback(self, msg):
        self.latest_do_mgl = float(msg.data)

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
        # State always occupies indices 0-8 so consumers can parse regardless
        # of how many objects are detected this frame:
        # [lat, lon, alt, heading, speed, fix_type, sats, rtd_temp_c, do_mgl]
        dataArray = list(self.latest_gps)
        dataArray.append(float(self.latest_rtd_temp_c))
        dataArray.append(float(self.latest_do_mgl))

        start_time = time.process_time()

        # --- Effective intrinsics this frame -------------------------------
        # Everything is in the RECTIFIED-left frame (disparity is computed on
        # rectified images). Depth/geometry focal = DisparityImage.f (==
        # P_left[0,0]); principal point cx_rect = P_left[0,2]. Raw YOLO boxes are
        # mapped into this frame by _raw_to_rect before any geometry is computed.
        fx_depth = float(disparity_msg.f) if disparity_msg.f and disparity_msg.f > 0 else self.fx_rect
        cx_rect = self.cx_rect

        # Baseline: prefer DisparityImage.t if it looks physical (1mm..1m).
        T = float(disparity_msg.t) if disparity_msg.t else 0.0
        baseline = T if 0.001 <= abs(T) <= 1.0 else self.baseline_default

        # Valid disparity bounds from the message (StereoBM publishes these).
        d_min = float(disparity_msg.min_disparity) if disparity_msg.min_disparity > 0 else 1.0
        d_max = float(disparity_msg.max_disparity) if disparity_msg.max_disparity > 0 else 1e6
        if d_min < 1.0:
            d_min = 1.0  # avoid div-by-zero / infinite depth

        # Avoid decoding the full disparity image when there is no YOLO work
        # to do. This is a hot path under CPU pressure.
        matched, det_age = self._match_detections(disparity_msg.header.stamp)
        if matched is None or not matched.detections:
            self.pub.publish(Float32MultiArray(data=dataArray))
            now = time.monotonic()
            if not hasattr(self, '_last_log') or now - self._last_log > 2.0:
                age = 'none' if det_age is None else f'{det_age:.2f}s'
                self.get_logger().info(
                    f'pub 0 obj(s) | len={len(dataArray)} | yolo_age={age} | '
                    f'proc={time.process_time() - start_time:.3f}s')
                self._last_log = now
            return

        # --- Decode disparity image ----------------------------------------
        disparity_raw = self.br.imgmsg_to_cv2(disparity_msg.image, desired_encoding='passthrough')
        disparity_image = np.nan_to_num(disparity_raw, nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
        dh, dw = disparity_image.shape[:2]

        # --- Iterate detections --------------------------------------------
        detections = matched.detections
        for obj in detections:
            # YOLO bbox in pixels of the input image (yolo_ros rescales
            # back to the source image dimensions).
            x_center = float(obj.bbox.center.position.x)
            y_center = float(obj.bbox.center.position.y)
            width = float(obj.bbox.size.x)
            height = float(obj.bbox.size.y)

            # If the YOLO image is a different size than our disparity
            # image, rescale (defensive - yolo_ros normally outputs in
            # source dims so sx=sy=1).
            sx = dw / float(self.img_w) if self.img_w > 0 else 1.0
            sy = dh / float(self.img_h) if self.img_h > 0 else 1.0
            x_center *= sx
            y_center *= sy
            width *= sx
            height *= sy

            # Raw-left bbox extents (bearing/width live in the raw frame).
            xmin = max(0.0, x_center - width / 2.0)
            xmax = min(float(dw), x_center + width / 2.0)
            ymin = max(0.0, y_center - height / 2.0)
            ymax = min(float(dh), y_center + height / 2.0)
            if xmax <= xmin or ymax <= ymin:
                continue

            # --- Disparity stats in ROI (RECTIFIED frame) ----------
            # Disparity is computed on the rectified images, so map the raw
            # YOLO box into the rectified frame before indexing it (the two
            # frames differ by ~28 px here). Use the axis-aligned bound of the
            # mapped corners.
            rc = self._raw_to_rect([(xmin, ymin), (xmax, ymin),
                                    (xmax, ymax), (xmin, ymax),
                                    (x_center, y_center)])
            corners = rc[:4]
            rxc = float(rc[4, 0])                       # rectified box centre x
            rxminf = float(corners[:, 0].min())         # rectified extents (float)
            rxmaxf = float(corners[:, 0].max())
            rxmin = int(max(0, math.floor(rxminf)))
            rxmax = int(min(dw, math.ceil(rxmaxf)))
            rymin = int(max(0, math.floor(float(corners[:, 1].min()))))
            rymax = int(min(dh, math.ceil(float(corners[:, 1].max()))))
            if rxmax <= rxmin or rymax <= rymin:
                continue

            roi = disparity_image[rymin:rymax, rxmin:rxmax]
            valid_mask = np.isfinite(roi) & (roi >= d_min) & (roi <= d_max)
            valid = roi[valid_mask]
            if valid.size >= 4:
                disp_value = float(np.median(valid))
                depth = (fx_depth * baseline) / disp_value
            else:
                disp_value = 0.0
                depth = 0.0  # fallback if no valid disparity

            # --- Angles (radians, +ve = right of optical axis) -----
            # RECTIFIED-left frame, consistent with depth. Using the raw-frame
            # bearing here would be offset ~2.4 deg by the left camera's
            # rectification rotation, making lateral (= depth*tan) inconsistent
            # with the rectified depth.
            angleX     = math.atan((rxc    - cx_rect) / fx_depth)
            angleLeft  = math.atan((rxminf - cx_rect) / fx_depth)
            angleRight = math.atan((rxmaxf - cx_rect) / fx_depth)

            # ObjSide: 1 = object is to the right of image centre,
            #          0 = to the left, 0.5 = straddling centre.
            if rxminf >= cx_rect:
                ObjSide = 1.0
            elif rxmaxf <= cx_rect:
                ObjSide = 0.0
            else:
                ObjSide = 0.5

            # Object width in metres (small-angle valid, exact for
            # fronto-parallel object): W = Z * (rxmax - rxmin) / fx_rect
            if depth > 0.0:
                ObjWidth = depth * (rxmaxf - rxminf) / fx_depth
            else:
                ObjWidth = 0.0

            # --- Collision check (lateral in metres) ---------------
            if depth > 0.0 and depth < self.collide_depth_thresh:
                # Lateral offset of the bbox CENTRE at this depth.
                lateral = abs(depth * math.tan(angleX))
                # Object also "collides" if the bbox straddles the
                # optical axis even though its centre is offset.
                straddles = (rxminf <= cx_rect <= rxmaxf)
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
            do = 'nan' if math.isnan(self.latest_do_mgl) else '{:.2f}mg/L'.format(self.latest_do_mgl)
            self.get_logger().info(
                'pub {} obj(s); yolo_age={}; rtd={}; do={}; fx_rect={:.1f} cx_rect={:.1f} B={:.4f}m proc={:.1f}ms'
                .format(n_obj, yolo_age, rtd, do, fx_depth, cx_rect, baseline, (end_time - start_time) * 1000.0)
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
