#!/usr/bin/env python3
"""
Standalone disparity node for catabot-7.

Replaces stereo_image_proc's heavy debayer pipeline (which was starving on this
Pi) with a lean path: subscribe to /left/camera/image_raw and
/right/camera/image_raw (bgra8, 800x600), convert to mono8, time-synchronise,
STEREO-RECTIFY both frames (cv2.remap with maps built from each camera's
K/D/R/P in CameraInfo), run OpenCV StereoBM on the rectified pair, and publish
stereo_msgs/DisparityImage on /disparity.

Rectification matters for correctness: on the RAW images the left/right
principal points differ by ~10 px, so disparity does not go to zero at infinity
and Z = f*B/d saturates near ~3 m. Rectifying removes that offset (and the ~2
deg inter-camera rotation), so Z = f*B/d holds.

DisparityImage.f and .t are the RECTIFIED focal P_left[0,0] and baseline
-P_right[0,3]/P_right[0,0], derived once both CameraInfos arrive. The node does
not publish until the rectification maps are built (fail-loud, never fail-wrong).
Downstream consumers (image_sub_sync.py, obstacle_publisher.py) must treat the
disparity map as living in the rectified-left frame.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs.msg import Image, CameraInfo
from stereo_msgs.msg import DisparityImage
from cv_bridge import CvBridge
import cv2
import numpy as np


class DisparityNode(Node):
    def __init__(self):
        super().__init__('disparity_node')
        self.bridge = CvBridge()

        # Baseline/focal are derived from the RECTIFIED projection matrices once
        # both CameraInfos arrive (see _try_build_rectify). The parameters below
        # are only fallbacks used for logging before that happens.
        self.declare_parameter('baseline', 0.05898)       # = -P_right[0,3]/P_right[0,0]
        self.declare_parameter('fallback_focal', 574.107) # = P_left[0,0]
        self._baseline = float(self.get_parameter('baseline').value)
        self._focal = float(self.get_parameter('fallback_focal').value)

        # Stereo rectification state. Disparity is computed on RECTIFIED images
        # so that Z = f*B/d holds with NO disparity-at-infinity offset (the raw
        # left/right principal points differ by ~10 px, which made raw-image
        # depth saturate at ~3 m). Maps are built from the left+right CameraInfo
        # (K, D, R, P) the first time both arrive.
        self._left_rect = None     # (K, D, R, P) np arrays, left camera
        self._right_rect = None    # (K, D, R, P) np arrays, right camera
        self._img_size = None      # (width, height)
        self._maps_ready = False
        self._mapLx = self._mapLy = self._mapRx = self._mapRy = None
        self._warned_no_maps = False

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.left_sub = Subscriber(self, Image, '/left/camera/image_raw', qos_profile=qos)
        self.right_sub = Subscriber(self, Image, '/right/camera/image_raw', qos_profile=qos)
        # slop bumped 0.3 -> 1.5 s on 2026-05-18 (audit P3): left/right
        # cameras free-run independently and arrival-order pairs drift up
        # to ~1.6 s on this Pi under load. Boat speed ~1 m/s, so 1.5 s of
        # stale stereo is still well under the typical detection range.
        #
        # queue_size raised 10 -> 30 on 2026-06-23: ApproximateTime picks the
        # *closest* pair it can find within its buffers, so a deeper queue lets
        # it match tighter pairs at the SAME slop instead of settling for a
        # near-the-edge match. The actual per-pair left/right stamp delta is
        # now logged (see report()) so slop can be tightened with real data
        # once CPU load (the root cause of the drift) is reduced.
        self.sync = ApproximateTimeSynchronizer(
            [self.left_sub, self.right_sub], queue_size=30, slop=1.5
        )
        self.sync.registerCallback(self.cb)

        # Full intrinsics + rectification from BOTH cameras (K, D, R, P), used
        # to build the stereo rectification maps.
        self.create_subscription(CameraInfo, '/left/camera/camera_info',
                                 self._on_left_caminfo, 10)
        self.create_subscription(CameraInfo, '/right/camera/camera_info',
                                 self._on_right_caminfo, 10)

        self.pub = self.create_publisher(DisparityImage, '/disparity', 5)

        # StereoBM tuned for 800x600 small-baseline cheap stereo
        self.bm = cv2.StereoBM_create(numDisparities=64, blockSize=15)
        self.bm.setMinDisparity(0)
        self.bm.setTextureThreshold(10)
        self.bm.setUniquenessRatio(10)
        self.bm.setSpeckleWindowSize(100)
        self.bm.setSpeckleRange(32)

        self.n = 0
        # Left/right stamp-drift tracking (ms), reset each report window.
        self._drift_sum_ms = 0.0
        self._drift_max_ms = 0.0
        self._drift_n = 0
        self.timer = self.create_timer(5.0, self.report)
        self.get_logger().info('disparity_node up: /left+/right image_raw -> /disparity')

    @staticmethod
    def _stamp_ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def report(self):
        if self._drift_n:
            mean_ms = self._drift_sum_ms / self._drift_n
            drift = f', stamp drift mean={mean_ms:.0f}ms max={self._drift_max_ms:.0f}ms (slop=1500ms)'
        else:
            drift = ''
        self.get_logger().info(
            f'published {self.n} disparity msgs in last 5s '
            f'(f={self._focal:.2f}, T={self._baseline:.3f}){drift}'
        )
        self.n = 0
        self._drift_sum_ms = 0.0
        self._drift_max_ms = 0.0
        self._drift_n = 0

    @staticmethod
    def _info_matrices(msg):
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        D = np.array(msg.d, dtype=np.float64).reshape(-1)
        R = np.array(msg.r, dtype=np.float64).reshape(3, 3)
        P = np.array(msg.p, dtype=np.float64).reshape(3, 4)
        return K, D, R, P

    def _on_left_caminfo(self, msg):
        if msg.width > 0 and msg.height > 0:
            self._img_size = (int(msg.width), int(msg.height))
        self._left_rect = self._info_matrices(msg)
        self._try_build_rectify()

    def _on_right_caminfo(self, msg):
        self._right_rect = self._info_matrices(msg)
        self._try_build_rectify()

    def _try_build_rectify(self):
        if self._maps_ready or self._left_rect is None or self._right_rect is None:
            return
        if self._img_size is None:
            return
        Kl, Dl, Rl, Pl = self._left_rect
        Kr, Dr, Rr, Pr = self._right_rect
        # Need usable rectified projection matrices: P[0,0] = fx_rect > 0 and a
        # non-zero right translation P_right[0,3] = -fx*baseline.
        if Pl[0, 0] <= 0.0 or Pr[0, 0] <= 0.0 or Pr[0, 3] == 0.0:
            self.get_logger().warn(
                'CameraInfo present but projection matrix not usable yet '
                '(Pl[0,0]=%.1f Pr[0,3]=%.3f); not rectifying.' % (Pl[0, 0], Pr[0, 3]))
            return
        self._mapLx, self._mapLy = cv2.initUndistortRectifyMap(
            Kl, Dl, Rl, Pl, self._img_size, cv2.CV_32FC1)
        self._mapRx, self._mapRy = cv2.initUndistortRectifyMap(
            Kr, Dr, Rr, Pr, self._img_size, cv2.CV_32FC1)
        self._focal = float(Pl[0, 0])
        self._baseline = float(-Pr[0, 3] / Pr[0, 0])
        self._maps_ready = True
        self.get_logger().info(
            'rectification maps built: f_rect=%.3f baseline=%.5f m size=%s'
            % (self._focal, self._baseline, self._img_size))

    def to_mono(self, msg):
        # camera_ros publishes bgra8 on this system
        if msg.encoding in ('bgra8', 'rgba8'):
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding=msg.encoding)
            return cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY if msg.encoding == 'bgra8' else cv2.COLOR_RGBA2GRAY)
        if msg.encoding in ('bgr8', 'rgb8'):
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding=msg.encoding)
            return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY if msg.encoding == 'bgr8' else cv2.COLOR_RGB2GRAY)
        return self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')

    def cb(self, left_msg, right_msg):
        try:
            # Measure the actual temporal misalignment of this matched pair.
            dms = abs(self._stamp_ns(left_msg.header.stamp)
                      - self._stamp_ns(right_msg.header.stamp)) / 1e6
            self._drift_sum_ms += dms
            self._drift_max_ms = max(self._drift_max_ms, dms)
            self._drift_n += 1

            if not self._maps_ready:
                self._try_build_rectify()
                if not self._maps_ready:
                    # Do NOT fall back to raw-image disparity: without
                    # rectification the depth formula is wrong (left/right
                    # principal points differ ~10 px -> depth saturates ~3 m).
                    if not self._warned_no_maps:
                        self.get_logger().warn(
                            'waiting for left+right CameraInfo to build rectification '
                            'maps; not publishing disparity yet')
                        self._warned_no_maps = True
                    return

            l = self.to_mono(left_msg)
            r = self.to_mono(right_msg)
            if l.shape != r.shape:
                self.get_logger().warn(f'shape mismatch {l.shape} vs {r.shape}')
                return
            # Rectify (undistort + align epipolar rows) so disparity -> 0 at
            # infinity and Z = f*B/d holds with the rectified focal/baseline.
            l = cv2.remap(l, self._mapLx, self._mapLy, cv2.INTER_LINEAR)
            r = cv2.remap(r, self._mapRx, self._mapRy, cv2.INTER_LINEAR)
            # StereoBM expects single-channel 8-bit
            disp_fixed = self.bm.compute(l, r)  # int16, fixed-point (disp * 16)
            disp = disp_fixed.astype(np.float32) / 16.0

            out = DisparityImage()
            out.header = left_msg.header
            out.image = self.bridge.cv2_to_imgmsg(disp, encoding='32FC1')
            out.image.header = left_msg.header
            out.f = self._focal
            out.t = self._baseline
            out.min_disparity = float(self.bm.getMinDisparity())
            out.max_disparity = float(self.bm.getMinDisparity() + self.bm.getNumDisparities() - 1)
            out.delta_d = 1.0 / 16.0
            self.pub.publish(out)
            self.n += 1
        except Exception as e:
            self.get_logger().error(f'disparity cb error: {e}')


def main():
    rclpy.init()
    node = DisparityNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
