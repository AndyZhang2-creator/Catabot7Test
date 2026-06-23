#!/usr/bin/env python3
"""
Standalone disparity node for catabot-7.

Bypasses stereo_image_proc's debayer/rectify pipeline (which was starving on
this Pi). Subscribes to /left/camera/image_raw and /right/camera/image_raw
(bgra8, 800x600), converts to mono8, time-synchronises, runs OpenCV StereoBM,
and publishes stereo_msgs/DisparityImage on /disparity.

DisparityImage.f is taken live from /left/camera/camera_info (K[0]) so
downstream consumers (image_sub_sync.py, obstacle_publisher.py) get the
correct focal length. Baseline T is a fixed parameter (default 0.06 m);
override with --ros-args -p baseline:=<m> if your stereo rig differs.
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

        self.declare_parameter('baseline', 0.06)
        self.declare_parameter('fallback_focal', 541.09)
        self._baseline = float(self.get_parameter('baseline').value)
        self._focal = float(self.get_parameter('fallback_focal').value)  # until CameraInfo arrives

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

        # Live focal length from camera_info (only need K[0] = fx)
        self.create_subscription(CameraInfo, '/left/camera/camera_info',
                                 self._on_caminfo, 10)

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

    def _on_caminfo(self, msg):
        if len(msg.k) >= 1 and msg.k[0] > 0:
            self._focal = float(msg.k[0])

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

            l = self.to_mono(left_msg)
            r = self.to_mono(right_msg)
            if l.shape != r.shape:
                self.get_logger().warn(f'shape mismatch {l.shape} vs {r.shape}')
                return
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
