#!/usr/bin/env python3
"""
apriltag_dock_node.py
Detects an AprilTag mounted on the larger ASV (the dock/mothership) in the
left camera feed and publishes its pose relative to the camera so
dock_controller_node.py can steer catabot-7 in to park alongside it.

Requires OpenCV built with the `aruco` module (opencv-python/opencv-contrib
>= 4.7 ships the AprilTag dictionaries under cv2.aruco.DICT_APRILTAG_*).
disparity_node.py and image_sub_sync.py already depend on cv2, so no new
system dependency is introduced.

Published topic:
    /apriltag/dock/detection   std_msgs/Float32MultiArray, 6 floats:
        [0] detected           1.0 = tag found this frame, 0.0 = not found
        [1] tag_id             float(tag id), meaningless if detected == 0
        [2] distance_m         camera -> tag straight-line distance, metres
        [3] bearing_rad        atan2(x, z) in the camera frame; +ve = tag is
                                right of the camera boresight
        [4] lateral_m          tag's X in the camera frame, metres (+ve right)
        [5] yaw_rad            tag's yaw relative to the camera boresight;
                                0 = tag facing the camera head-on. Sign
                                convention depends on the printed tag's corner
                                order and has not been bench-verified yet —
                                confirm on the water before trusting ALIGNING.

All 6 fields are always published (zeros when nothing is detected) so
consumers never have to special-case message length.
"""

import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge

DET_LEN = 6


class AprilTagDockNode(Node):
    def __init__(self):
        super().__init__('apriltag_dock_node')

        self.declare_parameter('image_topic', '/left/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/left/camera/camera_info')
        self.declare_parameter('tag_family', 'DICT_APRILTAG_36h11')
        self.declare_parameter('tag_size_m', 0.15)
        self.declare_parameter('dock_tag_id', -1)  # -1 = accept any tag id

        self.tag_size = float(self.get_parameter('tag_size_m').value)
        self.dock_tag_id = int(self.get_parameter('dock_tag_id').value)
        family_name = self.get_parameter('tag_family').value

        dict_id = getattr(cv2.aruco, family_name, None)
        if dict_id is None:
            raise RuntimeError(
                f'Unknown tag_family {family_name!r}; expected a cv2.aruco.DICT_* '
                'name, e.g. DICT_APRILTAG_36h11'
            )
        dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
        aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(dictionary, aruco_params)

        # Tag corners in the tag's own frame (Z=0), ordered top-left,
        # top-right, bottom-right, bottom-left to match cv2.aruco's corner
        # ordering so solvePnP lines them up correctly.
        s = self.tag_size / 2.0
        self.obj_points = np.array([
            [-s, s, 0.0],
            [s, s, 0.0],
            [s, -s, 0.0],
            [-s, -s, 0.0],
        ], dtype=np.float64)

        self.K = None
        self.D = None
        self.br = CvBridge()

        self.pub = self.create_publisher(Float32MultiArray, '/apriltag/dock/detection', 10)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                  self._on_camera_info, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                  self._on_image, 10)

        self.get_logger().info(
            'apriltag_dock_node up: family={} tag_size={:.3f}m dock_tag_id={}'.format(
                family_name, self.tag_size,
                'any' if self.dock_tag_id < 0 else self.dock_tag_id)
        )

    # ------------------------------------------------------------------ #
    def _on_camera_info(self, msg):
        k = msg.k
        if k[0] > 0.0:
            self.K = np.array(k, dtype=np.float64).reshape(3, 3)
            self.D = (np.array(msg.d, dtype=np.float64).reshape(-1)
                      if len(msg.d) else np.zeros(5))

    def _on_image(self, msg):
        if self.K is None:
            return  # wait for intrinsics before attempting solvePnP

        frame = self.br.imgmsg_to_cv2(msg, desired_encoding='mono8')
        corners, ids, _ = self.detector.detectMarkers(frame)

        best = self._select_tag(corners, ids)
        out = [0.0] * DET_LEN
        if best is not None:
            tag_id, corner = best
            pose = self._solve_pose(corner)
            if pose is not None:
                distance, bearing, lateral, yaw = pose
                out = [1.0, float(tag_id), distance, bearing, lateral, yaw]

        self.pub.publish(Float32MultiArray(data=out))

    def _select_tag(self, corners, ids):
        if ids is None or len(ids) == 0:
            return None
        if self.dock_tag_id < 0:
            return int(ids[0][0]), corners[0]
        for tag_id, corner in zip(ids, corners):
            if int(tag_id[0]) == self.dock_tag_id:
                return int(tag_id[0]), corner
        return None

    def _solve_pose(self, corner):
        img_points = corner.reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(
            self.obj_points, img_points, self.K, self.D,
            flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        if not ok:
            return None

        x, y, z = tvec.flatten()
        if z <= 0.0:
            return None

        distance = float(math.sqrt(x * x + z * z))
        bearing = float(math.atan2(x, z))
        lateral = float(x)

        rot, _ = cv2.Rodrigues(rvec)
        # The tag's own Z axis expressed in the camera frame indicates which
        # way it is facing; its horizontal component gives yaw relative to
        # the camera boresight (0 = tag facing the camera head-on).
        tag_z_in_cam = rot[:, 2]
        yaw = float(math.atan2(tag_z_in_cam[0], tag_z_in_cam[2]))

        return distance, bearing, lateral, yaw


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagDockNode()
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
