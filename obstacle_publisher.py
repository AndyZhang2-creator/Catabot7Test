#!/usr/bin/env python3
"""
Bridge /output/vec (Float32MultiArray) → /mavros/obstacle/send (LaserScan).

MAVROS forwards this LaserScan as MAVLink OBSTACLE_DISTANCE to ArduPilot, where
the BendyRuler avoidance algorithm consumes it. We fan each detection's depth
across every bin whose angle lies in [angleLeft, angleRight] so wider objects
block more directions.

/output/vec layout (consumed, not changed):
  [0..6]      GPS: lat, lon, alt, heading, speed, fix_type, sats
  [7]         Atlas EZO-RTD temperature, Celsius
  [8]         Atlas EZO-DO dissolved oxygen, mg/L
  [9..9+7n]   per-object 7-floats: depth, angleX, ObjWidth, collide,
              ObjSide, angleLeft, angleRight  (radians, positive = right)
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import LaserScan

LEGACY_GPS_PREFIX = 7
STATE_PREFIX = 9
OBJ_STRIDE = 7

ANGLE_MIN = -1.31      # -75°
ANGLE_MAX = 1.31       # +75°
ANGLE_INC = 0.0436     # 2.5° → 60 bins
RANGE_MIN = 0.3
RANGE_MAX = 10.0


class ObstaclePublisher(Node):
    def __init__(self):
        super().__init__('obstacle_publisher')

        self._latest = []
        self._num_bins = int(round((ANGLE_MAX - ANGLE_MIN) / ANGLE_INC)) + 1

        self.create_subscription(Float32MultiArray, '/output/vec',
                                 self._on_vec, qos_profile_sensor_data)
        self.pub = self.create_publisher(LaserScan, '/mavros/obstacle/send', 10)
        self.create_timer(0.1, self._publish)  # 10 Hz

        self.get_logger().info(
            f'obstacle_publisher started ({self._num_bins} bins, '
            f'{math.degrees(ANGLE_MIN):.0f}° to {math.degrees(ANGLE_MAX):.0f}°).'
        )

    def _on_vec(self, msg):
        self._latest = list(msg.data)

    def _publish(self):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'base_link'
        scan.angle_min = ANGLE_MIN
        scan.angle_max = ANGLE_MAX
        scan.angle_increment = ANGLE_INC
        scan.range_min = RANGE_MIN
        scan.range_max = RANGE_MAX
        scan.time_increment = 0.0
        scan.scan_time = 0.1

        ranges = [RANGE_MAX + 1.0] * self._num_bins

        data = self._latest
        if len(data) > LEGACY_GPS_PREFIX:
            # Current layout starts objects at index 9. Keep the 8-float (RTD
            # only) and 7-float (GPS only) prefixes so old bags still replay;
            # the three prefixes are distinct mod OBJ_STRIDE, so the length
            # identifies which one was recorded.
            for prefix in (STATE_PREFIX, 8, LEGACY_GPS_PREFIX):
                if len(data) >= prefix and (len(data) - prefix) % OBJ_STRIDE == 0:
                    i = prefix
                    break
            else:
                i = STATE_PREFIX
            while i + OBJ_STRIDE <= len(data):
                depth = data[i]
                angle_left = data[i + 5]
                angle_right = data[i + 6]
                i += OBJ_STRIDE

                if depth is None or math.isnan(depth) or math.isinf(depth) or depth <= 0.0:
                    continue

                d = max(RANGE_MIN, min(RANGE_MAX, float(depth)))

                a_lo = min(angle_left, angle_right)
                a_hi = max(angle_left, angle_right)
                if math.isnan(a_lo) or math.isnan(a_hi):
                    continue

                lo_bin = int(math.floor((a_lo - ANGLE_MIN) / ANGLE_INC))
                hi_bin = int(math.ceil((a_hi - ANGLE_MIN) / ANGLE_INC))
                lo_bin = max(0, lo_bin)
                hi_bin = min(self._num_bins - 1, hi_bin)

                for b in range(lo_bin, hi_bin + 1):
                    if d < ranges[b]:
                        ranges[b] = d

        scan.ranges = ranges
        scan.intensities = []
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = ObstaclePublisher()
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
