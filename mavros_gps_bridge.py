#!/usr/bin/env python3
"""
Bridge MAVROS topics → /mavlink/gps Float32MultiArray.

Maintains backwards-compat with image_sub_sync.py which expects:
  [lat, lon, alt, heading, speed, fix_type, sats]
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, Float64
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import GPSRAW


class MavrosGpsBridge(Node):
    def __init__(self):
        super().__init__('mavros_gps_bridge')

        self.lat = 0.0
        self.lon = 0.0
        self.alt = 0.0
        self.heading = 0.0
        self.speed = 0.0
        self.fix_type = 0.0
        self.sats = 0.0

        sensor_qos = qos_profile_sensor_data

        self.create_subscription(NavSatFix, '/mavros/global_position/global',
                                 self._on_fix, sensor_qos)
        self.create_subscription(Float64, '/mavros/global_position/compass_hdg',
                                 self._on_hdg, sensor_qos)
        self.create_subscription(TwistStamped, '/mavros/global_position/raw/gps_vel',
                                 self._on_vel, sensor_qos)
        self.create_subscription(GPSRAW, '/mavros/gpsstatus/gps1/raw',
                                 self._on_gps_raw, sensor_qos)

        self.pub = self.create_publisher(Float32MultiArray, '/mavlink/gps', 10)
        self.create_timer(0.25, self._publish)

        self.get_logger().info('MAVROS → /mavlink/gps bridge started.')

    def _on_fix(self, msg):
        self.lat = float(msg.latitude)
        self.lon = float(msg.longitude)
        self.alt = float(msg.altitude)

    def _on_hdg(self, msg):
        self.heading = float(msg.data)

    def _on_vel(self, msg):
        vx = msg.twist.linear.x
        vy = msg.twist.linear.y
        self.speed = math.sqrt(vx * vx + vy * vy)

    def _on_gps_raw(self, msg):
        # MAVLink GPS_RAW_INT: fix_type 0=none 2=2D 3=3D 4=DGPS 5=RTK_FLOAT 6=RTK_FIXED
        self.fix_type = float(msg.fix_type)
        self.sats = float(msg.satellites_visible)

    def _publish(self):
        msg = Float32MultiArray()
        msg.data = [self.lat, self.lon, self.alt,
                    self.heading, self.speed, self.fix_type, self.sats]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MavrosGpsBridge()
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
