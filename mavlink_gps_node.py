#!/usr/bin/env python3
"""
mavlink_gps_node.py
Connects to Pixhawk via serial (USB), reads GPS data, publishes to /mavlink/gps.
Simultaneously forwards all raw MAVLink bytes to the 915MHz telemetry radio
(when plugged in at /dev/ttyUSB0) so Mission Planner on the ground station sees
the full MAVLink stream.

/mavlink/gps publishes Float32MultiArray with 7 values:
  [lat, lon, alt, heading, speed, fix_type, sats]
  lat/lon  : degrees (float)
  alt      : metres above mean sea level
  heading  : degrees 0-360
  speed    : ground speed m/s
  fix_type : 0=none 2=2D 3=3D 4=DGPS 5=RTK-float 6=RTK-fixed
  sats     : satellites visible
"""

import math
import time
import threading
import serial
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from pymavlink import mavutil


class MavlinkGPSNode(Node):
    def __init__(self):
        super().__init__('mavlink_gps')

        self.declare_parameter('pixhawk_port', '/dev/ttyACM0')
        self.declare_parameter('pixhawk_baud', 115200)
        self.declare_parameter('radio_port', '/dev/ttyUSB0')
        self.declare_parameter('radio_baud', 57600)

        self.pub = self.create_publisher(Float32MultiArray, '/mavlink/gps', 10)

        # Latest GPS state — all zeros until first fix
        self.lat = 0.0
        self.lon = 0.0
        self.alt = 0.0
        self.heading = 0.0
        self.speed = 0.0
        self.fix_type = 0.0
        self.sats = 0.0

        self.mav = None
        self.radio = None
        self.running = True

        self._connect_pixhawk()
        self._connect_radio()

        self.read_thread = threading.Thread(target=self._read_loop, daemon=True)
        self.read_thread.start()

        # Try to reconnect radio every 10 s if not present
        self.create_timer(10.0, self._reconnect_radio)

        # Publish GPS at 4 Hz
        self.create_timer(0.25, self._publish_gps)

    # ------------------------------------------------------------------ #
    #  Connection helpers                                                  #
    # ------------------------------------------------------------------ #

    def _connect_pixhawk(self):
        port = self.get_parameter('pixhawk_port').value
        baud = self.get_parameter('pixhawk_baud').value
        self.get_logger().info(f'Connecting to Pixhawk on {port} @ {baud}...')
        self.mav = mavutil.mavlink_connection(port, baud=baud)
        hb = self.mav.wait_heartbeat(timeout=15)
        if hb is None:
            raise RuntimeError('No heartbeat received from Pixhawk within 15 s')
        self.get_logger().info(
            f'Pixhawk connected — system {self.mav.target_system} '
            f'component {self.mav.target_component}'
        )
        # Ask ArduPilot to stream position data at 4 Hz
        self.mav.mav.request_data_stream_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            4,   # 4 Hz
            1    # start
        )

    def _connect_radio(self):
        if self.radio is not None:
            return
        port = self.get_parameter('radio_port').value
        baud = self.get_parameter('radio_baud').value
        try:
            self.radio = serial.Serial(port, baud, timeout=0.1)
            self.get_logger().info(f'Telemetry radio connected on {port} @ {baud}')
        except Exception:
            pass  # Radio not plugged in yet — checked every 10 s

    def _reconnect_radio(self):
        if self.radio is not None and self.radio.is_open:
            return
        port = self.get_parameter('radio_port').value
        baud = self.get_parameter('radio_baud').value
        try:
            self.radio = serial.Serial(port, baud, timeout=0.1)
            self.get_logger().info(f'Telemetry radio connected on {port} @ {baud}')
        except Exception:
            pass

    # ------------------------------------------------------------------ #
    #  Main read loop (runs in background thread)                         #
    # ------------------------------------------------------------------ #

    def _read_loop(self):
        while self.running and rclpy.ok():
            try:
                msg = self.mav.recv_match(blocking=True, timeout=1.0)
                if msg is None:
                    continue

                # Forward every message as raw bytes to the telemetry radio
                # so Mission Planner on the ground station sees the full stream
                if self.radio is not None:
                    try:
                        if self.radio.is_open:
                            self.radio.write(msg.get_msgbuf())
                    except Exception as e:
                        self.get_logger().warn(
                            f'Radio write failed: {e}', throttle_duration_sec=10.0
                        )
                        try:
                            self.radio.close()
                        except Exception:
                            pass
                        self.radio = None

                msg_type = msg.get_type()

                if msg_type == 'GLOBAL_POSITION_INT':
                    # Fused GPS + barometer — most reliable position source
                    self.lat = msg.lat / 1e7
                    self.lon = msg.lon / 1e7
                    self.alt = msg.alt / 1000.0          # mm → m
                    # hdg is in cdeg (0-35999), 65535 = unknown
                    if msg.hdg != 65535:
                        self.heading = msg.hdg / 100.0
                    # vx/vy in cm/s (North/East)
                    self.speed = math.sqrt(msg.vx ** 2 + msg.vy ** 2) / 100.0

                elif msg_type == 'GPS_RAW_INT':
                    self.fix_type = float(msg.fix_type)
                    self.sats = float(msg.satellites_visible)

            except Exception as e:
                self.get_logger().error(
                    f'Read loop error: {e}', throttle_duration_sec=5.0
                )
                time.sleep(1.0)

    # ------------------------------------------------------------------ #
    #  Publisher                                                           #
    # ------------------------------------------------------------------ #

    def _publish_gps(self):
        msg = Float32MultiArray()
        msg.data = [
            self.lat,
            self.lon,
            self.alt,
            self.heading,
            self.speed,
            self.fix_type,
            self.sats,
        ]
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkGPSNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.running = False
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
