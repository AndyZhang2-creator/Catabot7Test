#!/usr/bin/env python3
"""
dock_controller_node.py
Automatic parking controller. Drives catabot-7 up to and alongside a larger
ASV (the dock/mothership) using the AprilTag pose published by
apriltag_dock_node.py on /apriltag/dock/detection, then holds station once
"parked". Steering commands go out over MAVROS GUIDED-mode velocity setpoints,
same mechanism ArduRover already uses for RC/joystick control in GUIDED.

Start/stop are exposed as services rather than running unconditionally so the
boat never lurches into autonomous docking just because this node is up:
    /dock/start   std_srvs/srv/Trigger  -> switches GUIDED, arms, begins search
    /dock/cancel  std_srvs/srv/Trigger  -> stops motion, returns to IDLE

Status is published continuously on /dock/state (std_msgs/String) so it can
be watched from Mission Planner/rqt without polling a service.

State machine:
    IDLE        -> waiting for /dock/start
    SEARCHING   -> tag not seen (or lost) recently; slow rotate in place
    APPROACHING -> tag seen, farther than park_distance_m; drive toward it,
                   correcting bearing/lateral error, speed ramping down with
                   distance
    ALIGNING    -> within park_distance_m but yaw not within tolerance;
                   rotate in place to square up to the dock tag
    PARKED      -> within park_distance_m and yaw aligned; hold station

This is a first cut for bench/tethered testing. The yaw sign convention from
apriltag_dock_node.py has not been bench-verified, so confirm ALIGNING drives
the right way before trusting it on the water.
"""

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool

STATE_IDLE = 'IDLE'
STATE_SEARCHING = 'SEARCHING'
STATE_APPROACHING = 'APPROACHING'
STATE_ALIGNING = 'ALIGNING'
STATE_PARKED = 'PARKED'

DET_LEN = 6


class DockControllerNode(Node):
    def __init__(self):
        super().__init__('dock_controller')

        # --- parameters ---------------------------------------------------- #
        self.declare_parameter('park_distance_m', 1.0)     # "parked" once this close
        self.declare_parameter('slow_distance_m', 3.0)      # start ramping speed down
        self.declare_parameter('max_speed_mps', 1.0)
        self.declare_parameter('min_speed_mps', 0.15)
        self.declare_parameter('yaw_kp', 0.8)
        self.declare_parameter('lateral_kp', 0.6)
        self.declare_parameter('align_yaw_tol_rad', 0.15)   # ~8.6 deg
        self.declare_parameter('detection_timeout_s', 1.5)
        self.declare_parameter('search_yaw_rate', 0.3)

        self.park_distance = float(self.get_parameter('park_distance_m').value)
        self.slow_distance = float(self.get_parameter('slow_distance_m').value)
        self.max_speed = float(self.get_parameter('max_speed_mps').value)
        self.min_speed = float(self.get_parameter('min_speed_mps').value)
        self.yaw_kp = float(self.get_parameter('yaw_kp').value)
        self.lateral_kp = float(self.get_parameter('lateral_kp').value)
        self.align_yaw_tol = float(self.get_parameter('align_yaw_tol_rad').value)
        self.detection_timeout = float(self.get_parameter('detection_timeout_s').value)
        self.search_yaw_rate = float(self.get_parameter('search_yaw_rate').value)

        self.state = STATE_IDLE
        self.mavros_state = State()
        # (monotonic_time, detected, tag_id, distance, bearing, lateral, yaw)
        self.latest_detection = None

        # --- ROS interfaces ------------------------------------------------- #
        self.cmd_pub = self.create_publisher(Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', 10)
        self.status_pub = self.create_publisher(String, '/dock/state', 10)

        self.create_subscription(Float32MultiArray, '/apriltag/dock/detection',
                                  self._on_detection, 10)
        self.create_subscription(State, '/mavros/state', self._on_mavros_state, 10)

        self.set_mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')

        self.create_service(Trigger, '/dock/start', self._on_start)
        self.create_service(Trigger, '/dock/cancel', self._on_cancel)

        self.create_timer(0.2, self._control_loop)  # 5 Hz

        self.get_logger().info(
            'dock_controller up (park_distance={:.2f}m, max_speed={:.2f}m/s). '
            'Call /dock/start to begin automatic parking.'.format(
                self.park_distance, self.max_speed)
        )

    # ------------------------------------------------------------------ #
    #  Subscriptions                                                       #
    # ------------------------------------------------------------------ #

    def _on_mavros_state(self, msg):
        self.mavros_state = msg

    def _on_detection(self, msg):
        d = list(msg.data)
        if len(d) != DET_LEN:
            return
        detected, tag_id, distance, bearing, lateral, yaw = d
        self.latest_detection = (time.monotonic(), bool(detected), int(tag_id),
                                  float(distance), float(bearing), float(lateral), float(yaw))

    # ------------------------------------------------------------------ #
    #  Services                                                            #
    # ------------------------------------------------------------------ #

    def _on_start(self, request, response):
        if self.state == STATE_PARKED:
            response.success = False
            response.message = 'Already parked; call /dock/cancel first to restart.'
            return response
        self._set_mode('GUIDED')
        self._arm(True)
        self.state = STATE_SEARCHING
        response.success = True
        response.message = 'Docking sequence started.'
        return response

    def _on_cancel(self, request, response):
        self._stop()
        self.state = STATE_IDLE
        response.success = True
        response.message = 'Docking cancelled; motion stopped.'
        return response

    # ------------------------------------------------------------------ #
    #  MAVROS helpers                                                      #
    # ------------------------------------------------------------------ #

    def _set_mode(self, mode):
        if not self.set_mode_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('/mavros/set_mode service unavailable')
            return
        req = SetMode.Request()
        req.custom_mode = mode
        self.set_mode_cli.call_async(req)

    def _arm(self, value):
        if not self.arm_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('/mavros/cmd/arming service unavailable')
            return
        req = CommandBool.Request()
        req.value = value
        self.arm_cli.call_async(req)

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _publish_state(self):
        self.status_pub.publish(String(data=self.state))

    # ------------------------------------------------------------------ #
    #  Control loop                                                        #
    # ------------------------------------------------------------------ #

    def _fresh_detection(self):
        if self.latest_detection is None:
            return None
        ts, detected, tag_id, distance, bearing, lateral, yaw = self.latest_detection
        if not detected or (time.monotonic() - ts) > self.detection_timeout:
            return None
        return tag_id, distance, bearing, lateral, yaw

    def _control_loop(self):
        if self.state == STATE_IDLE:
            return

        if self.state == STATE_PARKED:
            # Hold station: stop and stay parked until cancelled/restarted.
            self._stop()
            self._publish_state()
            return

        det = self._fresh_detection()
        if det is None:
            if self.state != STATE_SEARCHING:
                self.get_logger().warn('Dock tag lost; searching.', throttle_duration_sec=2.0)
            self.state = STATE_SEARCHING
            cmd = Twist()
            cmd.angular.z = self.search_yaw_rate
            self.cmd_pub.publish(cmd)
            self._publish_state()
            return

        tag_id, distance, bearing, lateral, yaw = det

        if distance <= self.park_distance:
            if abs(yaw) <= self.align_yaw_tol:
                self.state = STATE_PARKED
                self._stop()
                self._publish_state()
                self.get_logger().info(
                    'Parked against tag {}: distance={:.2f}m yaw={:.1f}deg'.format(
                        tag_id, distance, math.degrees(yaw))
                )
                return
            self.state = STATE_ALIGNING
            cmd = Twist()
            cmd.angular.z = _clamp(-self.yaw_kp * yaw, self.max_speed)
            self.cmd_pub.publish(cmd)
            self._publish_state()
            return

        self.state = STATE_APPROACHING
        # Speed ramps down as we approach; never below min_speed while still
        # outside the parking radius so we don't stall short of the dock.
        span = max(self.slow_distance - self.park_distance, 1e-3)
        frac = _clamp((distance - self.park_distance) / span, 1.0, 0.0)
        speed = self.min_speed + frac * (self.max_speed - self.min_speed)

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = _clamp(-self.yaw_kp * bearing - self.lateral_kp * lateral, self.max_speed)
        self.cmd_pub.publish(cmd)
        self._publish_state()


def _clamp(value, limit, floor=None):
    lo = -limit if floor is None else floor
    hi = limit
    return max(lo, min(hi, value))


def main(args=None):
    rclpy.init(args=args)
    node = DockControllerNode()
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
