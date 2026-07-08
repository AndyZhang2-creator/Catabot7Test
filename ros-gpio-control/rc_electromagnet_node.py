#!/usr/bin/env python3
"""
rc_electromagnet_node.py
Maps an RC transmitter switch (via Pixhawk + MAVROS) to the electromagnet.

Subscribes to /mavros/rc/in (mavros_msgs/RCIn) and raw MAVLink RC_CHANNELS
frames, then publishes std_msgs/Bool on /electromagnet/command, which
web_gpio_node.py (the GPIO 18 owner) acts on.

Behaviour:
- Edge-triggered with hysteresis: channel >= on_threshold energizes, channel
  <= off_threshold releases, values in between change nothing. A command is
  published only when the switch state changes, so the web UI and ROS services
  can still override the magnet between switch flips (last command wins).
- RC loss (empty channels, PWM 0/65535, or out-of-range values) changes
  nothing: the magnet holds its last state rather than dropping a payload.

Find your switch's channel by flipping it while running:
  ros2 topic echo /mavros/rc/in
or start this node with -p log_channels:=true and watch the log.
"""

import rclpy
import time
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from mavros_msgs.msg import Mavlink, RCIn
from mavros_msgs.srv import MessageInterval, StreamRate

PWM_MIN_VALID = 800
PWM_MAX_VALID = 2200
MAVLINK_MSG_ID_RC_CHANNELS = 65
RC_CHANNELS_WIRE_LEN = 42
RC_CHANNELS_STREAM_ID = 3


class RCElectromagnetNode(Node):
    def __init__(self):
        super().__init__('rc_electromagnet')

        # rc_channel is 1-indexed, matching Mission Planner / transmitter labels
        self.declare_parameter('rc_channel', 7)
        self.declare_parameter('on_threshold', 1700)
        self.declare_parameter('off_threshold', 1300)
        self.declare_parameter('invert', False)
        self.declare_parameter('log_channels', False)
        self.declare_parameter('raw_mavlink_topic', '/uas1/mavlink_source')
        self.declare_parameter('request_rc_rate_hz', 10.0)

        self.rc_channel = int(self.get_parameter('rc_channel').value)
        self.on_threshold = int(self.get_parameter('on_threshold').value)
        self.off_threshold = int(self.get_parameter('off_threshold').value)
        self.invert = bool(self.get_parameter('invert').value)
        self.log_channels = bool(self.get_parameter('log_channels').value)
        self.raw_mavlink_topic = str(self.get_parameter('raw_mavlink_topic').value)
        self.request_rc_rate_hz = float(self.get_parameter('request_rc_rate_hz').value)

        # None until the first valid RC frame decides a state
        self.switch_on = None
        self._warned_no_rc = False
        self._last_valid_rc_time = None
        self._message_interval_set = False
        self._stream_rate_set = False

        self.cmd_pub = self.create_publisher(Bool, '/electromagnet/command', 10)
        self.rc_sub = self.create_subscription(
            RCIn,
            '/mavros/rc/in',
            self.rc_callback,
            qos_profile_sensor_data,
        )
        self.raw_mavlink_sub = self.create_subscription(
            Mavlink,
            self.raw_mavlink_topic,
            self.raw_mavlink_callback,
            qos_profile_sensor_data,
        )
        self.message_interval_client = self.create_client(
            MessageInterval,
            '/mavros/set_message_interval',
        )
        self.stream_rate_client = self.create_client(
            StreamRate,
            '/mavros/set_stream_rate',
        )
        self.rc_rate_timer = self.create_timer(2.0, self.request_rc_message_rate)

        self.get_logger().info(
            f'RC electromagnet bridge ready: channel {self.rc_channel}, '
            f'on >= {self.on_threshold}, off <= {self.off_threshold}'
            f'{", inverted" if self.invert else ""}, '
            f'raw fallback {self.raw_mavlink_topic}, '
            f'RC rate request {self.request_rc_rate_hz:g} Hz'
        )

    def request_rc_message_rate(self):
        if self.request_rc_rate_hz <= 0:
            self.rc_rate_timer.cancel()
            return

        if not self._message_interval_set and self.message_interval_client.service_is_ready():
            request = MessageInterval.Request()
            request.message_id = MAVLINK_MSG_ID_RC_CHANNELS
            request.message_rate = self.request_rc_rate_hz
            future = self.message_interval_client.call_async(request)
            future.add_done_callback(self._message_interval_done)

        if not self._stream_rate_set and self.stream_rate_client.service_is_ready():
            request = StreamRate.Request()
            request.stream_id = RC_CHANNELS_STREAM_ID
            request.message_rate = int(round(self.request_rc_rate_hz))
            request.on_off = True
            future = self.stream_rate_client.call_async(request)
            future.add_done_callback(self._stream_rate_done)

        if self._message_interval_set and self._stream_rate_set:
            self.rc_rate_timer.cancel()

    def _message_interval_done(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().warn(f'RC_CHANNELS message interval request failed: {exc}')
            return

        if response.success:
            self._message_interval_set = True
            self.get_logger().info(
                f'Requested RC_CHANNELS message interval at {self.request_rc_rate_hz:g} Hz'
            )
        else:
            self.get_logger().warn('RC_CHANNELS message interval request was rejected')

    def _stream_rate_done(self, future):
        try:
            future.result()
        except Exception as exc:
            self.get_logger().warn(f'RC stream-rate request failed: {exc}')
            return

        self._stream_rate_set = True
        self.get_logger().info(
            f'Requested RC_CHANNELS stream at {self.request_rc_rate_hz:g} Hz'
        )

    def rc_callback(self, msg):
        if self.log_channels:
            self.get_logger().info(
                f'RC channels: {list(msg.channels)}', throttle_duration_sec=1.0
            )

        if len(msg.channels) < self.rc_channel:
            if self._has_recent_valid_rc():
                return
            if not self._warned_no_rc:
                self.get_logger().warn(
                    f'No RC input for channel {self.rc_channel} '
                    f'(got {len(msg.channels)} channels) from /mavros/rc/in. '
                    f'Waiting for raw MAVLink fallback. Magnet holds its last state.'
                )
                self._warned_no_rc = True
            return

        pwm = msg.channels[self.rc_channel - 1]
        self._handle_pwm(pwm, source='/mavros/rc/in')

    def raw_mavlink_callback(self, msg):
        if msg.framing_status != Mavlink.FRAMING_OK:
            return
        if msg.msgid != MAVLINK_MSG_ID_RC_CHANNELS:
            return

        decoded = self._decode_rc_channels(msg)
        if decoded is None:
            return

        channel_count, channels = decoded
        if self.log_channels:
            self.get_logger().info(
                f'Raw RC_CHANNELS count={channel_count} channels={channels}',
                throttle_duration_sec=1.0,
            )

        if len(channels) < self.rc_channel:
            return

        # Some ArduPilot/Mission Planner joystick frames have channel_count=0
        # while still carrying valid PWM values. Trust the PWM validity check
        # below rather than the count field.
        pwm = channels[self.rc_channel - 1]
        self._handle_pwm(pwm, source='raw MAVLink RC_CHANNELS')

    @staticmethod
    def _decode_rc_channels(msg):
        payload = bytearray()
        for word in msg.payload64:
            payload.extend((int(word) & ((1 << 64) - 1)).to_bytes(8, 'little'))
        if msg.len:
            payload = payload[: msg.len]
        if len(payload) < RC_CHANNELS_WIRE_LEN:
            return None

        # MAVLink wire order for RC_CHANNELS:
        # uint32 time_boot_ms, uint16 chan1_raw..chan18_raw,
        # uint8 chancount, uint8 rssi.
        channels = [
            int.from_bytes(payload[4 + 2 * index : 6 + 2 * index], 'little')
            for index in range(18)
        ]
        channel_count = payload[40]
        return channel_count, channels

    def _handle_pwm(self, pwm, source):
        if pwm < PWM_MIN_VALID or pwm > PWM_MAX_VALID:
            return  # 0 / 65535 mark unknown channels; hold last state

        if self._warned_no_rc:
            self.get_logger().info(
                f'RC input restored via {source} '
                f'(channel {self.rc_channel} = {pwm})'
            )
            self._warned_no_rc = False
        self._last_valid_rc_time = time.monotonic()

        if pwm >= self.on_threshold:
            raw_on = True
        elif pwm <= self.off_threshold:
            raw_on = False
        else:
            return  # inside the hysteresis band

        desired = (not raw_on) if self.invert else raw_on
        if desired == self.switch_on:
            return

        self.switch_on = desired
        cmd = Bool()
        cmd.data = desired
        self.cmd_pub.publish(cmd)
        self.get_logger().info(
            f'RC channel {self.rc_channel} = {pwm} ({source}) -> '
            f'{"ENERGIZE" if desired else "RELEASE"}'
        )

    def _has_recent_valid_rc(self):
        return (
            self._last_valid_rc_time is not None
            and time.monotonic() - self._last_valid_rc_time < 5.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = RCElectromagnetNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
