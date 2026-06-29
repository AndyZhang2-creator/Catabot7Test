#!/usr/bin/env python3
"""
atlas_rtd_node.py
ROS 2 node for an Atlas Scientific EZO-RTD temperature circuit on a
*non-isolated* carrier board, wired to the Raspberry Pi 5 hardware UART.

Carrier board -> Pi 5 wiring (5 pads on the carrier):
    GND  -> Pi GND          (e.g. physical pin 6)
    VCC  -> Pi 3.3V          (physical pin 1)   *3.3V, NOT 5V*
    TX   -> Pi RX / GPIO15   (physical pin 10)  carrier TX -> Pi RXD
    RX   -> Pi TX / GPIO14   (physical pin 8)   carrier RX -> Pi TXD
    N/C  -> leave unconnected

The user described the connection as "rx at port 15, tx at port 14": those are the
Pi GPIO numbers. The Pi's TXD is GPIO14 and RXD is GPIO15, so the carrier's RX pad
goes to GPIO14 and the carrier's TX pad goes to GPIO15 (TX<->RX crossover).

EZO-RTD in UART mode (factory default): 9600 baud, 8 data bits, no parity,
1 stop bit. Every command is terminated with a carriage return '\\r'. Replies are
'\\r'-terminated ASCII. With response codes on (default) the circuit also emits
*OK / *ER / *RS / *RE / *SL / *WA status tokens, which we log but skip.

Published topics:
    /atlas/rtd/temperature   sensor_msgs/Temperature   (degrees Celsius)
    /atlas/rtd/raw           std_msgs/Float64          (raw value, sensor's scale)

Everything the circuit reports (firmware/device info, supply voltage, restart
reason, calibration status, temperature scale, LED state, and live readings) is
also printed to the terminal running this node.
"""

import os
import time
import threading

import rclpy
from rclpy.node import Node
import serial

from std_msgs.msg import Float64
from sensor_msgs.msg import Temperature


# Restart-reason codes reported by the EZO "Status" command
RESTART_REASONS = {
    'P': 'powered off',
    'S': 'software reset',
    'B': 'brown-out',
    'W': 'watchdog',
    'U': 'unknown / first run',
}


class AtlasRTDNode(Node):
    def __init__(self):
        super().__init__('atlas_rtd')

        # --- parameters -------------------------------------------------- #
        # /dev/serial0 is the Pi's symlink to the GPIO14/15 UART once
        # enable_uart=1 is set (resolves to /dev/ttyAMA0 on a Pi 5).
        # Empty string => auto-detect from the candidate list below. Set an
        # explicit device (e.g. /dev/ttyAMA0) to override.
        self.declare_parameter('port', '')
        self.declare_parameter('baud', 9600)
        self.declare_parameter('publish_rate_hz', 1.0)
        # How many readings to take in the startup burst ("check it multiple times")
        self.declare_parameter('startup_samples', 5)

        self.port = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        rate = float(self.get_parameter('publish_rate_hz').value)
        self.startup_samples = int(self.get_parameter('startup_samples').value)

        # Temperature scale reported by the circuit: 'c', 'f' or 'k'. Default Celsius.
        self.scale = 'c'

        # Serial access is shared between the startup thread and the timer,
        # so guard it with a lock.
        self._lock = threading.Lock()

        # --- publishers -------------------------------------------------- #
        self.temp_pub = self.create_publisher(Temperature, '/atlas/rtd/temperature', 10)
        self.raw_pub = self.create_publisher(Float64, '/atlas/rtd/raw', 10)

        # --- open the serial port --------------------------------------- #
        # On a Pi 5 the GPIO14/15 UART (uart0) shows up as /dev/ttyAMA0 once the
        # `dtoverlay=uart0` is set; /dev/serial0 is the alias symlink. The debug
        # header is ttyAMA10 — never use that. Try candidates in order.
        candidates = []
        if self.port:
            candidates.append(self.port)        # explicit override wins
        candidates += ['/dev/serial0', '/dev/ttyAMA0']

        self.ser = None
        for dev in candidates:
            if not os.path.exists(dev):
                continue
            try:
                self.get_logger().info(f'Opening EZO-RTD on {dev} @ {self.baud} 8-N-1')
                self.ser = serial.Serial(
                    dev, self.baud,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=1.0,
                )
                self.port = dev
                break
            except serial.SerialException as e:
                self.get_logger().warn(f'  {dev}: {e}')

        if self.ser is None:
            tried = ', '.join(candidates)
            raise RuntimeError(
                f'No usable UART found (tried: {tried}). On a Pi 5 the GPIO14/15 '
                'UART needs `dtoverlay=uart0` in /boot/firmware/config.txt + reboot '
                '(enable_uart=1 alone only enables the debug header). Check '
                "`ls -l /dev/ttyAMA0 /dev/serial0`."
            )

        time.sleep(0.2)
        self.ser.reset_input_buffer()

        # Make sure we are NOT in continuous mode, then interrogate the device
        # and take a few readings up-front before starting the live timer. Keeping
        # this synchronous avoids a shutdown race where a background startup
        # thread logs through a destroyed ROS context.
        self._startup()

        # Live polling timer
        period = 1.0 / rate if rate > 0 else 1.0
        self._timer = self.create_timer(period, self._poll_once)

    # ------------------------------------------------------------------ #
    #  Low-level EZO transport                                            #
    # ------------------------------------------------------------------ #

    @staticmethod
    def _split_tokens(buf):
        tokens = [t.strip() for t in buf.decode('ascii', 'replace').split('\r')]
        return [t for t in tokens if t]

    def _query(self, cmd, wait=1.2, require_data=True):
        """Send an EZO command and collect '\\r'-terminated reply tokens.

        Returns (data_tokens, status_tokens) where status_tokens are the
        *OK / *ER / ... codes and data_tokens are everything else.
        """
        with self._lock:
            try:
                self.ser.reset_input_buffer()
                self.ser.write((cmd + '\r').encode('ascii'))
                self.ser.flush()
            except serial.SerialException as e:
                self.get_logger().warn(f'Serial write failed for {cmd!r}: {e}')
                return [], []

            deadline = time.monotonic() + wait
            buf = bytearray()
            while time.monotonic() < deadline:
                try:
                    chunk = self.ser.read(self.ser.in_waiting or 1)
                except serial.SerialException as e:
                    self.get_logger().warn(f'Serial read failed for {cmd!r}: {e}')
                    return [], []

                if chunk:
                    buf.extend(chunk)
                    tokens = self._split_tokens(buf)
                    has_data = any(not t.startswith('*') for t in tokens)

                    # EZO UART status tokens can arrive before the actual value,
                    # especially for slow readings. Do not end a data query just
                    # because we saw *OK; wait until a non-status token appears.
                    if tokens and (has_data or not require_data):
                        deadline = min(deadline, time.monotonic() + 0.15)
                else:
                    time.sleep(0.02)

        tokens = self._split_tokens(buf)
        status = [t for t in tokens if t.startswith('*')]
        data = [t for t in tokens if not t.startswith('*')]
        return data, status

    # ------------------------------------------------------------------ #
    #  Startup interrogation                                              #
    # ------------------------------------------------------------------ #

    def _startup(self):
        log = self.get_logger().info

        # Stop continuous output if it was left on; ignore the reply.
        self._query('C,0', wait=0.6, require_data=False)
        with self._lock:
            self.ser.reset_input_buffer()

        log('================ Atlas Scientific EZO-RTD ================')

        # Device info: "?I,RTD,<firmware>"
        data, _ = self._query('i')
        info = data[0] if data else '(no response)'
        log(f'  Device info        : {info}')
        if not data:
            self.get_logger().warn(
                'No reply from EZO-RTD. Check: enable_uart=1 set & rebooted, '
                'wiring TX<->RX crossover, 3.3V power, and that the circuit is '
                'in UART (not I2C) mode.'
            )
            return

        # Supply voltage + restart reason: "?STATUS,<reason>,<volts>"
        data, _ = self._query('Status')
        if data:
            parts = data[0].split(',')
            if len(parts) >= 3:
                reason = RESTART_REASONS.get(parts[1], parts[1])
                log(f'  Restart reason     : {reason}')
                log(f'  Supply voltage     : {parts[2]} V')
            else:
                log(f'  Status             : {data[0]}')

        # Device name: "?NAME,<name>"
        data, _ = self._query('Name,?')
        if data:
            log(f'  Device name        : {data[0]}')

        # Calibration status: "?CAL,<n>"  (n = number of cal points)
        data, _ = self._query('Cal,?')
        if data:
            parts = data[0].split(',')
            n = parts[-1] if parts else '?'
            log(f'  Calibration points : {n}  ({"calibrated" if n not in ("0", "?") else "NOT calibrated"})')

        # Temperature scale: "?S,<c|f|k>"
        data, _ = self._query('S,?')
        if data:
            parts = data[0].split(',')
            if len(parts) >= 2 and parts[-1].lower() in ('c', 'f', 'k'):
                self.scale = parts[-1].lower()
            log(f'  Temperature scale  : {self.scale.upper()}')

        # LED state: "?L,<0|1>"
        data, _ = self._query('L,?')
        if data:
            log(f'  LED state          : {data[0]}')

        # Take a startup burst of readings to confirm the probe is live.
        log(f'  Taking {self.startup_samples} test readings...')
        for k in range(self.startup_samples):
            val = self._read_temperature()
            if val is None:
                log(f'    reading {k + 1}: <no data>')
            else:
                log(f'    reading {k + 1}: {val:.3f} {self.scale.upper()}')
            time.sleep(0.3)
        log('=========================================================')

    # ------------------------------------------------------------------ #
    #  Readings                                                           #
    # ------------------------------------------------------------------ #

    def _read_temperature(self):
        """Take a single reading with 'R'. Returns float or None."""
        # RTD reading takes ~600 ms; give it room.
        data, _ = self._query('R', wait=1.5, require_data=True)
        for tok in data:
            try:
                return float(tok)
            except ValueError:
                continue
        return None

    def _to_celsius(self, value):
        if self.scale == 'f':
            return (value - 32.0) * 5.0 / 9.0
        if self.scale == 'k':
            return value - 273.15
        return value

    def _poll_once(self):
        value = self._read_temperature()
        if value is None:
            self.get_logger().warn('No reading from EZO-RTD',
                                   throttle_duration_sec=5.0)
            return

        celsius = self._to_celsius(value)

        # Print to the terminal running the node.
        self.get_logger().info(
            f'RTD temperature: {value:.3f} {self.scale.upper()} '
            f'({celsius:.3f} C)'
        )

        # Publish raw value.
        raw = Float64()
        raw.data = float(value)
        self.raw_pub.publish(raw)

        # Publish Celsius as a proper sensor_msgs/Temperature.
        msg = Temperature()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'atlas_rtd'
        msg.temperature = float(celsius)
        msg.variance = 0.0  # unknown
        self.temp_pub.publish(msg)


def main(args=None):
    node = None
    try:
        rclpy.init(args=args)
        node = AtlasRTDNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.ser.close()
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
