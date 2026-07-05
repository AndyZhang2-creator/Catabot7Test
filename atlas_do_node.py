#!/usr/bin/env python3
"""
atlas_do_node.py
ROS 2 node for an Atlas Scientific EZO-DO dissolved-oxygen circuit running in
I2C mode (factory default address 0x61), wired to the Raspberry Pi's I2C-1 bus
(GPIO2/SDA, GPIO3/SCL).

Carrier board -> Pi 5 wiring (same 5-pad style carrier as the EZO-RTD):
    GND  -> Pi GND           (e.g. physical pin 6)
    VCC  -> Pi 3.3V          (physical pin 1)   *3.3V, NOT 5V*
    SDA  -> Pi GPIO2 / SDA1  (physical pin 3)
    SCL  -> Pi GPIO3 / SCL1  (physical pin 5)
    N/C  -> leave unconnected

Unlike the EZO-RTD (UART), this node talks I2C directly against /dev/i2c-1
using only the standard library (io + fcntl), so no extra pip package is
needed. Protocol per the Atlas Scientific EZO datasheets: write the ASCII
command as raw bytes, wait for the circuit to finish processing, then read up
to 32 bytes back. The first byte is a status code (1=success, 2=syntax error,
254=still processing, 255=no data to send); the rest is a NUL-terminated
ASCII reply.

Published topics:
    /atlas/do/mg_l               std_msgs/Float64  (dissolved O2, mg/L)
    /atlas/do/percent_saturation std_msgs/Float64  (dissolved O2, % saturation)

At startup the node force-enables both output fields (`O,mg,1` and `O,%,1`)
so the reply format from `R` is deterministic: per the EZO-DO datasheet, with
both enabled the reply is "mg/L,%sat" in that order. That ordering has not
been bench-verified against a real probe yet.

If /atlas/rtd/temperature is publishing, its latest reading is sent to the DO
circuit as a temperature compensation value (`T,<celsius>`) whenever it moves
by more than temp_comp_deadband_c, since DO solubility is temperature
dependent. Everything the circuit reports at startup (firmware/device info,
supply voltage, restart reason, calibration status, LED state, live readings)
is also printed to the terminal running this node, mirroring atlas_rtd_node.py.
"""

import fcntl
import io
import os
import time
import threading

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from sensor_msgs.msg import Temperature


I2C_SLAVE = 0x0703  # from linux/i2c-dev.h

RESPONSE_CODES = {
    1: 'success',
    2: 'syntax error',
    254: 'still processing, not ready',
    255: 'no data to send',
}

# Restart-reason codes reported by the EZO "Status" command (shared with the
# RTD circuit's firmware).
RESTART_REASONS = {
    'P': 'powered off',
    'S': 'software reset',
    'B': 'brown-out',
    'W': 'watchdog',
    'U': 'unknown / first run',
}

# Commands whose processing takes ~1.5s rather than the usual ~0.3s.
LONG_COMMANDS = ('R', 'Cal', 'Sleep')


class I2CDevice:
    """Minimal raw I2C transport for an Atlas Scientific EZO circuit."""

    def __init__(self, bus_num, address):
        self.path = f'/dev/i2c-{bus_num}'
        self._fh = io.open(self.path, 'r+b', buffering=0)
        fcntl.ioctl(self._fh, I2C_SLAVE, address)

    def write(self, cmd):
        self._fh.write(cmd.encode('ascii'))

    def read(self, num_bytes=32):
        return self._fh.read(num_bytes)

    def close(self):
        try:
            self._fh.close()
        except OSError:
            pass


class AtlasDONode(Node):
    def __init__(self):
        super().__init__('atlas_do')

        # --- parameters -------------------------------------------------- #
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x61)
        self.declare_parameter('publish_rate_hz', 1.0)
        self.declare_parameter('startup_samples', 5)
        self.declare_parameter('temp_comp_deadband_c', 0.5)

        self.bus_num = int(self.get_parameter('i2c_bus').value)
        self.address = int(self.get_parameter('i2c_address').value)
        rate = float(self.get_parameter('publish_rate_hz').value)
        self.startup_samples = int(self.get_parameter('startup_samples').value)
        self.temp_comp_deadband = float(self.get_parameter('temp_comp_deadband_c').value)

        self._lock = threading.Lock()
        self._last_temp_sent = None

        # --- publishers ---------------------------------------------------- #
        self.mgl_pub = self.create_publisher(Float64, '/atlas/do/mg_l', 10)
        self.sat_pub = self.create_publisher(Float64, '/atlas/do/percent_saturation', 10)

        # --- open the I2C device -------------------------------------------- #
        if not os.path.exists(f'/dev/i2c-{self.bus_num}'):
            raise RuntimeError(
                f'/dev/i2c-{self.bus_num} not found. Enable I2C (raspi-config or '
                '`dtparam=i2c_arm=on` in /boot/firmware/config.txt) and reboot, '
                'and confirm the EZO-DO circuit is in I2C (not UART) mode.'
            )
        self.get_logger().info(
            f'Opening EZO-DO on /dev/i2c-{self.bus_num} @ address 0x{self.address:02x}'
        )
        self.dev = I2CDevice(self.bus_num, self.address)

        # Temperature compensation input (optional — works with zeros if the
        # RTD probe isn't running).
        self.latest_temp_c = None
        self.create_subscription(Temperature, '/atlas/rtd/temperature',
                                  self._on_temperature, 10)

        self._startup()

        period = 1.0 / rate if rate > 0 else 1.0
        self._timer = self.create_timer(period, self._poll_once)

    # ------------------------------------------------------------------ #
    #  Low-level EZO transport                                            #
    # ------------------------------------------------------------------ #

    def _query(self, cmd, require_data=True):
        wait = 1.5 if cmd.split(',', 1)[0] in LONG_COMMANDS else 0.3
        with self._lock:
            try:
                self.dev.write(cmd)
            except OSError as e:
                self.get_logger().warn(f'I2C write failed for {cmd!r}: {e}')
                return None
            time.sleep(wait)
            try:
                raw = self.dev.read(32)
            except OSError as e:
                self.get_logger().warn(f'I2C read failed for {cmd!r}: {e}')
                return None

        if not raw:
            return None
        code = raw[0]
        if code == 255 and not require_data:
            return ''
        if code != 1:
            self.get_logger().warn(f'{cmd!r} -> {RESPONSE_CODES.get(code, code)}')
            return None
        return raw[1:].split(b'\x00', 1)[0].decode('ascii', 'replace')

    # ------------------------------------------------------------------ #
    #  Startup interrogation                                              #
    # ------------------------------------------------------------------ #

    def _startup(self):
        log = self.get_logger().info

        # Stop continuous output if it was left on; ignore the reply.
        self._query('C,0', require_data=False)

        log('================ Atlas Scientific EZO-DO ================')

        # Device info: "?I,DO,<firmware>"
        info = self._query('i')
        log(f'  Device info        : {info or "(no response)"}')
        if info is None:
            self.get_logger().warn(
                'No reply from EZO-DO. Check: I2C enabled & rebooted, wiring '
                '(SDA->GPIO2, SCL->GPIO3), 3.3V power, correct address, and '
                'that the circuit is in I2C (not UART) mode.'
            )
            return

        # Supply voltage + restart reason: "?STATUS,<reason>,<volts>"
        status = self._query('Status')
        if status:
            parts = status.split(',')
            if len(parts) >= 3:
                reason = RESTART_REASONS.get(parts[1], parts[1])
                log(f'  Restart reason     : {reason}')
                log(f'  Supply voltage     : {parts[2]} V')
            else:
                log(f'  Status             : {status}')

        # Device name: "?NAME,<name>"
        name = self._query('Name,?')
        if name:
            log(f'  Device name        : {name}')

        # Calibration status: "?CAL,<n>"
        cal = self._query('Cal,?')
        if cal:
            parts = cal.split(',')
            n = parts[-1] if parts else '?'
            log(f'  Calibration points : {n}  ({"calibrated" if n not in ("0", "?") else "NOT calibrated"})')

        # LED state: "?L,<0|1>"
        led = self._query('L,?')
        if led:
            log(f'  LED state          : {led}')

        # Force a known, deterministic output format: both mg/L and percent
        # saturation enabled, in that order.
        self._query('O,mg,1', require_data=False)
        self._query('O,%,1', require_data=False)
        out_cfg = self._query('O,?')
        log(f'  Output fields      : {out_cfg or "(no response)"}')

        # Take a startup burst of readings to confirm the probe is live.
        log(f'  Taking {self.startup_samples} test readings...')
        for k in range(self.startup_samples):
            mgl, sat = self._read_do()
            if mgl is None:
                log(f'    reading {k + 1}: <no data>')
            else:
                log(f'    reading {k + 1}: {mgl:.3f} mg/L, {sat:.1f} %sat')
            time.sleep(0.3)
        log('===========================================================')

    # ------------------------------------------------------------------ #
    #  Readings                                                           #
    # ------------------------------------------------------------------ #

    def _read_do(self):
        """Take a single reading with 'R'. Returns (mg_l, percent_sat), each
        None if unavailable/unparseable."""
        reply = self._query('R')
        if not reply:
            return None, None
        parts = reply.split(',')
        try:
            mgl = float(parts[0])
        except (ValueError, IndexError):
            mgl = None
        sat = None
        if len(parts) >= 2:
            try:
                sat = float(parts[1])
            except ValueError:
                sat = None
        return mgl, sat

    def _maybe_send_temp_compensation(self):
        if self.latest_temp_c is None:
            return
        if (self._last_temp_sent is not None
                and abs(self.latest_temp_c - self._last_temp_sent) < self.temp_comp_deadband):
            return
        self._query(f'T,{self.latest_temp_c:.2f}', require_data=False)
        self._last_temp_sent = self.latest_temp_c

    def _on_temperature(self, msg):
        self.latest_temp_c = float(msg.temperature)

    def _poll_once(self):
        self._maybe_send_temp_compensation()

        mgl, sat = self._read_do()
        if mgl is None:
            self.get_logger().warn('No reading from EZO-DO', throttle_duration_sec=5.0)
            return

        self.get_logger().info(
            'DO reading: {:.3f} mg/L, {} %sat'.format(
                mgl, '{:.1f}'.format(sat) if sat is not None else 'n/a')
        )

        self.mgl_pub.publish(Float64(data=mgl))
        if sat is not None:
            self.sat_pub.publish(Float64(data=sat))


def main(args=None):
    node = None
    try:
        rclpy.init(args=args)
        node = AtlasDONode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.dev.close()
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
