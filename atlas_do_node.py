#!/usr/bin/env python3
"""
atlas_do_node.py
ROS 2 node for an Atlas Scientific EZO-DO (dissolved oxygen) circuit on a
*non-isolated* carrier board, wired to the Raspberry Pi I2C bus.

Carrier board -> Pi wiring (6 pads on the carrier):
    VCC  -> Pi 3.3V          (physical pin 1)   *3.3V, NOT 5V*
    GND  -> Pi GND           (physical pin 6)
    TX   -> Pi SDA / GPIO2   (physical pin 3)   TX doubles as SDA in I2C mode
    RX   -> Pi SCL / GPIO3   (physical pin 5)   RX doubles as SCL in I2C mode
    PRB  -> probe signal pin
    PGND -> probe ground pin(s)

The circuit must be in I2C mode (LED cyan). From factory UART mode, switch it
once with the command "I2C,97" at 9600 baud; it reboots as I2C device 0x61.

EZO I2C protocol: write the ASCII command bytes to the device address, wait
for the processing delay (600 ms for a DO reading), then read up to 31 bytes.
The first byte is a response code (1 = ok, 2 = syntax error, 254 = still
processing, 255 = no data); the rest is a null-padded ASCII payload.

Published topics:
    /atlas/do/dissolved_oxygen   std_msgs/Float64   (mg/L)
    /atlas/do/saturation         std_msgs/Float64   (% air saturation, only
                                                     if enabled with "O,%,1")

Subscribed topics:
    /atlas/rtd/temperature       sensor_msgs/Temperature
        Used for temperature compensation: when the water temperature drifts
        more than 0.3 C from the last value sent, the node sends "T,<celsius>"
        so the DO reading stays accurate. Disable with temp_compensation:=false.

Works unchanged on a Jetson Nano / Orin — only the i2c_bus parameter may
differ (check `ls /dev/i2c-*` and `i2cdetect -l` there).
"""

import fcntl
import os
import threading
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from sensor_msgs.msg import Temperature


# From <linux/i2c-dev.h>: select the slave address for subsequent read/write
I2C_SLAVE = 0x0703

# EZO I2C response codes (first byte of every read)
EZO_OK = 1
EZO_SYNTAX_ERROR = 2
EZO_STILL_PROCESSING = 254
EZO_NO_DATA = 255

# Restart-reason codes reported by the EZO "Status" command
RESTART_REASONS = {
    'P': 'powered off',
    'S': 'software reset',
    'B': 'brown-out',
    'W': 'watchdog',
    'U': 'unknown / first run',
}


class AtlasDONode(Node):
    def __init__(self):
        super().__init__('atlas_do')

        # --- parameters -------------------------------------------------- #
        self.declare_parameter('i2c_bus', 1)          # /dev/i2c-1 on a Pi; often 7 on a Jetson Orin
        self.declare_parameter('i2c_address', 0x61)   # EZO-DO default (97)
        self.declare_parameter('publish_rate_hz', 1.0)
        self.declare_parameter('startup_samples', 5)
        self.declare_parameter('temp_compensation', True)
        self.declare_parameter('temperature_topic', '/atlas/rtd/temperature')

        bus = int(self.get_parameter('i2c_bus').value)
        self.address = int(self.get_parameter('i2c_address').value)
        rate = float(self.get_parameter('publish_rate_hz').value)
        self.startup_samples = int(self.get_parameter('startup_samples').value)

        # Whether the circuit reports % saturation alongside mg/L (read at startup)
        self.has_saturation = False

        # Temperature compensation state: latest reading from the RTD node and
        # the value last written to the chip.
        self._temp_latest = None
        self._temp_sent = None

        # I2C access is shared between the timer and the temperature callback.
        self._lock = threading.Lock()

        # --- publishers -------------------------------------------------- #
        self.do_pub = self.create_publisher(Float64, '/atlas/do/dissolved_oxygen', 10)
        self.sat_pub = self.create_publisher(Float64, '/atlas/do/saturation', 10)

        # --- open the I2C device ----------------------------------------- #
        dev = f'/dev/i2c-{bus}'
        self.get_logger().info(f'Opening EZO-DO on {dev} @ 0x{self.address:02X}')
        try:
            self.fd = os.open(dev, os.O_RDWR)
            fcntl.ioctl(self.fd, I2C_SLAVE, self.address)
        except OSError as e:
            raise RuntimeError(
                f'Cannot open {dev} (addr 0x{self.address:02X}): {e}. Check that '
                'dtparam=i2c_arm=on is set, the user is in the i2c group, and '
                '`i2cdetect -y 1` shows 61. LED must be cyan (I2C mode).'
            )

        self._startup()

        # Live polling timer
        period = 1.0 / rate if rate > 0 else 1.0
        self._timer = self.create_timer(period, self._poll_once)

        if bool(self.get_parameter('temp_compensation').value):
            topic = self.get_parameter('temperature_topic').value
            self.create_subscription(Temperature, topic, self._on_temperature, 10)
            self.get_logger().info(f'Temperature compensation from {topic}')

    # ------------------------------------------------------------------ #
    #  Low-level EZO I2C transport                                        #
    # ------------------------------------------------------------------ #

    def _query(self, cmd, wait=0.9):
        """Send an EZO command and read the reply.

        Returns (code, payload) where code is the EZO response byte and
        payload is the ASCII text after it ('' when there is none).
        """
        with self._lock:
            try:
                os.write(self.fd, cmd.encode('ascii'))
            except OSError as e:
                self.get_logger().warn(f'I2C write failed for {cmd!r}: {e}')
                return EZO_NO_DATA, ''

            time.sleep(wait)
            raw = b'\xff'
            for _ in range(4):
                try:
                    raw = os.read(self.fd, 31)
                except OSError as e:
                    self.get_logger().warn(f'I2C read failed for {cmd!r}: {e}')
                    return EZO_NO_DATA, ''
                if raw and raw[0] == EZO_STILL_PROCESSING:
                    time.sleep(0.2)
                    continue
                break

        code = raw[0] if raw else EZO_NO_DATA
        payload = raw[1:].split(b'\x00')[0].decode('ascii', 'replace').strip()
        return code, payload

    # ------------------------------------------------------------------ #
    #  Startup interrogation                                              #
    # ------------------------------------------------------------------ #

    def _startup(self):
        log = self.get_logger().info

        log('================ Atlas Scientific EZO-DO =================')

        # Device info: "?I,DO,<firmware>"
        code, info = self._query('i', wait=0.35)
        log(f'  Device info        : {info if code == EZO_OK else "(no response)"}')
        if code != EZO_OK:
            self.get_logger().warn(
                'No reply from EZO-DO. Check: LED is cyan (I2C mode), TX->pin 3 '
                'and RX->pin 5 wiring, 3.3V power, and `i2cdetect -y 1` shows 61.'
            )
            return

        # Supply voltage + restart reason: "?STATUS,<reason>,<volts>"
        code, status = self._query('Status', wait=0.35)
        if code == EZO_OK and status:
            parts = status.split(',')
            if len(parts) >= 3:
                log(f'  Restart reason     : {RESTART_REASONS.get(parts[1], parts[1])}')
                log(f'  Supply voltage     : {parts[2]} V')

        # Calibration status: "?Cal,<0|1>"
        code, cal = self._query('Cal,?', wait=0.35)
        if code == EZO_OK and cal:
            n = cal.split(',')[-1]
            log(f'  Calibration points : {n}  ({"calibrated" if n not in ("0",) else "NOT calibrated — run Cal in air"})')

        # Enabled output fields: "?O,mg" or "?O,mg,%"
        code, out = self._query('O,?', wait=0.35)
        if code == EZO_OK and out:
            fields = [f.strip().lower() for f in out.split(',')[1:]]
            self.has_saturation = '%' in fields
            log(f'  Output fields      : {", ".join(fields) if fields else "(none)"}')

        # Take a startup burst of readings to confirm the probe is live.
        log(f'  Taking {self.startup_samples} test readings...')
        for k in range(self.startup_samples):
            mgl, sat = self._read_do()
            if mgl is None:
                log(f'    reading {k + 1}: <no data>')
            else:
                extra = f'  ({sat:.1f} %sat)' if sat is not None else ''
                log(f'    reading {k + 1}: {mgl:.2f} mg/L{extra}')
            time.sleep(0.3)
        log('=========================================================')

    # ------------------------------------------------------------------ #
    #  Readings                                                           #
    # ------------------------------------------------------------------ #

    def _read_do(self):
        """Take a single reading with 'R'. Returns (mg_per_l, saturation)."""
        # A DO reading takes ~600 ms; give it room.
        code, payload = self._query('R', wait=0.9)
        if code != EZO_OK or not payload:
            return None, None
        parts = payload.split(',')
        try:
            mgl = float(parts[0])
        except ValueError:
            return None, None
        sat = None
        if len(parts) > 1:
            try:
                sat = float(parts[1])
            except ValueError:
                pass
        return mgl, sat

    def _on_temperature(self, msg):
        self._temp_latest = float(msg.temperature)

    def _maybe_send_temp_compensation(self):
        t = self._temp_latest
        if t is None or not (-5.0 < t < 60.0):
            return
        if self._temp_sent is not None and abs(t - self._temp_sent) < 0.3:
            return
        code, _ = self._query(f'T,{t:.2f}', wait=0.35)
        if code == EZO_OK:
            self._temp_sent = t
            self.get_logger().info(f'Temperature compensation set to {t:.2f} C')

    def _poll_once(self):
        self._maybe_send_temp_compensation()

        mgl, sat = self._read_do()
        if mgl is None:
            self.get_logger().warn('No reading from EZO-DO',
                                   throttle_duration_sec=5.0)
            return

        extra = f'  ({sat:.1f} %sat)' if sat is not None else ''
        self.get_logger().info(f'DO: {mgl:.2f} mg/L{extra}')

        msg = Float64()
        msg.data = mgl
        self.do_pub.publish(msg)

        if sat is not None:
            s = Float64()
            s.data = sat
            self.sat_pub.publish(s)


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
                os.close(node.fd)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
