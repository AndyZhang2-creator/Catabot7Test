#!/usr/bin/env python3
"""
Kills stuck camera_ros nodes so the restart loop in start_ros.sh revives them.
A camera is "stuck" when its topic publishes no frames for STALE_SEC seconds.
"""

import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

STALE_SEC = 30   # seconds without a frame → kill (was 15, but IMX219 cold boot can take 15-20s after a restart)
GRACE_SEC = 60   # startup grace period before watchdog activates (was 40)
CHECK_SEC = 5    # check interval

QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


class CameraWatchdog(Node):
    def __init__(self):
        super().__init__('camera_watchdog')
        now = time.time()
        self._last  = {'left': now, 'right': now}
        self._start = now

        self.create_subscription(Image, '/left/camera/image_raw',
                                 lambda _: self._bump('left'), QOS)
        self.create_subscription(Image, '/right/camera/image_raw',
                                 lambda _: self._bump('right'), QOS)
        self.create_timer(CHECK_SEC, self._check)
        self.get_logger().info('Camera watchdog started (grace period %ds).' % GRACE_SEC)

    def _bump(self, side):
        self._last[side] = time.time()

    def _check(self):
        now = time.time()
        if now - self._start < GRACE_SEC:
            return

        for side, cam_id in (('left', 1), ('right', 0)):
            age = now - self._last[side]
            if age > STALE_SEC:
                self.get_logger().warn(
                    f'[watchdog] {side} camera stale ({age:.0f}s) — restarting'
                )
                self._kill(cam_id)
                self._last[side] = now  # reset so we don't kill again immediately

    def _kill(self, cam_id):
        res = subprocess.run(['pgrep', '-f', f'camera:={cam_id}'],
                             capture_output=True, text=True)
        for pid_str in res.stdout.strip().split('\n'):
            if not pid_str:
                continue
            try:
                pid = int(pid_str)
                os.kill(pid, signal.SIGTERM)
                self.get_logger().info(f'[watchdog] Sent SIGTERM to pid {pid}')
            except (ProcessLookupError, ValueError):
                pass


def main():
    rclpy.init()
    node = CameraWatchdog()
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
