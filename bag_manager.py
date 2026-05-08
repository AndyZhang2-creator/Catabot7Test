#!/usr/bin/env python3
"""
Bag manager node — record and play ROS 2 bags via services.

  ros2 service call /bag/record/start std_srvs/srv/Trigger
  ros2 service call /bag/record/stop  std_srvs/srv/Trigger

  ros2 service call /bag/play/start   std_srvs/srv/Trigger   (plays most recent)
  ros2 service call /bag/play/stop    std_srvs/srv/Trigger

  # To play a specific bag, set the parameter first:
  ros2 param set /bag_manager play_bag ~/bags/20260416_165931
  ros2 service call /bag/play/start std_srvs/srv/Trigger

  ros2 topic echo /bag/status
"""

import os
import signal
import subprocess
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

BAGS_DIR = Path.home() / 'bags'
QOS_YAML = str(Path.home() / 'bag_qos.yaml')
FASTRTPS = str(Path.home() / 'fastdds_udp.xml')

TOPICS = [
    '/left/camera/image_raw/compressed',
    '/right/camera/image_raw/compressed',
    '/left/camera/camera_info',
    '/right/camera/camera_info',
    '/disparity',
    '/yolo/detections',
    '/mavlink/gps',
    '/output/vec',
]

# FASTRTPS must be ABSENT when recording — its presence causes 0 messages captured
RECORD_ENV = {k: v for k, v in os.environ.items()
              if k != 'FASTRTPS_DEFAULT_PROFILES_FILE'}

# Playback needs FASTRTPS so topics propagate to other nodes on the network
PLAY_ENV = {**os.environ, 'FASTRTPS_DEFAULT_PROFILES_FILE': FASTRTPS}


class BagManager(Node):
    def __init__(self):
        super().__init__('bag_manager')
        BAGS_DIR.mkdir(exist_ok=True)

        self.declare_parameter('play_bag', '')

        self._rec_proc  = None
        self._play_proc = None
        self._republish_procs = []
        self._rec_path  = None
        self._play_path = None

        self.create_service(Trigger, '/bag/record/start', self._start_rec)
        self.create_service(Trigger, '/bag/record/stop',  self._stop_rec)
        self.create_service(Trigger, '/bag/play/start',   self._start_play)
        self.create_service(Trigger, '/bag/play/stop',    self._stop_play)

        self._pub = self.create_publisher(String, '/bag/status', 10)
        self.create_timer(1.0, self._tick)

        self.get_logger().info('Bag manager ready.')

    # ── properties ───────────────────────────────────────────────────────────

    @property
    def _recording(self):
        return self._rec_proc is not None and self._rec_proc.poll() is None

    @property
    def _playing(self):
        return self._play_proc is not None and self._play_proc.poll() is None

    # ── recording ────────────────────────────────────────────────────────────

    def _start_rec(self, _, res):
        if self._recording:
            res.success, res.message = False, 'Already recording'
            return res
        if self._playing:
            self._kill(self._play_proc)
            self._play_proc = None

        bag = BAGS_DIR / datetime.now().strftime('%Y%m%d_%H%M%S')
        # Record explicit topics + every /mavros/* topic via regex
        pattern = '^(' + '|'.join(t for t in TOPICS) + r'|/mavros/.*)$'
        self._rec_proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', str(bag),
             '--qos-profile-overrides-path', QOS_YAML,
             '--regex', pattern],
            env=RECORD_ENV)
        self._rec_path = str(bag)

        res.success = True
        res.message = f'Recording → {bag.name}'
        self.get_logger().info(res.message)
        return res

    def _stop_rec(self, _, res):
        if not self._recording:
            res.success, res.message = False, 'Not recording'
            return res

        self._kill(self._rec_proc)
        self._rec_proc = None
        res.success = True
        res.message = f'Saved → {Path(self._rec_path).name}'
        self.get_logger().info(res.message)
        return res

    # ── playback ─────────────────────────────────────────────────────────────

    def _start_play(self, _, res):
        if self._playing:
            res.success, res.message = False, 'Already playing'
            return res

        param = self.get_parameter('play_bag').get_parameter_value().string_value
        if param:
            bag = Path(param).expanduser()
        else:
            # pick most recent bag that actually has messages (size > 100KB)
            dirs = sorted(b for b in BAGS_DIR.iterdir() if b.is_dir())
            dirs = [b for b in dirs if sum(f.stat().st_size for f in b.rglob('*') if f.is_file()) > 100_000]
            if not dirs:
                res.success, res.message = False, 'No non-empty bags in ~/bags/'
                return res
            bag = dirs[-1]

        if not bag.exists():
            res.success, res.message = False, f'Not found: {bag}'
            return res

        self._play_proc = subprocess.Popen(
            ['ros2', 'bag', 'play', '--loop', str(bag)], env=PLAY_ENV)
        self._play_path = str(bag)

        # Decompress /left|/right /image_raw/compressed → /image_raw so RViz works.
        # Bags now store compressed images to save space; live consumers expect raw.
        for side in ('left', 'right'):
            self._republish_procs.append(subprocess.Popen(
                ['ros2', 'run', 'image_transport', 'republish',
                 'compressed', 'raw',
                 '--ros-args',
                 '-r', f'in/compressed:=/{side}/camera/image_raw/compressed',
                 '-r', f'out:=/{side}/camera/image_raw'],
                env=PLAY_ENV))

        res.success = True
        res.message = f'Playing → {bag.name}'
        self.get_logger().info(res.message)
        return res

    def _stop_play(self, _, res):
        if not self._playing:
            res.success, res.message = False, 'Not playing'
            return res

        self._kill(self._play_proc)
        self._play_proc = None
        for p in self._republish_procs:
            self._kill(p)
        self._republish_procs = []
        res.success = True
        res.message = 'Playback stopped'
        self.get_logger().info(res.message)
        return res

    # ── helpers ──────────────────────────────────────────────────────────────

    def _kill(self, proc):
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()

    def _tick(self):
        if self._recording:
            status = f'RECORDING {Path(self._rec_path).name}'
        elif self._playing:
            status = f'PLAYING {Path(self._play_path).name}'
        else:
            status = 'IDLE'
        msg = String()
        msg.data = status
        self._pub.publish(msg)

    def destroy_node(self):
        self._kill(self._rec_proc)
        self._kill(self._play_proc)
        for p in self._republish_procs:
            self._kill(p)
        super().destroy_node()


def main():
    rclpy.init()
    node = BagManager()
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
