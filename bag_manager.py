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

With auto_record:=true (how start_ros.sh runs it), one continuous recording
starts ~15s after boot and runs until shutdown or power cut — one bag per
boot/mission (changed 2026-07-14 from cycling 60s bags). The recorder splits
the bag into SPLIT_SECONDS files inside that single directory and
zstd-compresses each file as it closes (`--compression-mode file
--compression-format zstd`), so a power cut costs only the active file's
compression (it stays plain .mcap) and metadata.yaml — bag_uploader.py
uploads such "unclean" bags anyway on the next boot.

With record_on_arm:=true, recording instead starts when the FCU arms and
stops when it disarms. The services above still work for bench tests. New
recordings are refused when the disk has less than min_free_gb (default
5 GB) free.

Recording captures the camera views and MAVROS only (RECORD_TOPICS below,
per user request 2026-07-13 — notably NOT /disparity). Storage is mcap
(rosbag2's Jazzy default) — files land as <bag_dir>/<name>_N.mcap.zstd.
"""

import os
import shutil
import signal
import subprocess
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State
from std_msgs.msg import String
from std_srvs.srv import Trigger

BAGS_DIR = Path.home() / 'bags'
QOS_YAML = str(Path.home() / 'bag_qos.yaml')
FASTRTPS = str(Path.home() / 'fastdds_udp.xml')

# bag_qos.yaml sets explicit QoS overrides for the ~10 topics whose default
# matching was unreliable (its own header comment lists them). That file is
# independent of what actually gets recorded below — it only kicks in for
# topics it names, and every other topic already falls back to rosbag2's
# automatic QoS matching.

# ── Recording: camera views + MAVROS only ─────────────────────────────────
# Whitelist, per user request 2026-07-13: the camera views and MAVROS get
# recorded; /disparity (32FC1 800x600 = 1.92 MB/frame, the bulk of a
# record-everything bag) and everything else does not.
#
# "Camera view" means the */compressed JPEG topics (~118 KB/frame,
# ~2.4 MB/s per camera), not the raw bgr8 frames (~22 MB/s per camera —
# would fill the SD card in hours). If a /compressed publisher ever goes
# away, that camera silently stops being recorded — check with
# `ros2 bag info` after a config change. camera_info rides along because
# it's tiny and the images are useless without intrinsics.
RECORD_TOPICS = [
    '/left/camera/image_raw/compressed',
    '/right/camera/image_raw/compressed',
    '/left/camera/camera_info',
    '/right/camera/camera_info',
]
RECORD_REGEX = '^(' + '|'.join(RECORD_TOPICS) + r'|/mavros/.*)$'

# FASTRTPS must be ABSENT when recording — its presence causes 0 messages captured
RECORD_ENV = {k: v for k, v in os.environ.items()
              if k != 'FASTRTPS_DEFAULT_PROFILES_FILE'}

# Playback needs FASTRTPS so topics propagate to other nodes on the network
PLAY_ENV = {**os.environ, 'FASTRTPS_DEFAULT_PROFILES_FILE': FASTRTPS}


SPLIT_SECONDS = 300         # roll to a new file inside the bag dir this
                            # often; each closed file zstd-compresses right
                            # away, so a power cut loses at most the active
                            # file's compression, never earlier files

# `--compression-mode file` zstd-compresses each file in one shot when it
# closes (on split or on SIGINT), not incrementally while it writes.
# Measured ~9.6s of compression for a ~47s/152 MiB segment on this Pi
# (2026-07-13); the final file at stop can be a full SPLIT_SECONDS long,
# i.e. ~60s of compression. RECORD_STOP_TIMEOUT gives that step real
# headroom before we escalate to SIGKILL, which would otherwise risk
# truncating the .zstd output or leaving metadata.yaml unwritten.
RECORD_STOP_TIMEOUT = 90    # seconds to wait for `ros2 bag record` to
                             # finish compressing + exit after SIGINT


class BagManager(Node):
    def __init__(self):
        super().__init__('bag_manager')
        BAGS_DIR.mkdir(exist_ok=True)

        self.declare_parameter('play_bag', '')
        self.declare_parameter('auto_record', True)   # set False to disable
        self.declare_parameter('record_on_arm', False)  # record while FCU armed
        self.declare_parameter('min_free_gb', 5.0)    # refuse new bags below this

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

        # Auto-record: wait 15s for topics to come up, then one recording
        # that runs until shutdown/power cut
        if self.get_parameter('auto_record').get_parameter_value().bool_value:
            self._auto_start_timer = self.create_timer(15.0, self._auto_start_once)

        # Record-on-arm: start on FCU arm, stop on disarm, cycle while armed.
        self._last_armed = None
        if self.get_parameter('record_on_arm').get_parameter_value().bool_value:
            self.create_subscription(State, '/mavros/state', self._on_fcu_state, 10)
            self.get_logger().info('Record-on-arm enabled (watching /mavros/state)')

        self.get_logger().info('Bag manager ready.')

    # ── properties ───────────────────────────────────────────────────────────

    @property
    def _recording(self):
        return self._rec_proc is not None and self._rec_proc.poll() is None

    @property
    def _playing(self):
        return self._play_proc is not None and self._play_proc.poll() is None

    # ── auto-record ──────────────────────────────────────────────────────────

    def _auto_start_once(self, timer_fired=None):
        """Called once after 15s startup delay. Starts the mission recording."""
        # Destroy the one-shot timer so it doesn't fire again
        if hasattr(self, '_auto_start_timer'):
            self.destroy_timer(self._auto_start_timer)
        self._do_start_recording()
        self.get_logger().info(
            f'Auto-record started — one bag until shutdown, '
            f'new file every {SPLIT_SECONDS}s')

    # ── record on FCU arm/disarm ────────────────────────────────────────────

    def _on_fcu_state(self, msg):
        armed = bool(msg.armed)
        if armed == self._last_armed:
            return
        was_armed = self._last_armed
        self._last_armed = armed
        if armed:
            self.get_logger().info('FCU armed — recording starts')
            self._do_start_recording()
        elif was_armed:  # armed → disarmed (ignore the startup None → False)
            self.get_logger().info('FCU disarmed — recording stops')
            self._do_stop_recording()

    # ── recording (shared helpers) ─────────────────────────────────────────

    def _do_start_recording(self):
        """Start a new bag recording. Returns (success, message)."""
        if self._recording:
            return False, 'Already recording'
        free_gb = shutil.disk_usage(BAGS_DIR).free / 1e9
        if free_gb < float(self.get_parameter('min_free_gb').value):
            msg = f'NOT recording: only {free_gb:.1f} GB free on disk'
            self.get_logger().error(msg)
            return False, msg
        if self._playing:
            self._kill(self._play_proc)
            self._play_proc = None

        bag = BAGS_DIR / datetime.now().strftime('%Y%m%d_%H%M%S')
        self._rec_proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', str(bag),
             '--qos-profile-overrides-path', QOS_YAML,
             '--regex', RECORD_REGEX,
             '--max-bag-duration', str(SPLIT_SECONDS),
             '--compression-mode', 'file', '--compression-format', 'zstd'],
            env=RECORD_ENV)
        self._rec_path = str(bag)

        self.get_logger().info(f'Recording → {bag.name}')
        return True, f'Recording → {bag.name}'

    def _do_stop_recording(self):
        """Stop current recording. Returns (success, message)."""
        if not self._recording:
            return False, 'Not recording'
        # RECORD_STOP_TIMEOUT (not the default 5s) — the recorder is
        # zstd-compressing the segment on SIGINT and needs room to finish.
        self._kill(self._rec_proc, timeout=RECORD_STOP_TIMEOUT)
        self._rec_proc = None
        name = Path(self._rec_path).name
        self.get_logger().info(f'Saved → {name}')
        return True, f'Saved → {name}'

    # ── recording (service callbacks) ──────────────────────────────────────

    def _start_rec(self, _, res):
        res.success, res.message = self._do_start_recording()
        return res

    def _stop_rec(self, _, res):
        res.success, res.message = self._do_stop_recording()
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

    def _kill(self, proc, timeout=5):
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=timeout)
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
        self._kill(self._rec_proc, timeout=RECORD_STOP_TIMEOUT)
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
