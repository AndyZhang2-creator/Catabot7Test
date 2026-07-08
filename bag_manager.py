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

With record_on_arm:=true (how start_ros.sh runs it), recording starts when
the FCU arms and stops when it disarms, cycling CYCLE_SECONDS segments while
armed. The services above still work for bench tests. New recordings are
refused when the disk has less than min_free_gb (default 5 GB) free.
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

TOPICS = [
    '/left/camera/image_raw/compressed',
    '/right/camera/image_raw/compressed',
    '/left/camera/camera_info',
    '/right/camera/camera_info',
    '/disparity',
    '/yolo/detections',
    '/mavlink/gps',
    '/atlas/rtd/temperature',
    '/atlas/rtd/raw',
    '/output/vec',
]

# FASTRTPS must be ABSENT when recording — its presence causes 0 messages captured
RECORD_ENV = {k: v for k, v in os.environ.items()
              if k != 'FASTRTPS_DEFAULT_PROFILES_FILE'}

# Playback needs FASTRTPS so topics propagate to other nodes on the network
PLAY_ENV = {**os.environ, 'FASTRTPS_DEFAULT_PROFILES_FILE': FASTRTPS}


CYCLE_SECONDS = 60          # auto-record cycle length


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
        self._auto = True           # tracks auto-cycle state

        self.create_service(Trigger, '/bag/record/start', self._start_rec)
        self.create_service(Trigger, '/bag/record/stop',  self._stop_rec)
        self.create_service(Trigger, '/bag/play/start',   self._start_play)
        self.create_service(Trigger, '/bag/play/stop',    self._stop_play)

        self._pub = self.create_publisher(String, '/bag/status', 10)
        self.create_timer(1.0, self._tick)

        # Auto-record: wait 15s for topics to come up, then start cycling
        self._cycle_timer = None
        if self.get_parameter('auto_record').get_parameter_value().bool_value:
            self._auto_start_timer = self.create_timer(15.0, self._auto_start_once)
        else:
            self._auto = False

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

    # ── auto-record cycle ────────────────────────────────────────────────────

    def _auto_start_once(self, timer_fired=None):
        """Called once after 15s startup delay. Starts first recording + cycle timer."""
        # Destroy the one-shot timer so it doesn't fire again
        if hasattr(self, '_auto_start_timer'):
            self.destroy_timer(self._auto_start_timer)
        self._do_start_recording()
        self._cycle_timer = self.create_timer(float(CYCLE_SECONDS), self._auto_cycle)
        self.get_logger().info(
            f'Auto-record started, cycling every {CYCLE_SECONDS}s')

    def _auto_cycle(self):
        """Stop current bag, save it, start a new one."""
        if not self._auto:
            return
        if self._recording:
            saved = Path(self._rec_path).name
            self._do_stop_recording()
            self.get_logger().info(f'Auto-cycle saved → {saved}')
        self._do_start_recording()

    # ── record on FCU arm/disarm ────────────────────────────────────────────

    def _on_fcu_state(self, msg):
        armed = bool(msg.armed)
        if armed == self._last_armed:
            return
        was_armed = self._last_armed
        self._last_armed = armed
        if armed:
            self.get_logger().info('FCU armed — recording starts')
            self._auto = True
            self._do_start_recording()
            self._restart_cycle_timer()
        elif was_armed:  # armed → disarmed (ignore the startup None → False)
            self.get_logger().info('FCU disarmed — recording stops')
            self._auto = False
            self._stop_cycle_timer()
            self._do_stop_recording()

    def _restart_cycle_timer(self):
        self._stop_cycle_timer()
        self._cycle_timer = self.create_timer(float(CYCLE_SECONDS), self._auto_cycle)

    def _stop_cycle_timer(self):
        if self._cycle_timer is not None:
            self.destroy_timer(self._cycle_timer)
            self._cycle_timer = None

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
        pattern = '^(' + '|'.join(t for t in TOPICS) + r'|/mavros/.*)$'
        self._rec_proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', str(bag),
             '--qos-profile-overrides-path', QOS_YAML,
             '--regex', pattern],
            env=RECORD_ENV)
        self._rec_path = str(bag)

        self.get_logger().info(f'Recording → {bag.name}')
        return True, f'Recording → {bag.name}'

    def _do_stop_recording(self):
        """Stop current recording. Returns (success, message)."""
        if not self._recording:
            return False, 'Not recording'
        self._kill(self._rec_proc)
        self._rec_proc = None
        name = Path(self._rec_path).name
        self.get_logger().info(f'Saved → {name}')
        return True, f'Saved → {name}'

    # ── recording (service callbacks) ──────────────────────────────────────

    def _start_rec(self, _, res):
        self._auto = True           # manual start also (re)enables auto-cycle
        res.success, res.message = self._do_start_recording()
        return res

    def _stop_rec(self, _, res):
        self._auto = False          # manual stop disables auto-cycle
        res.success, res.message = self._do_stop_recording()
        res.message += ' (auto-cycle paused)'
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
