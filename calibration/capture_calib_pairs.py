#!/usr/bin/env python3
"""
capture_calib_pairs.py — headless synchronized stereo checkerboard capture.

Subscribes to /left/camera/image_raw and /right/camera/image_raw (via
message_filters.ApproximateTimeSynchronizer), runs checkerboard detection on
both frames every time a synced pair arrives, and auto-saves a pair of PNGs
to calibration/captures/ whenever the board is found in BOTH images AND its
corners have moved enough since the last saved pair (so you don't end up
with 50 near-identical frames from holding the board still).

This Pi is headless (no display, no rqt), so instead of an OpenCV preview
window this serves a live status page at:

    http://<pi-ip>:5002/

showing the latest annotated left/right frames (drawChessboardCorners),
the running pair count, and a coverage heat grid of where in the frame the
board has been seen. Ports 5000 (electromagnet UI) and 5001 (sensor
dashboard) are already taken on this system, hence :5002.

--cols/--rows are INNER corner counts — the corner INTERSECTIONS where four
squares meet, not the number of squares. Get this wrong and the board will
either never be detected, or will be detected with the wrong physical scale.
Defaults below match this project's board (9x6 inner corners, 22 mm
squares) — override with --cols/--rows/--square if you're using a different
board. The values in effect are always printed at startup.

--pattern tags switches detection from the checkerboard to a grid of
ArUco/AprilTag markers: --tags-x by --tags-y tags, each --tag metres wide,
separated by --sep metres. The tag dictionary is identified automatically
from the video (or forced with e.g. --dict DICT_4X4_50), and marker ids
are assumed to run first-id..first-id+N-1 in row-major order — the layout
every common board generator produces. Partial views count: a pair saves
whenever at least --min-markers tags are seen by BOTH cameras, so the
board may hang off the frame edge (handy for corner coverage). Tag
captures land in calibration/captures_tags/ by default so they don't mix
with checkerboard captures.

Usage:
    python3 calibration/capture_calib_pairs.py
    python3 calibration/capture_calib_pairs.py --cols 9 --rows 6 --square 0.022
    python3 calibration/capture_calib_pairs.py --cols 8 --rows 5 --square 0.022   # if 9x6 turns out to mean squares, not corners
    python3 calibration/capture_calib_pairs.py --pattern tags --tags-x 5 --tags-y 3 --tag 0.040 --sep 0.010

Ctrl-C to stop. Capture does not touch ~/.ros/camera_info/ or restart any
camera node — it only reads image topics and writes PNGs.
"""
import argparse
import json
import logging
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from message_filters import Subscriber, ApproximateTimeSynchronizer
from cv_bridge import CvBridge
from flask import Flask, Response, jsonify
from werkzeug.serving import make_server

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_OUT_DIR = SCRIPT_DIR / "captures"

# catabot-7's board, as confirmed by the user: 9x6 INNER corners, 22 mm
# squares. These are defaults, not hidden behavior — they're printed at
# startup every run, and any of --cols/--rows/--square overrides them.
DEFAULT_COLS = 9
DEFAULT_ROWS = 6
DEFAULT_SQUARE = 0.022

# The tag board on hand (2026-07-16): 5x3 ArUco/AprilTag markers, 40 mm
# edges, 10 mm gaps between tags. Dictionary auto-identified by default.
DEFAULT_TAGS_OUT_DIR = SCRIPT_DIR / "captures_tags"
DEFAULT_TAGS_X = 5
DEFAULT_TAGS_Y = 3
DEFAULT_TAG = 0.040
DEFAULT_SEP = 0.010
DEFAULT_MIN_MARKERS = 6

# Probed in this order until one decodes >= 3 markers in a frame. Only the
# _1000 variant of each ArUco family is probed: OpenCV's predefined
# dictionaries are prefix-nested (DICT_4X4_50 is the first 50 entries of
# DICT_4X4_1000), so the _1000 dictionary decodes any smaller sibling's
# markers with the same ids.
TAG_CANDIDATE_DICTS = (
    'DICT_4X4_1000', 'DICT_5X5_1000', 'DICT_6X6_1000', 'DICT_7X7_1000',
    'DICT_ARUCO_ORIGINAL', 'DICT_APRILTAG_16h5', 'DICT_APRILTAG_25h9',
    'DICT_APRILTAG_36h10', 'DICT_APRILTAG_36h11',
)

COVERAGE_GRID_COLS = 4
COVERAGE_GRID_ROWS = 3

# Floor between processed pairs. Detection is the expensive part; without
# a cap it eats the whole core and the preview frames go stale on this
# loaded Pi. Tag detection easily keeps up at this rate; checkerboard
# detection self-limits by just taking longer per frame.
DETECT_INTERVAL = 0.15

PAGE_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Calib Capture — catabot-7</title>
<style>
  body { margin: 0; font-family: system-ui, sans-serif; background: #10151c;
         color: #e8edf4; }
  header { padding: 14px 20px; border-bottom: 1px solid #232c38;
           display: flex; justify-content: space-between; align-items: baseline;
           flex-wrap: wrap; gap: 8px; }
  h1 { font-size: 1.1rem; margin: 0; font-weight: 600; }
  #status { font-size: 0.85rem; color: #8b97a6; }
  #status.offline { color: #ff6b6b; }
  main { display: flex; flex-wrap: wrap; gap: 16px; padding: 20px; }
  .col { display: flex; flex-direction: column; gap: 6px; }
  .frames { display: flex; gap: 16px; flex-wrap: wrap; }
  .card { background: #1a2230; border: 1px solid #232c38; border-radius: 12px;
          padding: 12px; }
  .card img { display: block; max-width: 480px; width: 100%; border-radius: 6px; }
  .label { font-size: 0.85rem; color: #8b97a6; margin-bottom: 6px; }
  .stat { font-size: 2rem; font-weight: 700; font-variant-numeric: tabular-nums; }
  .stat .unit { font-size: 1rem; color: #8b97a6; margin-left: 6px; }
</style>
</head>
<body>
<header>
  <h1>Stereo calibration capture</h1>
  <span id="status">connecting&hellip;</span>
</header>
<main>
  <div class="col">
    <div class="card">
      <div class="label">pairs saved</div>
      <div class="stat"><span id="pairs">0</span></div>
      <div class="label" id="board-spec" style="margin-top:10px;"></div>
      <div class="label" id="thresholds"></div>
    </div>
    <div class="card">
      <div class="label">coverage (where the board has been seen)</div>
      <img id="coverage" src="/coverage.jpg" alt="coverage grid">
    </div>
  </div>
  <div class="frames">
    <div class="card">
      <div class="label">left (annotated)</div>
      <img class="stream" data-src="/stream/left" src="/stream/left" alt="left stream">
    </div>
    <div class="card">
      <div class="label">right (annotated)</div>
      <img class="stream" data-src="/stream/right" src="/stream/right" alt="right stream">
    </div>
  </div>
</main>
<script>
// The camera views are MJPEG push streams. An <img> MJPEG stream dies for
// good if the server restarts, so on a down->up transition re-attach them.
let down = false;
async function tick() {
  const status = document.getElementById('status');
  try {
    const d = await (await fetch('/status', {cache: 'no-store'})).json();
    status.textContent = 'updated ' + new Date().toLocaleTimeString();
    status.className = '';
    document.getElementById('pairs').textContent = d.pairs_saved;
    document.getElementById('board-spec').textContent = 'board: ' + d.board;
    document.getElementById('thresholds').textContent =
      'save if moved >= ' + d.min_movement_px + 'px, min interval ' + d.min_interval_s + 's' +
      (d.tags_seen ? ' — tags L/R/common: ' + d.tags_seen.left + '/' + d.tags_seen.right +
       '/' + d.tags_seen.common + ' (need ' + d.min_markers + ')' : '');
    if (down) {
      down = false;
      for (const el of document.querySelectorAll('img.stream'))
        el.src = el.dataset.src + '?t=' + Date.now();
    }
  } catch (e) {
    down = true;
    status.textContent = 'dashboard unreachable';
    status.className = 'offline';
  }
  document.getElementById('coverage').src = '/coverage.jpg?t=' + Date.now();
}
setInterval(tick, 700);
tick();
</script>
</body>
</html>
"""


def detect_corners(gray, cols, rows):
    """Detect the checkerboard's inner corners in a grayscale image.

    Tries cv2.findChessboardCornersSB first (more robust, built-in
    sub-pixel refinement); falls back to the classic findChessboardCorners
    + cornerSubPix pair if SB is unavailable or fails on this frame.

    Deliberately does NOT pass CALIB_CB_EXHAUSTIVE/ACCURACY here — that
    costs seconds per frame on this Pi and starves the live preview. The
    solver (calibrate_stereo.py) re-detects the saved PNGs offline with
    the exhaustive flags, so capture only needs a fast yes/no.

    Returns (found: bool, corners: Nx1x2 float32 array or None).
    """
    pattern = (cols, rows)
    try:
        found, corners = cv2.findChessboardCornersSB(gray, pattern)
        if found:
            return True, corners.astype(np.float32)
    except cv2.error:
        pass

    found, corners = cv2.findChessboardCorners(
        gray, pattern,
        flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
    if not found:
        return False, None
    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), term)
    return True, corners.astype(np.float32)


def _make_aruco_detector(dict_name):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(d, params)


class TagBoardTracker:
    """Detects a tags_x x tags_y grid of ArUco/AprilTag markers.

    The dictionary is auto-identified unless given: each frame probes the
    next candidate dictionary until one decodes >= 3 markers, then locks.
    Marker ids are assumed to run first_id..first_id+N-1 in row-major
    order; first_id is the smallest id ever seen unless given explicitly
    (so show the whole board once early on before poking it off-frame).
    """

    def __init__(self, tags_x, tags_y, tag_m, sep_m,
                 dict_name=None, first_id=None, log=print):
        self.tags_x, self.tags_y = tags_x, tags_y
        self.tag_m, self.sep_m = tag_m, sep_m
        self.n_tags = tags_x * tags_y
        self.dict_name = None
        self.first_id = first_id
        self._first_id_fixed = first_id is not None
        self._detector = None
        self._probe_idx = 0
        self._log = log
        if dict_name:
            self._lock(dict_name)

    def _lock(self, name):
        self._detector = _make_aruco_detector(name)
        self.dict_name = name

    def detect(self, gray):
        """Returns (by_id, corners, ids) — by_id maps int id -> (4,2) float32
        corner array; corners/ids are the raw detectMarkers outputs for
        drawing."""
        if self._detector is None:
            name = TAG_CANDIDATE_DICTS[self._probe_idx % len(TAG_CANDIDATE_DICTS)]
            self._probe_idx += 1
            corners, ids, _ = _make_aruco_detector(name).detectMarkers(gray)
            if ids is None or len(ids) < 3:
                return {}, (), None
            self._lock(name)
            self._log(f'tag dictionary identified: {name} ({len(ids)} markers, '
                      f'ids {sorted(int(i) for i in ids.flatten())})')
        else:
            corners, ids, _ = self._detector.detectMarkers(gray)
            if ids is None or len(ids) == 0:
                return {}, (), None

        flat_ids = [int(i) for i in ids.flatten()]
        if not self._first_id_fixed:
            lo = min(flat_ids)
            if self.first_id is None or lo < self.first_id:
                self.first_id = lo
                self._log(f'board id range assumed {lo}..{lo + self.n_tags - 1} '
                          f'(row-major, from smallest id seen so far)')
        lo = self.first_id
        by_id = {fid: corners[k].reshape(4, 2)
                 for k, fid in enumerate(flat_ids)
                 if lo <= fid < lo + self.n_tags}
        return by_id, corners, ids

    @staticmethod
    def draw(img, corners, ids):
        if ids is not None and len(ids):
            cv2.aruco.drawDetectedMarkers(img, corners, ids)


class CaptureNode(Node):
    def __init__(self, args):
        super().__init__('capture_calib_pairs')
        self.pattern = args.pattern
        self.cols = args.cols
        self.rows = args.rows
        self.square = args.square
        self.out_dir = Path(args.out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.min_move_px = args.min_movement
        self.min_interval_s = args.min_interval
        self.min_markers = args.min_markers

        self.tags = None
        self.last_saved_tags = None
        self.tag_stats = (0, 0, 0)  # markers seen: left, right, common
        if args.pattern == 'tags':
            self.tags = TagBoardTracker(
                args.tags_x, args.tags_y, args.tag, args.sep,
                dict_name=(None if args.dict == 'auto' else args.dict),
                first_id=(None if args.first_id < 0 else args.first_id),
                log=lambda m: self.get_logger().info(m))

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self._last_detect = 0.0
        self.pair_count = 0
        self.no_board_frames = 0
        self.last_saved_corners_left = None
        self.last_save_time = 0.0
        self.img_w = None
        self.img_h = None
        self.coverage_counts = np.zeros((COVERAGE_GRID_ROWS, COVERAGE_GRID_COLS), dtype=int)

        self.frame_cond = threading.Condition()
        self.frame_seq = {'left': 0, 'right': 0}
        self.latest_jpg = {'left': None, 'right': None}

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                          history=HistoryPolicy.KEEP_LAST, depth=5)
        self.left_sub = Subscriber(self, Image, '/left/camera/image_raw', qos_profile=qos)
        self.right_sub = Subscriber(self, Image, '/right/camera/image_raw', qos_profile=qos)
        # Left/right free-run independently on this rig (see disparity_node.py
        # notes on stamp drift), so allow a generous slop; this tool only
        # needs a roughly-simultaneous pair, not tight sync.
        self.sync = ApproximateTimeSynchronizer(
            [self.left_sub, self.right_sub], queue_size=10, slop=0.3)
        self.sync.registerCallback(self.cb)

        self.get_logger().info(
            f'capture_calib_pairs up: {self.board_desc()}, saving to {self.out_dir}')

    def board_desc(self):
        if self.tags is not None:
            return (f'{self.tags.tags_x}x{self.tags.tags_y} tags, '
                    f'{self.tags.tag_m * 1000:.0f} mm + {self.tags.sep_m * 1000:.0f} mm gap, '
                    f'dict {self.tags.dict_name or "auto (probing)"}')
        return f'{self.cols}x{self.rows} inner corners, {self.square * 1000:.1f} mm squares'

    def cb(self, left_msg, right_msg):
        now = time.monotonic()
        if now - self._last_detect < DETECT_INTERVAL:
            return
        self._last_detect = now
        try:
            left_bgr = self.bridge.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')
            right_bgr = self.bridge.imgmsg_to_cv2(right_msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge conversion failed ({left_msg.encoding}/{right_msg.encoding}): {e}')
            return

        if self.img_h is None:
            self.img_h, self.img_w = left_bgr.shape[:2]

        gray_l = cv2.cvtColor(left_bgr, cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(right_bgr, cv2.COLOR_BGR2GRAY)

        if self.tags is not None:
            self._cb_tags(left_bgr, right_bgr, gray_l, gray_r)
            return

        found_l, corners_l = detect_corners(gray_l, self.cols, self.rows)
        found_r, corners_r = detect_corners(gray_r, self.cols, self.rows)

        annotated_l = left_bgr.copy()
        annotated_r = right_bgr.copy()
        if corners_l is not None:
            cv2.drawChessboardCorners(annotated_l, (self.cols, self.rows), corners_l, found_l)
        if corners_r is not None:
            cv2.drawChessboardCorners(annotated_r, (self.cols, self.rows), corners_r, found_r)

        if not (found_l and found_r):
            self.no_board_frames += 1
            if self.no_board_frames == 1 or self.no_board_frames % 60 == 0:
                miss = 'left' if not found_l else ('right' if not found_r else 'both')
                self.get_logger().info(
                    f'board not found ({miss}) — check that --cols/--rows are INNER corner '
                    f'counts (currently {self.cols}x{self.rows}), not square counts; if the '
                    f'board is clearly in frame and this never clears, try --cols {self.cols - 1} '
                    f'--rows {self.rows - 1}')
            self._publish_frames(annotated_l, annotated_r)
            return
        self.no_board_frames = 0

        moved_enough = self.last_saved_corners_left is None
        if not moved_enough:
            prev = self.last_saved_corners_left.reshape(-1, 2)
            cur = corners_l.reshape(-1, 2)
            if prev.shape == cur.shape:
                disp = float(np.mean(np.linalg.norm(cur - prev, axis=1)))
                moved_enough = disp >= self.min_move_px
            else:
                moved_enough = True

        debounced = (time.time() - self.last_save_time) < self.min_interval_s

        if moved_enough and not debounced:
            self._save_pair(left_bgr, right_bgr, corners_l)

        self._publish_frames(annotated_l, annotated_r)

    def _cb_tags(self, left_bgr, right_bgr, gray_l, gray_r):
        by_l, corners_raw_l, ids_raw_l = self.tags.detect(gray_l)
        by_r, corners_raw_r, ids_raw_r = self.tags.detect(gray_r)

        annotated_l = left_bgr.copy()
        annotated_r = right_bgr.copy()
        self.tags.draw(annotated_l, corners_raw_l, ids_raw_l)
        self.tags.draw(annotated_r, corners_raw_r, ids_raw_r)

        common = sorted(set(by_l) & set(by_r))
        with self.lock:
            self.tag_stats = (len(by_l), len(by_r), len(common))

        if len(common) < self.min_markers:
            self.no_board_frames += 1
            if self.no_board_frames == 1 or self.no_board_frames % 60 == 0:
                self.get_logger().info(
                    f'tags seen: left={len(by_l)} right={len(by_r)} '
                    f'common={len(common)} (need >= {self.min_markers} in both); '
                    f'dictionary: {self.tags.dict_name or "still probing"}')
            self._publish_frames(annotated_l, annotated_r)
            return
        self.no_board_frames = 0

        moved_enough = True
        if self.last_saved_tags:
            shared = set(self.last_saved_tags) & set(by_l)
            if len(shared) >= 3:
                disp = float(np.mean([np.linalg.norm(
                    by_l[i] - self.last_saved_tags[i], axis=1).mean()
                    for i in shared]))
                moved_enough = disp >= self.min_move_px

        debounced = (time.time() - self.last_save_time) < self.min_interval_s
        if moved_enough and not debounced:
            flat = np.concatenate([by_l[i] for i in common], axis=0)
            self._save_pair(left_bgr, right_bgr, flat,
                            tag_map={i: c.copy() for i, c in by_l.items()})
            self._write_board_json()

        self._publish_frames(annotated_l, annotated_r)

    def _write_board_json(self):
        """Record the board spec next to the captures so calibrate_stereo.py
        picks up the same dictionary and id range without re-probing."""
        info = {'pattern': 'tags', 'dict': self.tags.dict_name,
                'first_id': self.tags.first_id,
                'tags_x': self.tags.tags_x, 'tags_y': self.tags.tags_y,
                'tag_m': self.tags.tag_m, 'sep_m': self.tags.sep_m}
        (self.out_dir / 'tag_board.json').write_text(
            json.dumps(info, indent=2) + '\n')

    def _save_pair(self, left_bgr, right_bgr, corners_l, tag_map=None):
        ts = datetime.now().strftime('%Y%m%d_%H%M%S_%f')[:-3]
        left_path = self.out_dir / f'{ts}_left.png'
        right_path = self.out_dir / f'{ts}_right.png'
        cv2.imwrite(str(left_path), left_bgr)
        cv2.imwrite(str(right_path), right_bgr)

        with self.lock:
            self.pair_count += 1
            pair_n = self.pair_count
            if tag_map is None:
                self.last_saved_corners_left = corners_l.copy()
            else:
                self.last_saved_tags = tag_map
            self.last_save_time = time.time()
            cx, cy = corners_l.reshape(-1, 2).mean(axis=0)
            gx = min(int(cx / max(self.img_w, 1) * COVERAGE_GRID_COLS), COVERAGE_GRID_COLS - 1)
            gy = min(int(cy / max(self.img_h, 1) * COVERAGE_GRID_ROWS), COVERAGE_GRID_ROWS - 1)
            self.coverage_counts[gy, gx] += 1

        self.get_logger().info(
            f'[{pair_n:03d}] saved {left_path.name} / {right_path.name} '
            f'(centroid=({cx:.0f},{cy:.0f}))')

    def _publish_frames(self, annotated_l, annotated_r):
        ok_l, buf_l = cv2.imencode('.jpg', annotated_l, [cv2.IMWRITE_JPEG_QUALITY, 80])
        ok_r, buf_r = cv2.imencode('.jpg', annotated_r, [cv2.IMWRITE_JPEG_QUALITY, 80])
        with self.frame_cond:
            if ok_l:
                self.latest_jpg['left'] = buf_l.tobytes()
                self.frame_seq['left'] += 1
            if ok_r:
                self.latest_jpg['right'] = buf_r.tobytes()
                self.frame_seq['right'] += 1
            self.frame_cond.notify_all()

    def render_coverage_jpg(self):
        cell_w, cell_h = 130, 90
        img = np.full((COVERAGE_GRID_ROWS * cell_h, COVERAGE_GRID_COLS * cell_w, 3), 26, dtype=np.uint8)
        with self.lock:
            counts = self.coverage_counts.copy()
        max_c = max(1, int(counts.max()))
        for gy in range(COVERAGE_GRID_ROWS):
            for gx in range(COVERAGE_GRID_COLS):
                c = int(counts[gy, gx])
                x0, y0 = gx * cell_w, gy * cell_h
                if c:
                    g = int(60 + 180 * (c / max_c))
                    color = (40, g, 40)
                else:
                    color = (45, 45, 45)
                cv2.rectangle(img, (x0 + 3, y0 + 3), (x0 + cell_w - 3, y0 + cell_h - 3), color, -1)
                cv2.rectangle(img, (x0 + 3, y0 + 3), (x0 + cell_w - 3, y0 + cell_h - 3), (90, 90, 90), 1)
                cv2.putText(img, str(c), (x0 + cell_w // 2 - 10, y0 + cell_h // 2 + 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (230, 230, 230), 2)
        ok, buf = cv2.imencode('.jpg', img)
        return buf.tobytes() if ok else b''


def make_flask_app(node):
    app = Flask(__name__)
    logging.getLogger('werkzeug').setLevel(logging.WARNING)

    @app.route('/')
    def index():
        return Response(PAGE_HTML, mimetype='text/html')

    @app.route('/frame/<cam>.jpg')
    def frame(cam):
        if cam not in node.latest_jpg:
            return Response(status=404)
        with node.frame_cond:
            data = node.latest_jpg[cam]
        if not data:
            return Response(status=503)
        return Response(data, mimetype='image/jpeg')

    @app.route('/stream/<cam>')
    def stream(cam):
        """MJPEG push stream — frames arrive as soon as they're processed,
        no per-frame HTTP round trip like polling /frame/<cam>.jpg."""
        if cam not in node.latest_jpg:
            return Response(status=404)

        def gen():
            seq = -1
            while True:
                with node.frame_cond:
                    node.frame_cond.wait_for(
                        lambda: node.frame_seq[cam] != seq, timeout=5.0)
                    if node.frame_seq[cam] == seq or node.latest_jpg[cam] is None:
                        continue
                    seq = node.frame_seq[cam]
                    data = node.latest_jpg[cam]
                yield (b'--frame\r\nContent-Type: image/jpeg\r\n'
                       b'Content-Length: ' + str(len(data)).encode() +
                       b'\r\n\r\n' + data + b'\r\n')

        return Response(gen(),
                        mimetype='multipart/x-mixed-replace; boundary=frame')

    @app.route('/coverage.jpg')
    def coverage():
        return Response(node.render_coverage_jpg(), mimetype='image/jpeg')

    @app.route('/status')
    def status():
        with node.lock:
            payload = {
                'pairs_saved': node.pair_count,
                'pattern': node.pattern,
                'board': node.board_desc(),
                'min_movement_px': node.min_move_px,
                'min_interval_s': node.min_interval_s,
            }
            if node.tags is not None:
                l, r, c = node.tag_stats
                payload['tags_seen'] = {'left': l, 'right': r, 'common': c}
                payload['min_markers'] = node.min_markers
            else:
                payload.update(cols=node.cols, rows=node.rows,
                               square_m=node.square)
            return jsonify(payload)

    return app


def parse_args():
    p = argparse.ArgumentParser(
        description='Headless synchronized stereo checkerboard capture for catabot-7 recalibration.',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument('--pattern', choices=('checkerboard', 'tags'), default='checkerboard',
                    help='Calibration target: classic checkerboard, or a grid of ArUco/AprilTag markers.')
    p.add_argument('--cols', type=int, default=DEFAULT_COLS,
                    help='Inner corner columns (corner INTERSECTIONS, not squares).')
    p.add_argument('--rows', type=int, default=DEFAULT_ROWS,
                    help='Inner corner rows (corner INTERSECTIONS, not squares).')
    p.add_argument('--square', type=float, default=DEFAULT_SQUARE,
                    help='Checkerboard square edge length in metres.')
    p.add_argument('--tags-x', type=int, default=DEFAULT_TAGS_X,
                    help='Tag columns (tags mode).')
    p.add_argument('--tags-y', type=int, default=DEFAULT_TAGS_Y,
                    help='Tag rows (tags mode).')
    p.add_argument('--tag', type=float, default=DEFAULT_TAG,
                    help='Tag edge length in metres (tags mode).')
    p.add_argument('--sep', type=float, default=DEFAULT_SEP,
                    help='Gap between adjacent tags in metres (tags mode).')
    p.add_argument('--dict', default='auto',
                    help="Tag dictionary name (e.g. DICT_4X4_50), or 'auto' to identify it from the video.")
    p.add_argument('--first-id', type=int, default=-1,
                    help='Lowest marker id on the board; -1 = derive from the smallest id seen.')
    p.add_argument('--min-markers', type=int, default=DEFAULT_MIN_MARKERS,
                    help='Tags that must be visible in BOTH frames to save a pair (tags mode).')
    p.add_argument('--out-dir', default=None,
                    help='Directory to save capture pairs into (default: captures/ for checkerboard, captures_tags/ for tags).')
    p.add_argument('--min-movement', type=float, default=40.0,
                    help='Minimum mean corner displacement (px) from the last saved pair before saving again.')
    p.add_argument('--min-interval', type=float, default=0.75,
                    help='Minimum seconds between saved pairs.')
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--port', type=int, default=5002,
                    help='Web UI port (5000 and 5001 are already used by other nodes on this Pi).')
    return p.parse_args()


def main():
    args = parse_args()
    if args.out_dir is None:
        args.out_dir = str(DEFAULT_TAGS_OUT_DIR if args.pattern == 'tags'
                           else DEFAULT_OUT_DIR)
    print('=' * 72)
    print('capture_calib_pairs.py — headless stereo calibration capture')
    if args.pattern == 'tags':
        print(f'  --pattern = tags   (ArUco/AprilTag grid board)')
        print(f'  --tags-x  = {args.tags_x}   --tags-y = {args.tags_y}   ({args.tags_x * args.tags_y} tags, row-major ids)')
        print(f'  --tag     = {args.tag} m  ({args.tag * 1000:.1f} mm edge length)')
        print(f'  --sep     = {args.sep} m  ({args.sep * 1000:.1f} mm gap between tags)')
        print(f'  --dict    = {args.dict}   --first-id = {args.first_id}   --min-markers = {args.min_markers}')
    else:
        print(f'  --cols   = {args.cols}   (INNER corner columns — must match the physical board)')
        print(f'  --rows   = {args.rows}   (INNER corner rows — must match the physical board)')
        print(f'  --square = {args.square} m  ({args.square * 1000:.1f} mm edge length)')
        print('  These are corner INTERSECTIONS, not squares. If the board is')
        print('  clearly in view and never gets detected, it may have been')
        print('  described by square count instead of inner corners — try')
        print(f'  --cols {args.cols - 1} --rows {args.rows - 1}.')
    print(f'  out_dir       = {args.out_dir}')
    print(f'  min_movement  = {args.min_movement} px between saved pairs')
    print(f'  min_interval  = {args.min_interval} s between saved pairs')
    print(f'  web UI        = http://{args.host}:{args.port}/  (curl-able; also /status JSON)')
    print('=' * 72)

    rclpy.init(args=[])
    node = CaptureNode(args)
    app = make_flask_app(node)
    # Bind in the main thread: a failed bind (e.g. port still held by the
    # previous instance during a restart) must crash the process so the
    # tmux restart loop retries, not die silently inside a daemon thread
    # leaving the node running with no web UI.
    server = make_server(args.host, args.port, app, threaded=True)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'\nshutting down — {node.pair_count} pairs saved to {node.out_dir}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
