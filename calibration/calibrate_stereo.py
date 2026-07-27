#!/usr/bin/env python3
"""
calibrate_stereo.py — offline stereo calibration solver. No ROS required.

Loads every *_left.png / *_right.png pair from calibration/captures/
(written by capture_calib_pairs.py), re-detects the checkerboard corners in
each, and runs:

    cv2.calibrateCamera   (per camera, intrinsics + distortion)
    cv2.stereoCalibrate   (CALIB_FIX_INTRINSIC — extrinsics only, given the
                            per-camera intrinsics above)
    cv2.stereoRectify     (alpha=0 — no black borders in the rectified image)

...then writes two camera_info YAMLs in exactly the field layout
camera_info_manager / this repo's other tools expect (image_width,
image_height, camera_name, camera_matrix, distortion_model, distortion_
coefficients, rectification_matrix, projection_matrix), reusing the same
filenames and camera_name values already in calibration/camera_info/ so
camera_info_manager keeps finding them. The fixed filename-to-side mapping
below preserves the left/right association even though camera_name is the
physical device key rather than the ROS frame ID.

By default this only writes to calibration/camera_info_new/ — nothing on
the live system is touched. Pass --install to back up and replace the real
files (~/.ros/camera_info/*.yaml and calibration/camera_info/*.yaml).

--pattern tags solves from a grid of ArUco/AprilTag markers instead
(--tags-x by --tags-y tags of --tag metres, --sep metres apart), reading
pairs from calibration/captures_tags/ by default. The dictionary and id
range are read from the tag_board.json that capture_calib_pairs.py drops
next to the captures, or auto-identified from the images if it's missing.
Only markers seen by BOTH cameras in a pair are used, so partial board
views still contribute.

Usage:
    python3 calibration/calibrate_stereo.py
    python3 calibration/calibrate_stereo.py --cols 9 --rows 6 --square 0.022
    python3 calibration/calibrate_stereo.py --fix-intrinsics --max-pair-error 0.75
    python3 calibration/calibrate_stereo.py --cols 9 --rows 6 --square 0.022 --install
    python3 calibration/calibrate_stereo.py --pattern tags --tags-x 5 --tags-y 3 --tag 0.040 --sep 0.010
"""
import argparse
import json
import shutil
import sys
from datetime import date
from pathlib import Path

import cv2
import numpy as np
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_CAPTURES_DIR = SCRIPT_DIR / "captures"
DEFAULT_OUT_DIR = SCRIPT_DIR / "camera_info_new"
DEFAULT_CAMERA_INFO_DIR = SCRIPT_DIR / "camera_info"
ROS_CAMERA_INFO_DIR = Path.home() / ".ros" / "camera_info"

# camera_ros builds CameraInfoManager's camera name from the sensor model,
# physical libcamera ID, and stream size. Keep the calibration filename and
# camera_name equal to that key, while mapping each physical sensor to its ROS
# side here for the stereo solver.
CAMERA_INFO_SIDE_BY_FILENAME = {
    "imx219__base_axi_pcie_120000_rp1_i2c_80000_imx219_10_800x600.yaml": "left",
    "imx219__base_axi_pcie_120000_rp1_i2c_88000_imx219_10_800x600.yaml": "right",
}

# Same defaults as capture_calib_pairs.py: catabot-7's board is 9x6 INNER
# corners, 22 mm squares. Override with --cols/--rows/--square if this run
# is calibrating a different board than the one used to capture the pairs.
DEFAULT_COLS = 9
DEFAULT_ROWS = 6
DEFAULT_SQUARE = 0.022

# Tag-board defaults, same as capture_calib_pairs.py: 5x3 tags, 40 mm
# edges, 10 mm gaps (the board on hand 2026-07-16).
DEFAULT_TAGS_CAPTURES_DIR = SCRIPT_DIR / "captures_tags"
DEFAULT_TAGS_X = 5
DEFAULT_TAGS_Y = 3
DEFAULT_TAG = 0.040
DEFAULT_SEP = 0.010
DEFAULT_MIN_MARKERS = 6

# Only the _1000 variant per ArUco family: OpenCV's predefined
# dictionaries are prefix-nested, so _1000 decodes any smaller sibling's
# markers with the same ids.
TAG_CANDIDATE_DICTS = (
    'DICT_4X4_1000', 'DICT_5X5_1000', 'DICT_6X6_1000', 'DICT_7X7_1000',
    'DICT_ARUCO_ORIGINAL', 'DICT_APRILTAG_16h5', 'DICT_APRILTAG_25h9',
    'DICT_APRILTAG_36h10', 'DICT_APRILTAG_36h11',
)

RMS_WARN_PX = 0.5
MIN_PAIRS_WARN = 15


# --------------------------------------------------------------------------
# Corner detection — kept identical in spirit to capture_calib_pairs.py so a
# pair that was accepted at capture time is re-detected consistently here.
# --------------------------------------------------------------------------
def detect_corners(gray, cols, rows):
    pattern = (cols, rows)
    try:
        flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
        found, corners = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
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


def align_stereo_corner_order(corners_l, corners_r, cols, rows):
    """Resolve the 180-degree indexing ambiguity of a symmetric checkerboard.

    OpenCV may return an even-by-even inner-corner grid from either physical
    end.  Intrinsic calibration is unaffected because every image gets its own
    board pose, but stereoCalibrate requires index N in the left image to be
    the same physical corner as index N in the right image.  The cameras see
    nearly the same board orientation, so align the right grid's projected X/Y
    axes with the left grid.  Reversing the flattened array is exactly a
    180-degree grid rotation and preserves its handedness.

    Returns (aligned_right_corners, was_rotated_180).
    """
    grid_l = corners_l.reshape(rows, cols, 2)
    grid_r = corners_r.reshape(rows, cols, 2)

    def unit(vector):
        norm = float(np.linalg.norm(vector))
        return vector / norm if norm else vector

    axis_x_l = unit(grid_l[0, -1] - grid_l[0, 0])
    axis_y_l = unit(grid_l[-1, 0] - grid_l[0, 0])
    axis_x_r = unit(grid_r[0, -1] - grid_r[0, 0])
    axis_y_r = unit(grid_r[-1, 0] - grid_r[0, 0])
    same_direction_score = float(axis_x_l @ axis_x_r + axis_y_l @ axis_y_r)

    if same_direction_score < 0.0:
        return grid_r[::-1, ::-1].reshape(-1, 1, 2).copy(), True
    return corners_r, False


def find_pairs(captures_dir):
    lefts = sorted(captures_dir.glob('*_left.png'))
    pairs = []
    for lp in lefts:
        rp = lp.with_name(lp.name[:-len('_left.png')] + '_right.png')
        if rp.exists():
            pairs.append((lp, rp))
    return pairs


def _read_pair(lp, rp, img_size):
    """Load one pair, enforcing a consistent image size across the set.
    Returns (img_l, img_r, img_size); (None, None, img_size) on a skip."""
    img_l = cv2.imread(str(lp))
    img_r = cv2.imread(str(rp))
    if img_l is None or img_r is None:
        print(f'  SKIP {lp.stem}: failed to read image file(s)')
        return None, None, img_size
    size_l = (img_l.shape[1], img_l.shape[0])
    if img_size is None:
        img_size = size_l
    elif size_l != img_size or (img_r.shape[1], img_r.shape[0]) != img_size:
        print(f'  SKIP {lp.stem}: image size {size_l} != {img_size}')
        return None, None, img_size
    return img_l, img_r, img_size


def collect_checkerboard_points(args, pairs):
    """Re-detect the checkerboard in every pair. Returns
    (objpoints, imgpoints_l, imgpoints_r, img_size, used, rejected)."""
    objp = np.zeros((args.rows * args.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2)
    objp *= args.square

    objpoints, imgpoints_l, imgpoints_r = [], [], []
    img_size = None
    used, rejected = 0, 0
    orientation_flips = 0

    for lp, rp in pairs:
        img_l, img_r, img_size = _read_pair(lp, rp, img_size)
        if img_l is None:
            rejected += 1
            continue

        gray_l = cv2.cvtColor(img_l, cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(img_r, cv2.COLOR_BGR2GRAY)
        found_l, corners_l = detect_corners(gray_l, args.cols, args.rows)
        found_r, corners_r = detect_corners(gray_r, args.cols, args.rows)
        if not (found_l and found_r):
            miss = 'left' if not found_l else 'right'
            print(f'  SKIP {lp.stem}: board not found in {miss} image')
            rejected += 1
            continue

        corners_r, was_flipped = align_stereo_corner_order(
            corners_l, corners_r, args.cols, args.rows)
        orientation_flips += int(was_flipped)

        objpoints.append(objp)
        imgpoints_l.append(corners_l)
        imgpoints_r.append(corners_r)
        used += 1

    if orientation_flips:
        print(f'  normalized 180-degree right-corner ordering in '
              f'{orientation_flips} pair(s)')

    return objpoints, imgpoints_l, imgpoints_r, img_size, used, rejected


def _make_aruco_detector(dict_name):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(d, params)


def collect_tag_points(args, pairs):
    """Detect the ArUco/AprilTag grid in every pair; only markers seen by
    BOTH cameras in a pair are used, with object points taken from the
    GridBoard layout. Returns the same tuple as
    collect_checkerboard_points."""
    n_tags = args.tags_x * args.tags_y

    # Board spec priority: CLI > tag_board.json (dropped by the capture
    # tool) > auto-identify from the images.
    dict_name = None if args.dict == 'auto' else args.dict
    first_id = None if args.first_id < 0 else args.first_id
    meta_path = Path(args.captures_dir) / 'tag_board.json'
    if meta_path.exists():
        meta = json.loads(meta_path.read_text())
        print(f'  read {meta_path.name}: {meta}')
        dict_name = dict_name or meta.get('dict')
        if first_id is None and meta.get('first_id') is not None:
            first_id = int(meta['first_id'])

    if dict_name is None:
        for lp, _ in pairs:
            img = cv2.imread(str(lp))
            if img is None:
                continue
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            for name in TAG_CANDIDATE_DICTS:
                _, ids, _ = _make_aruco_detector(name).detectMarkers(gray)
                if ids is not None and len(ids) >= 3:
                    dict_name = name
                    print(f'  tag dictionary identified from {lp.name}: {name}')
                    break
            if dict_name:
                break
        if dict_name is None:
            print('ERROR: no tag dictionary decoded >= 3 markers in any left '
                  'image. Wrong captures dir, or pass --dict explicitly.')
            sys.exit(1)

    detector = _make_aruco_detector(dict_name)

    raw = []
    img_size = None
    rejected = 0
    all_ids = set()
    for lp, rp in pairs:
        img_l, img_r, img_size = _read_pair(lp, rp, img_size)
        if img_l is None:
            rejected += 1
            continue
        maps = []
        for img in (img_l, img_r):
            corners, ids, _ = detector.detectMarkers(
                cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
            maps.append({int(i): corners[k].reshape(1, 4, 2)
                         for k, i in enumerate(ids.flatten())}
                        if ids is not None else {})
        all_ids |= set(maps[0]) | set(maps[1])
        raw.append((lp.stem, maps[0], maps[1]))

    if first_id is None:
        if not all_ids:
            print('ERROR: no markers detected in any pair.')
            sys.exit(1)
        first_id = min(all_ids)
    print(f'  board: {args.tags_x}x{args.tags_y} tags of {args.tag * 1000:.1f} mm, '
          f'{args.sep * 1000:.1f} mm gaps, dict {dict_name}, '
          f'ids {first_id}..{first_id + n_tags - 1} (row-major)')

    board = cv2.aruco.GridBoard(
        (args.tags_x, args.tags_y), args.tag, args.sep,
        cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name)),
        np.arange(first_id, first_id + n_tags, dtype=np.int32))

    objpoints, imgpoints_l, imgpoints_r = [], [], []
    used = 0
    for stem, by_l, by_r in raw:
        common = sorted(i for i in set(by_l) & set(by_r)
                        if first_id <= i < first_id + n_tags)
        if len(common) < args.min_markers:
            print(f'  SKIP {stem}: only {len(common)} tag(s) seen by both '
                  f'cameras (need >= {args.min_markers})')
            rejected += 1
            continue
        # Feeding both matchImagePoints calls the same sorted id order makes
        # the two objPoints arrays identical, which stereoCalibrate needs.
        ids_arr = np.array(common, dtype=np.int32).reshape(-1, 1)
        obj_l, pts_l = board.matchImagePoints([by_l[i] for i in common], ids_arr)
        obj_r, pts_r = board.matchImagePoints([by_r[i] for i in common], ids_arr)
        if obj_l is None or obj_r is None or not np.allclose(obj_l, obj_r):
            print(f'  SKIP {stem}: board point matching failed')
            rejected += 1
            continue
        objpoints.append(obj_l.astype(np.float32))
        imgpoints_l.append(pts_l.astype(np.float32))
        imgpoints_r.append(pts_r.astype(np.float32))
        used += 1

    return objpoints, imgpoints_l, imgpoints_r, img_size, used, rejected


def read_existing_camera_info_meta(camera_info_dir):
    """Map 'left'/'right' -> (filename, camera_name) from the YAMLs already
    installed in calibration/camera_info/, so the new files reuse the exact
    same filenames and camera_name fields camera_info_manager expects."""
    meta = {}
    for f in sorted(Path(camera_info_dir).glob('*.yaml')):
        try:
            doc = yaml.safe_load(f.read_text())
        except yaml.YAMLError as e:
            print(f'  WARNING: could not parse {f}: {e}')
            continue
        name = (doc or {}).get('camera_name', '')
        side = CAMERA_INFO_SIDE_BY_FILENAME.get(f.name)
        if side is None:
            # Retain compatibility with custom calibration directories whose
            # camera_name still contains an explicit left/right side.
            if 'left' in name.lower():
                side = 'left'
            elif 'right' in name.lower():
                side = 'right'
        if side is not None:
            meta[side] = (f.name, name)
    return meta


def read_existing_intrinsics(path):
    """Read K/D from an existing camera_info YAML."""
    doc = yaml.safe_load(Path(path).read_text())
    try:
        K = np.asarray(doc['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
        D = np.asarray(doc['distortion_coefficients']['data'],
                       dtype=np.float64).reshape(1, -1)
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f'invalid camera intrinsics in {path}: {exc}') from exc
    return K, D


# --------------------------------------------------------------------------
# YAML writer — reproduces the exact decimal-aligned formatting used by the
# existing calibration/camera_info/*.yaml files (verified byte-for-byte
# against both files on disk): camera_matrix/projection_matrix use 5
# decimals, rectification_matrix uses 8, distortion_coefficients uses a
# flat 6-decimal list. Each matrix column is right-justified on the integer
# part (sign included) and left-justified (space-padded) on the fractional
# part after stripping trailing zeros, so decimal points line up down each
# column exactly like the hand/tool-written originals.
# --------------------------------------------------------------------------
_DATA_INDENT = len('  data: [')  # continuation-line indent = 9, aligns under the '[' column


def _int_frac_tokens(value, precision):
    s = f'{value:.{precision}f}'
    neg = s.startswith('-')
    if neg:
        s = s[1:]
    int_part, frac_part = s.split('.')
    frac_part = frac_part.rstrip('0')
    return ('-' if neg else '') + int_part, frac_part


def _format_matrix_data(values, rows, cols, precision):
    tokens = [_int_frac_tokens(v, precision) for v in values]
    # Width is computed ONCE across the whole matrix (not per column) — e.g.
    # a column that happens to be all zeros still gets padded to match a
    # signed/wide value elsewhere in the matrix, exactly like the shipped
    # camera_info YAMLs (verified against both existing files on disk).
    int_w = max(len(it) for it, _ in tokens)
    frac_w = max(len(ft) for _, ft in tokens)

    lines = []
    for r in range(rows):
        parts = []
        for c in range(cols):
            it, ft = tokens[r * cols + c]
            parts.append(it.rjust(int_w) + '.' + ft.ljust(frac_w))
        row_str = ', '.join(parts)
        row_str += ',' if r < rows - 1 else ']'
        lines.append(('[' + row_str) if r == 0 else (' ' * _DATA_INDENT + row_str))
    return '\n'.join(lines)


def build_camera_info_yaml(width, height, camera_name, K, D, R, P):
    cm = _format_matrix_data(np.asarray(K).flatten().tolist(), 3, 3, precision=5)
    dist_vals = np.asarray(D).flatten().tolist()[:5]
    while len(dist_vals) < 5:
        dist_vals.append(0.0)
    dist_str = '[' + ', '.join(f'{v:.6f}' for v in dist_vals) + ']'
    rm = _format_matrix_data(np.asarray(R).flatten().tolist(), 3, 3, precision=8)
    pm = _format_matrix_data(np.asarray(P).flatten().tolist(), 3, 4, precision=5)

    return (
        f'image_width: {width}\n'
        f'image_height: {height}\n'
        f'camera_name: {camera_name}\n'
        f'camera_matrix:\n'
        f'  rows: 3\n'
        f'  cols: 3\n'
        f'  data: {cm}\n'
        f'distortion_model: plumb_bob\n'
        f'distortion_coefficients:\n'
        f'  rows: 1\n'
        f'  cols: 5\n'
        f'  data: {dist_str}\n'
        f'rectification_matrix:\n'
        f'  rows: 3\n'
        f'  cols: 3\n'
        f'  data: {rm}\n'
        f'projection_matrix:\n'
        f'  rows: 3\n'
        f'  cols: 4\n'
        f'  data: {pm}\n'
    )


def parse_args():
    p = argparse.ArgumentParser(
        description='Offline stereo calibration solver for catabot-7 (no ROS needed).',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument('--pattern', choices=('checkerboard', 'tags'), default='checkerboard',
                    help='Calibration target: classic checkerboard, or a grid of ArUco/AprilTag markers.')
    p.add_argument('--cols', type=int, default=DEFAULT_COLS, help='Inner corner columns.')
    p.add_argument('--rows', type=int, default=DEFAULT_ROWS, help='Inner corner rows.')
    p.add_argument('--square', type=float, default=DEFAULT_SQUARE, help='Square edge length, metres.')
    p.add_argument('--tags-x', type=int, default=DEFAULT_TAGS_X, help='Tag columns (tags mode).')
    p.add_argument('--tags-y', type=int, default=DEFAULT_TAGS_Y, help='Tag rows (tags mode).')
    p.add_argument('--tag', type=float, default=DEFAULT_TAG, help='Tag edge length, metres (tags mode).')
    p.add_argument('--sep', type=float, default=DEFAULT_SEP, help='Gap between adjacent tags, metres (tags mode).')
    p.add_argument('--dict', default='auto',
                    help="Tag dictionary name (e.g. DICT_4X4_50), or 'auto' to read tag_board.json / identify from images.")
    p.add_argument('--first-id', type=int, default=-1,
                    help='Lowest marker id on the board; -1 = tag_board.json or smallest id detected.')
    p.add_argument('--min-markers', type=int, default=DEFAULT_MIN_MARKERS,
                    help='Tags that must be seen by BOTH cameras for a pair to count (tags mode).')
    p.add_argument('--captures-dir', default=None,
                    help='Directory of *_left.png/*_right.png pairs (default: captures/ for checkerboard, captures_tags/ for tags).')
    p.add_argument('--out-dir', default=str(DEFAULT_OUT_DIR),
                    help='Where to write the new camera_info YAMLs.')
    p.add_argument('--camera-info-dir', default=str(DEFAULT_CAMERA_INFO_DIR),
                    help='Existing camera_info dir to read filename/camera_name mapping from.')
    p.add_argument('--fix-intrinsics', action='store_true',
                    help='Preserve K/D from --camera-info-dir and solve only stereo extrinsics. '
                         'Use this when the lenses are unchanged but physical overlap prevents '
                         'collecting checkerboards across the full image.')
    p.add_argument('--max-pair-error', type=float, default=0.0, metavar='PX',
                    help='After an initial stereo fit, reject pairs whose left or right per-view '
                         'RMS exceeds this value, then refit. Zero disables rejection.')
    p.add_argument('--install', action='store_true',
                    help='Back up ~/.ros/camera_info/*.yaml, then install the new YAMLs there '
                         'AND over calibration/camera_info/ in the repo.')
    return p.parse_args()


def main():
    args = parse_args()
    if args.captures_dir is None:
        args.captures_dir = str(DEFAULT_TAGS_CAPTURES_DIR if args.pattern == 'tags'
                                else DEFAULT_CAPTURES_DIR)
    print('=' * 72)
    print('calibrate_stereo.py — offline stereo calibration solver')
    if args.pattern == 'tags':
        print(f'  --pattern = tags   (ArUco/AprilTag grid board)')
        print(f'  --tags-x  = {args.tags_x}   --tags-y = {args.tags_y}   ({args.tags_x * args.tags_y} tags)')
        print(f'  --tag     = {args.tag} m  ({args.tag * 1000:.1f} mm)   --sep = {args.sep} m  ({args.sep * 1000:.1f} mm)')
        print(f'  --dict    = {args.dict}   --first-id = {args.first_id}   --min-markers = {args.min_markers}')
        print('  Tag size/gap MUST match the physical board, or every depth')
        print('  downstream scales by the same error.')
    else:
        print(f'  --cols   = {args.cols}   (INNER corner columns)')
        print(f'  --rows   = {args.rows}   (INNER corner rows)')
        print(f'  --square = {args.square} m  ({args.square * 1000:.1f} mm)')
        print('  These MUST match what capture_calib_pairs.py was run with, or')
        print('  corner detection here will disagree with the saved images.')
    print(f'  captures_dir = {args.captures_dir}')
    print(f'  out_dir      = {args.out_dir}')
    print(f'  fix_intrinsics = {args.fix_intrinsics}')
    print(f'  max_pair_error = {args.max_pair_error:.3f} px')
    print(f'  install      = {args.install}')
    print('=' * 72)

    captures_dir = Path(args.captures_dir)
    out_dir = Path(args.out_dir)
    camera_info_dir = Path(args.camera_info_dir)

    meta = read_existing_camera_info_meta(camera_info_dir)
    if 'left' not in meta or 'right' not in meta:
        print(f'ERROR: could not find both a "left" and "right" camera_name in '
              f'{camera_info_dir}/*.yaml (found: {meta}). Cannot determine which '
              f'output filename maps to which camera. Aborting.')
        sys.exit(1)
    left_name, left_camera_name = meta['left']
    right_name, right_camera_name = meta['right']
    print(f'  left  -> {left_name}  (camera_name: {left_camera_name})')
    print(f'  right -> {right_name}  (camera_name: {right_camera_name})')

    pairs = find_pairs(captures_dir)
    if not pairs:
        print(f'ERROR: no *_left.png/*_right.png pairs found in {captures_dir}. '
              f'Run capture_calib_pairs.py first.')
        sys.exit(1)
    print(f'  found {len(pairs)} candidate pair(s) in {captures_dir}')

    if args.pattern == 'tags':
        (objpoints, imgpoints_l, imgpoints_r,
         img_size, used, rejected) = collect_tag_points(args, pairs)
    else:
        (objpoints, imgpoints_l, imgpoints_r,
         img_size, used, rejected) = collect_checkerboard_points(args, pairs)

    print(f'\n{used} pair(s) used, {rejected} pair(s) rejected (of {len(pairs)} total)')
    if used < 4:
        print('ERROR: fewer than 4 usable pairs — cv2.calibrateCamera needs several '
              'varied views to solve for intrinsics. Capture more and re-run.')
        sys.exit(1)
    if used < MIN_PAIRS_WARN:
        print(f'WARNING: only {used} pairs used; recommend >= {MIN_PAIRS_WARN} for a solid calibration.')

    if args.fix_intrinsics:
        print('\nLoading and preserving existing left/right intrinsics...')
        K_l, D_l = read_existing_intrinsics(camera_info_dir / left_name)
        K_r, D_r = read_existing_intrinsics(camera_info_dir / right_name)
        ret_l = ret_r = None
    else:
        print('\nRunning cv2.calibrateCamera (left)...')
        ret_l, K_l, D_l, _, _ = cv2.calibrateCamera(
            objpoints, imgpoints_l, img_size, None, None)
        print('Running cv2.calibrateCamera (right)...')
        ret_r, K_r, D_r, _, _ = cv2.calibrateCamera(
            objpoints, imgpoints_r, img_size, None, None)

    print('Running cv2.stereoCalibrate (CALIB_FIX_INTRINSIC)...')
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-5)

    def run_stereo(op, lp, rp):
        return cv2.stereoCalibrateExtended(
            op, lp, rp, K_l.copy(), D_l.copy(), K_r.copy(), D_r.copy(),
            img_size, None, None, criteria=criteria,
            flags=cv2.CALIB_FIX_INTRINSIC)

    (ret_stereo, K_l2, D_l2, K_r2, D_r2, R, T, E, F,
     _, _, per_view_errors) = run_stereo(objpoints, imgpoints_l, imgpoints_r)

    outlier_rejected = 0
    if args.max_pair_error > 0:
        pair_errors = np.max(np.asarray(per_view_errors), axis=1)
        keep = np.flatnonzero(pair_errors <= args.max_pair_error).tolist()
        outlier_rejected = len(pair_errors) - len(keep)
        print(f'  pair-error filter <= {args.max_pair_error:.3f}px: '
              f'keeping {len(keep)}/{len(pair_errors)}, rejecting {outlier_rejected}')
        if len(keep) < 4:
            print('ERROR: pair-error filter left fewer than 4 usable pairs; aborting.')
            sys.exit(1)
        if outlier_rejected:
            objpoints = [objpoints[i] for i in keep]
            imgpoints_l = [imgpoints_l[i] for i in keep]
            imgpoints_r = [imgpoints_r[i] for i in keep]
            used = len(keep)
            rejected += outlier_rejected
            (ret_stereo, K_l2, D_l2, K_r2, D_r2, R, T, E, F,
             _, _, per_view_errors) = run_stereo(
                 objpoints, imgpoints_l, imgpoints_r)

    print('Running cv2.stereoRectify (alpha=0)...')
    R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(
        K_l2, D_l2, K_r2, D_r2, img_size, R, T, alpha=0)

    fx_raw, cx_raw = float(K_l2[0, 0]), float(K_l2[0, 2])
    fx_rect, cx_rect = float(P1[0, 0]), float(P1[0, 2])
    baseline = float(-P2[0, 3] / P2[0, 0])

    print('\n' + '=' * 72)
    print('Calibration quality report')
    print('=' * 72)

    def _flag(v, thresh):
        return '  ** WARNING: exceeds {:.2f}px **'.format(thresh) if v > thresh else ''

    if args.fix_intrinsics:
        print('  Left/right intrinsics        : preserved from existing camera_info')
    else:
        print(f'  Left  RMS reprojection error : {ret_l:.4f} px{_flag(ret_l, RMS_WARN_PX)}')
        print(f'  Right RMS reprojection error : {ret_r:.4f} px{_flag(ret_r, RMS_WARN_PX)}')
    print(f'  Stereo RMS reprojection error: {ret_stereo:.4f} px{_flag(ret_stereo, RMS_WARN_PX)}')
    print(f'  Pairs used: {used}   Pairs rejected: {rejected}'
          + ('  ** WARNING: fewer than {} pairs **'.format(MIN_PAIRS_WARN) if used < MIN_PAIRS_WARN else ''))
    print(f'  New fx_raw={fx_raw:.5f}  cx_raw={cx_raw:.5f}   (K_left)')
    print(f'  New fx_rect={fx_rect:.5f}  cx_rect={cx_rect:.5f}   (P_left)')
    print(f'  New baseline={baseline:.5f} m   (-P_right[0,3]/P_right[0,0])')

    out_dir.mkdir(parents=True, exist_ok=True)
    left_yaml = build_camera_info_yaml(img_size[0], img_size[1], left_camera_name, K_l2, D_l2, R1, P1)
    right_yaml = build_camera_info_yaml(img_size[0], img_size[1], right_camera_name, K_r2, D_r2, R2, P2)
    (out_dir / left_name).write_text(left_yaml)
    (out_dir / right_name).write_text(right_yaml)
    print(f'\nWrote {out_dir / left_name}')
    print(f'Wrote {out_dir / right_name}')

    if args.install:
        backup_dir = ROS_CAMERA_INFO_DIR / f'backup_{date.today().isoformat()}'
        backup_dir.mkdir(parents=True, exist_ok=True)
        for f in ROS_CAMERA_INFO_DIR.glob('*.yaml'):
            shutil.copy2(f, backup_dir / f.name)
            print(f'  backed up {f.name} -> {backup_dir / f.name}')
        for name in (left_name, right_name):
            src = out_dir / name
            shutil.copy2(src, ROS_CAMERA_INFO_DIR / name)
            shutil.copy2(src, camera_info_dir / name)
            print(f'  installed {name} -> {ROS_CAMERA_INFO_DIR / name}')
            print(f'  installed {name} -> {camera_info_dir / name}')
        print('\nInstalled. Restart the camera/disparity/image-sync tmux windows to '
              'reload the new YAMLs — see RECALIBRATION.md.')
    else:
        print(f'\nNot installed (pass --install to replace {ROS_CAMERA_INFO_DIR} and '
              f'{camera_info_dir} — back up happens automatically).')

    print('\n' + '=' * 72)
    print('After installing, refresh these hardcoded fallbacks by hand (this script')
    print('does not edit them — old numbers stay valid fallbacks until you paste')
    print('the new ones in, and you should only do that once you trust this result):')
    print('=' * 72)
    print('  image_sub_sync.py (~lines 86-104) fx_raw, fy_raw, cx_raw, cy_raw, fx_rect,')
    print(f'    cx_rect, K_l, D_l, R_l, P_l  ->  new values from {left_name}:')
    print(f'      fx_raw={fx_raw:.5f}  cx_raw={cx_raw:.5f}  fx_rect={fx_rect:.5f}  cx_rect={cx_rect:.5f}')
    print(f'  image_sub_sync.py (~line 118) baseline_default = {baseline:.5f}')
    print(f'  disparity_node.py declare_parameter defaults: '
          f'baseline={baseline:.5f}, fallback_focal={fx_rect:.3f}')
    print(f'  CLAUDE.md Architecture section: fx_rect={fx_rect:.3f}, baseline={baseline:.5f}m, '
          f'cx_raw={cx_raw:.3f}, fx_raw={fx_raw:.3f}')


if __name__ == '__main__':
    main()
