# Recalibrating the stereo rig after a lens swap

The camera lenses were physically replaced, so every existing intrinsic
(`calibration/camera_info/*.yaml`, `~/.ros/camera_info/*.yaml`, and the
hardcoded fallbacks in `image_sub_sync.py`/`disparity_node.py`) is now
wrong. This is the procedure to recapture and reinstall a stereo
calibration on this headless Pi, with no display and no rqt calibrator.

Two tools do the work:

- `calibration/capture_calib_pairs.py`: a ROS 2 node that watches
  `/left/camera/image_raw` and `/right/camera/image_raw`, detects a
  checkerboard in both, and auto-saves pairs. Headless feedback is a web
  page at `http://<pi-ip>:5002/`.
- `calibration/calibrate_stereo.py`: an offline solver (no ROS needed)
  that runs `cv2.calibrateCamera` + `cv2.stereoCalibrate` +
  `cv2.stereoRectify` on the saved pairs and writes new camera_info YAMLs.

## 0. Board dimensions

Both tools default to 9x6 inner corners, 22 mm squares (that's the board
on hand when this tooling was built). Before you start:

- Count corner intersections, not squares. "9x6" is ambiguous: some
  people describe a board by how many squares it has, others by how many
  inner corners (where four squares meet). The classic OpenCV/ROS
  convention, and the one baked in as the default here, is 9x6 inner
  corners, which is a 10x7-square board. If `capture_calib_pairs.py`
  never detects the board, even with it held squarely in frame at a
  reasonable distance, the count was probably given as squares instead.
  Retry with `--cols 8 --rows 5`.
- If your board's square size isn't 22 mm, pass `--square <metres>` on
  both tools. Get this wrong and calibration still "succeeds," but every
  depth number downstream is scaled by the same error.

Both scripts print the `--cols`/`--rows`/`--square` values in effect at
startup, so check that line before you start waving the board.

## 0b. Tag board (ArUco/AprilTag grid) instead of a checkerboard

Both tools also accept `--pattern tags` for a grid of ArUco or AprilTag
markers. The board on hand (2026-07-16) is 5x3 tags, 40 mm tag edges,
10 mm gaps between tags, and those are the built-in defaults:

```bash
python3 ~/calibration/capture_calib_pairs.py --pattern tags --tags-x 5 --tags-y 3 --tag 0.040 --sep 0.010
python3 ~/calibration/calibrate_stereo.py    --pattern tags --tags-x 5 --tags-y 3 --tag 0.040 --sep 0.010
```

Differences from the checkerboard workflow:

- The tag dictionary (DICT_4X4 vs APRILTAG_36h11 etc.) is identified
  automatically from the video, and marker ids are assumed to run
  first-id..first-id+14 in row-major order, which is what every common
  generator prints. Show the whole board to the cameras once at the
  start so the id range locks correctly; after that partial views are
  fine. Force with `--dict DICT_4X4_50 --first-id 0` if auto gets it
  wrong.
- Partial views count. A pair saves when at least `--min-markers`
  (default 6) tags are seen by BOTH cameras, so the board can hang off
  the frame edge — use that to fill the coverage grid corners, which a
  checkerboard can't reach.
- Captures land in `calibration/captures_tags/`, not `captures/`, so
  the two board types never mix in one solve. The capture tool also
  drops a `tag_board.json` there recording the identified dictionary
  and id range; the solver reads it, so the solver's `--dict` can stay
  on auto.
- `--tag`/`--sep` are metres and must match the printed board. As with
  `--square`, an error here scales every depth downstream by the same
  factor.

Everything else (capture procedure, coverage/tilt/distance advice,
solver output, `--install`, node restarts, verification) is identical
to the checkerboard sections below.

## 1. Free up CPU if capture feels laggy

Load average on this Pi is normally high (four cores, everything in
`start_ros.sh` running at once). The capture tool doesn't need much
extra headroom, but if the web preview is stuttering badly:

```
tmux send-keys -t ros2:"YOLO" C-c
```

This just interrupts the YOLO container for this window's restart loop.
It comes back on its own after about 10 seconds if you don't touch
anything else, or stays down if you leave the window alone. Do not touch
`/tmp/cameras_paused`: that flag pauses the camera restart loops
themselves, which need to keep running for capture.

## 2. Capture pairs

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
python3 ~/calibration/capture_calib_pairs.py --cols 9 --rows 6 --square 0.022
```

Open `http://<pi-ip>:5002/` in a browser (or `curl` it if you just want to
confirm it's alive). The page shows the latest annotated left/right
frames, a running pair count, and a coverage grid of where in the frame
the board has been seen.

A pair auto-saves whenever the board is detected in both images and has
moved enough since the last save, so you don't need to hold it still or
trigger anything by hand. Watch the terminal; each save prints a line
like:

```
[003] saved 20260713_141530_120_left.png / 20260713_141530_120_right.png (centroid=(410,300))
```

Move the board around while it's capturing. What matters:

- Coverage: get it into all four corners of the frame and the center,
  not just the middle. Watch the coverage grid on the web page and aim
  for every cell to have at least 1-2 saves.
- Tilt: some frames flat-on, some tilted left/right/up/down 20-30
  degrees. Flat-on-only data gives a numerically weak solve.
- Distance: some close (filling much of the frame), some far (small in
  frame). Depth accuracy at range depends on having far-away samples
  too.
- Both cameras have to see it. Keep the board within the overlapping
  field of view of both lenses; the tool won't save a pair where only
  one camera found the board.

Aim for at least 20-25 saved pairs with that spread of coverage, tilt,
and distance. The solver warns below 15, but going past the minimum
makes the result noticeably more stable. Ctrl-C to stop; it prints the
final pair count and shuts down cleanly. Pairs land in
`calibration/captures/`.

## 3. Run the solver

```bash
cd ~/calibration
python3 calibrate_stereo.py --cols 9 --rows 6 --square 0.022
```

This re-detects corners in every saved pair, runs the calibration, and
prints a quality report:

```
Left  RMS reprojection error : 0.19 px
Right RMS reprojection error : 0.21 px
Stereo RMS reprojection error: 0.24 px
Pairs used: 23   Pairs rejected: 1
New fx_raw=... cx_raw=...   (K_left)
New fx_rect=... cx_rect=...   (P_left)
New baseline=... m
```

Check the RMS numbers before doing anything else. The script flags
anything over 0.5 px and anything under 15 pairs used. If you see a
warning:

- High RMS usually means motion blur, an inaccurate `--square`, or too
  few (or too flat) a spread of poses. Recapture more pairs; you don't
  have to throw away the good ones, just capture more and re-run the
  solver, since it reloads everything in `calibration/captures/`.
- A lot of rejected pairs means the board wasn't detected on re-read.
  Double check `--cols`/`--rows`/`--square` match what you captured
  with.

Without `--install`, the new YAMLs are written to
`calibration/camera_info_new/` only, and nothing on the live system
changes. Inspect them if you want:

```bash
cat calibration/camera_info_new/*.yaml
```

## 4. Install

Once the RMS numbers look good:

```bash
python3 calibrate_stereo.py --cols 9 --rows 6 --square 0.022 --install
```

This backs up the current `~/.ros/camera_info/*.yaml` into
`~/.ros/camera_info/backup_<date>/`, then copies the new YAMLs into both
`~/.ros/camera_info/` and `calibration/camera_info/` (the copy tracked in
this repo). `start_ros.sh` explicitly points each camera node at the tracked
file, so that file is the runtime source of truth; the home-directory copy is
kept for manual camera-node runs that use CameraInfoManager's default URL.

## 5. Restart the nodes that read camera_info

camera_info_manager only loads the YAML once, at node startup, so
existing camera_node/disparity_node processes won't pick up the new
calibration on their own. Restart the loops that reload it:

```bash
tmux send-keys -t ros2:"Left Camera" C-c
tmux send-keys -t ros2:"Right Camera" C-c
tmux send-keys -t ros2:"Disparity Node" C-c
tmux send-keys -t ros2:"Image Sync" C-c
```

Each of these runs inside a `while true; do ...; sleep 5; done` loop in
`start_ros.sh`, so Ctrl-C just kills the current process and the loop
restarts it a few seconds later with the new YAML.

## 6. Verify

Confirm the K matrix actually changed:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
ros2 topic echo /left/camera/camera_info --once
ros2 topic echo /right/camera/camera_info --once
```

The `k`, `d`, `r`, `p` fields should match the new
`calibration/camera_info/*.yaml`, not the old numbers.

Then sanity-check depth: put a tape-measured object (a box, a person, a
wall) at a known distance in front of both cameras and check
`/output/vec`. Index 0 of a detected object's 7-float block is `depth`
(see `CLAUDE.md`'s `/output/vec` layout). It should land within a few
percent of the tape measurement, not off by the roughly 2-3x error a
stale calibration would give after a lens swap.

## 7. Refresh the hardcoded fallbacks

`calibrate_stereo.py` prints this checklist at the end of every run. It
does not edit these files itself, because the new numbers don't exist
until you've actually captured real data and trust the result. Once you
do, update by hand:

- `image_sub_sync.py` (around lines 86-104): `fx_raw`, `fy_raw`,
  `cx_raw`, `cy_raw`, `fx_rect`, `cx_rect`, `K_l`, `D_l`, `R_l`, `P_l`,
  all sourced from the new left YAML.
- `image_sub_sync.py` (around line 118): `baseline_default`.
- `disparity_node.py`: the `baseline` and `fallback_focal`
  `declare_parameter` defaults.
- `CLAUDE.md`, Architecture section: the `fx_rect`, `baseline`,
  `cx_raw`, `fx_raw` numbers quoted in the depth/angleX formulas.

These are only fallbacks. Both `image_sub_sync.py` and
`disparity_node.py` already overwrite them from live `CameraInfo` at
startup, so the system works correctly even before this step. But
leaving the old numbers in place means logging and any code path that
runs before the first `CameraInfo` message arrives will report stale
values, so do this once you're confident in the new calibration.
