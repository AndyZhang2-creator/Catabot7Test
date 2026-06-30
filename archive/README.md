# archive/

Retired files, moved here on 2026-06-30 to declutter the repo root. Nothing in
this folder is referenced by `start_ros.sh`, `commands.txt`, or any node in the
live pipeline. Kept, not deleted, so old behavior, diagnostics, and calibration
data stay recoverable.

The repo root intentionally keeps only live startup scripts, active ROS nodes,
core config, command references, and manual helpers.

The active GPS path is MAVROS (`start_mavros.sh` + `mavros_gps_bridge.py`). The
standalone `mavlink_gps_node.py` was deliberately **left in the repo root** as a
documented fallback with built-in 915 MHz radio forwarding — it is not archived.

## launchers/
Old camera startup scripts, superseded by the tmux windows in `start_ros.sh`.
Several use `gnome-terminal`, which needs a display this headless Pi doesn't have.

- `start_camera.sh`, `start_camera_nodes.sh` — gnome-terminal camera launchers
- `startup.sh` — early tmux session that started only the camera nodes
- `RightCameraRun.sh`, `RightCameraScript.sh` — single right-camera launch scripts
- `cameraStart.py` — `subprocess`-based launcher for both cameras

## nodes/
Early experimental nodes, all superseded by `image_sub_sync.py`.

- `basic_image_subscriber.py`, `basic_image_subscriber-origin.py` — predecessors
  of the fusion node
- `dispariyt_cam.py` — early disparity viewer (note the typo'd filename)
- `yoloImage.py` — early YOLO + disparity viewer

## config/
- `CommandS.txt` — old near-empty scratch of the maintained `commands.txt`
- `DisparityCalibration`, `DisparityV2` — saved `stereo_image_proc` disparity
  parameter dumps; obsolete since the switch to the custom `disparity_node.py`
- `install_geographiclib_datasets.sh.1` — duplicate download of the installer
  (the live copy is `~/install_geographiclib_datasets.sh`)
- `root-package.xml` — stale/incomplete root-level ROS package manifest
- `ros2-run-camera-calibration.txt` — one-off stereo calibration command scratch

## diagnostics/
Old manual debug utilities that are not part of boot or the maintained command
reference.

- `camera_stream.py` — MJPEG browser view for left/right camera topics
- `dataSub.py` — `/output/vec` debug subscriber/printer
- `view_image.py` — OpenCV window for the left camera topic

## logs/
Old runtime logs moved out of the root. Future boot logs may recreate
`~/ros_startup.log` because crontab appends there.

- `left_camera.log`
- `left_camera_cron.log`
- `ros_startup.log`

## build_artifacts/
Ignored generated output from older root-level experiments.

- `home_root_colcon_2026-06-30/` — old root-level `build/`, `install/`, and
  `log/` directories
- `python_cache_2026-06-30/` — old root-level `__pycache__/`

## data/
Build/test artifacts and calibration archives. The tarballs, zip, pdf, and gv
files remain gitignored by pattern even here.

- `test_frame*.png` — saved camera test frames
- `calibrationdata.tar.gz`, `calibrationdata-latest.tar.gz` — camera calibration runs
- `catabot7_sw_2026-04-09.zip` — a software snapshot
- `frames_2025-08-11_13.21.38.pdf`, `.gv` — a TF frames graph dump
