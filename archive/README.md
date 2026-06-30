# archive/

Retired files, moved here on 2026-06-30 to declutter the repo root. Nothing in
this folder is referenced by `start_ros.sh`, `commands.txt`, or any node in the
live pipeline. Kept (not deleted) so old behavior and calibration data stay
recoverable.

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

## data/
Build/test artifacts and calibration archives. The tarballs, zip, pdf, and gv
files remain gitignored by pattern even here.

- `test_frame*.png` — saved camera test frames
- `calibrationdata.tar.gz`, `calibrationdata-latest.tar.gz` — camera calibration runs
- `catabot7_sw_2026-04-09.zip` — a software snapshot
- `frames_2025-08-11_13.21.38.pdf`, `.gv` — a TF frames graph dump
