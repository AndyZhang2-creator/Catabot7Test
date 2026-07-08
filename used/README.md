# catabot-7 Project Log

This folder tracks all work done on this robot — one file per day.
Each file is named YYYY-MM-DD.md and contains software changes, hardware work, and notes for that day.

## Index

| Date | Summary |
|------|---------|
| [2025-07-20](2025-07-20.md) | Project start — ROS2 workspace initialized |
| [2025-08-06](2025-08-06.md) | camera_ros C++ driver added to workspace |
| [2025-08-12](2025-08-12.md) | yolo_ros integrated into camera_ws |
| [2025-08-13](2025-08-13.md) | Workspaces built; ros2_yolo_msg_ws compiled |
| [2025-08-18](2025-08-18.md) | yoloImage.py — YOLO + camera visualization |
| [2025-08-19](2025-08-19.md) | dispariyt_cam.py — disparity visualization |
| [2025-08-20](2025-08-20.md) | basic_image_subscriber.py — early fusion draft |
| [2025-08-25](2025-08-25.md) | startup.sh — early boot script |
| [2025-10-10](2025-10-10.md) | cameraStart.py, start_camera_nodes.sh, geographiclib install |
| [2025-10-17](2025-10-17.md) | CommandS.txt — reference command list |
| [2025-11-19](2025-11-19.md) | RightCameraRun.sh, RightCameraScript.sh |
| [2025-11-20](2025-11-20.md) | start_camera.sh |
| [2026-02-26](2026-02-26.md) | commands.txt updated |
| [2026-03-25](2026-03-25.md) | fastdds_udp.xml — UDP-only DDS config for Pi |
| [2026-03-26](2026-03-26.md) | Major update: image_sub_sync.py, mavlink_gps_node.py, start_ros.sh, dataSub.py |
| [2026-03-31](2026-03-31.md) | view_cameras.sh |
| [2026-04-08](2026-04-08.md) | Camera focus tuned via rviz2; camera mount sanded |
| [2026-04-09](2026-04-09.md) | Autonomous water robot plan; project log created |
| [2026-04-16](2026-04-16.md) | Git setup, camera device fix, bag recorder/player/viewer nodes, OOM/crash diagnosis, swap 1GB→4GB, bag→MP4 export |
| [2026-04-29](2026-04-29.md) | Camera watchdog, bag manager node, RViz integration (`catabot.rviz`), MP4 export fix (H.264 via ffmpeg) |
| [2026-05-08](2026-05-08.md) | Switched to full MAVROS, fixed dialout permissions, bag records all `/mavros/*` topics, compressed images (~66% bag size reduction) |
| [2026-05-11](2026-05-11.md) | Custom `disparity_node.py` (OpenCV StereoBM, ~1.6 Hz); ArduPilot waypoint + BendyRuler avoidance guide; multi-agent parallel workflow |
| [2026-05-18](2026-05-18.md) | Pipeline audit + fixes: timestamp-matched YOLO buffer in image_sub_sync, bag QoS keys aligned, disparity slop 0.3s→1.5s; Mission Planner errors diagnosed as wrong (Copter) firmware; MAVROS crash-loop = Pixhawk USB on laptop |
| [2026-06-23](2026-06-23.md) | Chassis redesign: TPU electronics-bay lid + electromagnet mount (both in progress); bag_manager.py auto-record cycling (60s segments); CLAUDE.md defaults to Fusion GPT-5.5 workflow |
| [2026-06-24](2026-06-24.md) | Electromagnet control brought up: cloned ros-gpio-control, manual Flask web UI on BCM GPIO 18 (Pi 5 / lgpio backend), deps installed, verified end-to-end; commands.txt electromagnet section |
| [2026-06-29](2026-06-29.md) | Atlas EZO-RTD probe fixed, auto-started, recorded, and folded into `/output/vec` index 7; electromagnet node gained ROS topic/service control while keeping the web UI |
| [2026-06-30](2026-06-30.md) | Repository cleanup; YOLOv8n CPU speed/stability pass with Jazzy container, 320px/no tracking, RGB888 cameras, and rectified disparity fusion |
| [2026-07-08](2026-07-08.md) | EZO-DO dissolved oxygen sensor brought up: UART→I2C switch, auto-started ROS node, air calibration, zero-solution test (probe wiring fault still open); RC-switch electromagnet bridge; rectified-frame fix in image_sub_sync; live sensor dashboard (web :5001 + terminal) |

## Reference docs (not daily logs)

| File | Purpose |
|------|---------|
| [`rebuild_guide.md`](rebuild_guide.md) | **Rebuild the Pi from this repo alone** — blank SD card to every node running at boot: OS, boot config, packages, libcamera build, workspaces, calibration, Docker image, probes, crontab |
| [`setup_guide.md`](setup_guide.md) | **Full setup checklist** from "nothing wired" → autonomous mission with obstacle avoidance — 11 phases, every param value, every command |
| [`ardupilot_waypoint_guide.md`](ardupilot_waypoint_guide.md) | Deep dive on ArduPilot params, PID tuning, BendyRuler — referenced by setup_guide.md |
