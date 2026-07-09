# Catabot-7

An autonomous surface boat built on a Raspberry Pi 5 and ArduPilot. Stereo cameras plus YOLO detect obstacles, a fusion node turns each detection into depth and bearing, and ArduPilot's BendyRuler steers around them during missions. The boat also carries Atlas Scientific water probes (temperature and dissolved oxygen) and an electromagnet payload switchable from the RC transmitter.

This repository is the Pi's home directory under version control: the node scripts, both ROS 2 workspaces, the vendored libcamera source, the stereo calibration, the boot config, and the project log all live here.

- To rebuild the whole Pi from a blank SD card: [`used/rebuild_guide.md`](used/rebuild_guide.md)
- To wire and configure the boat itself (motors, ESCs, ArduPilot, water tests): [`used/setup_guide.md`](used/setup_guide.md)

## System overview

Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy. Every node starts at boot from a crontab entry that runs `start_ros.sh`, which gives each node its own tmux window with an auto-restart loop. Attach with `tmux attach -t ros2`.

```
/dev/video29 → camera_ros (ns=/left)  ──┬──→ disparity_node.py → /disparity
/dev/video20 → camera_ros (ns=/right) ──┘
/left/camera/image_raw ──→ YOLO in Docker → /yolo/detections

/dev/ttyACM0 (Pixhawk) ←→ MAVROS ←→ /mavros/*   (MAVLink forwarded to /dev/ttyUSB0 radio)
                            └──→ mavros_gps_bridge.py → /mavlink/gps
GPIO 14/15 UART  → atlas_rtd_node.py → /atlas/rtd/temperature
I2C bus 1 (0x61) → atlas_do_node.py  → /atlas/do/dissolved_oxygen

/disparity + /yolo/detections + /mavlink/gps + /atlas/rtd/temperature + /atlas/do/dissolved_oxygen
    → image_sub_sync.py → /output/vec
/output/vec → obstacle_publisher.py → /mavros/obstacle/send (LaserScan) → ArduPilot BendyRuler
```

`/output/vec` layout: indices 0 to 6 are GPS (lat, lon, alt, heading, speed, fix type, satellites), index 7 is water temperature in Celsius, index 8 is dissolved oxygen in mg/L, then 7 floats per detected object (depth, angleX, width, collide flag, side, angleLeft, angleRight). The math and frame conventions are documented in [`CLAUDE.md`](CLAUDE.md) and in the docstrings of `image_sub_sync.py` and `disparity_node.py`.

The electromagnet is a separate branch of the system: `ros-gpio-control/web_gpio_node.py` drives GPIO 18 through an active-low relay (web UI on port 5000 plus `/electromagnet/*` topics and services), and `rc_electromagnet_node.py` maps an RC transmitter switch to it via `/mavros/rc/in`.

## Repository map

| Path | What it is |
|---|---|
| `start_ros.sh` | Boot orchestrator: every node in its own tmux window with a restart loop |
| `image_sub_sync.py` | Fusion node: disparity + YOLO + GPS + temperature → `/output/vec` |
| `disparity_node.py` | Rectifies both frames, runs OpenCV StereoBM, publishes `/disparity` |
| `obstacle_publisher.py` | `/output/vec` → LaserScan on `/mavros/obstacle/send` for BendyRuler |
| `start_mavros.sh`, `mavros_gps_bridge.py` | Pixhawk link over USB, radio forwarding, `/mavlink/gps` compatibility topic |
| `atlas_rtd_node.py`, `atlas_do_node.py` | Water temperature (UART) and dissolved oxygen (I2C) probe nodes |
| `sensor_dashboard_node.py` | Live probe dashboard: web page on port 5001, summary line in its tmux window |
| `ros-gpio-control/` | Electromagnet control: web UI, ROS topics/services, RC switch bridge |
| `bag_manager.py`, `bag_qos.yaml` | Bag record/play via ROS services (`/bag/record/start` etc.) |
| `mcap_compressed_to_mp4.py` | Convert recorded MCAP bags to MP4 on any machine, no ROS needed (`pip install mcap opencv-python`) |
| `camera_watchdog.py` | Kills stuck camera nodes so the restart loops revive them |
| `camera_ws/` | ROS 2 workspace: the camera_ros C++ driver, plus the yolo_ros source the Docker image is built from |
| `ros2_yolo_msg_ws/` | `yolo_msgs` message definitions (`DetectionArray`), needed by any node that reads `/yolo/detections` |
| `libcamera/` | Vendored libcamera 0.5.1 source, built and installed to `/usr/local` (the apt version is too old for camera_ros) |
| `calibration/camera_info/` | Stereo camera calibration; install to `~/.ros/camera_info/` |
| `fastdds_udp.xml` | Fast DDS profile forcing UDP transport (shared memory breaks on this Pi) |
| `config.txt.recovered`, `restore_boot_config.sh` | Canonical `/boot/firmware/config.txt` and the script that installs it |
| `commands.txt` | Copy-paste one-liners for running every node by hand |
| `used/` | Project log (one file per work day) and the guides |
| `archive/`, `notes/` | Retired scripts and old notes, kept for history |
| `camera_ws2/`, `test_ws/`, `ros2_yolo_ws/`, `cv_basics/`, `opencv_cam/`, `ros2_shared/`, `fable-mode/`, `fusion-fable/` | Experiments and vendored copies, not needed at runtime |

## Documentation

| Doc | Covers |
|---|---|
| [`used/rebuild_guide.md`](used/rebuild_guide.md) | Blank SD card to every node running at boot |
| [`used/setup_guide.md`](used/setup_guide.md) | Motors, ESCs, ArduPilot parameters, water tests, obstacle avoidance (11 phases) |
| [`used/ardupilot_waypoint_guide.md`](used/ardupilot_waypoint_guide.md) | ArduPilot parameter deep dive, PID tuning, BendyRuler |
| [`used/README.md`](used/README.md) | Day-by-day project log with an index |
| [`CLAUDE.md`](CLAUDE.md) | Architecture reference (written for Claude Code, still the best single-page summary) |

## Not in the repo, on purpose

- `yolo_models/*.pt`: download YOLOv8n weights (rebuild guide, step 9)
- `bags/`, `calibrationdata/`: recordings and raw calibration images
- `atlas_ezo_ros2/`: a nested git repo with its own remote, [Pranav0922/ezo_rtd_ros2](https://github.com/Pranav0922/ezo_rtd_ros2). A copy of the DO node already lives here as `atlas_do_node.py`, so it is not needed for a rebuild.
- Dotfiles, virtualenvs, and colcon `build/`/`install/`/`log/` artifacts
