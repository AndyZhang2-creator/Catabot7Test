# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## System Context

This is a Raspberry Pi running ROS 2 Jazzy (headless — no display server). The system uses tmux for all background processes. The primary ROS 2 workspace is `~/camera_ws`.

**Always set before running ROS 2 commands:**
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
```

## Build

Build the main workspace (C++ camera_ros package):
```bash
cd ~/camera_ws
colcon build --symlink-install
```

Build a single package:
```bash
cd ~/camera_ws
colcon build --packages-select camera_ros
```

Build the custom YOLO message types (must be built before nodes that use them):
```bash
cd ~/ros2_yolo_msg_ws
colcon build
```

## Running Nodes

**Full system startup** (managed by crontab at boot):
```bash
~/start_ros.sh
```

**Attach to running session:**
```bash
tmux attach -t ros2
```

**Individual nodes** (see `commands.txt` for the full one-liners):
```bash
# Left camera (device video1 or video2)
ros2 run camera_ros camera_node --ros-args --param camera:=1 -r __ns:=/left --param frame_id:=narrow_stereo/left

# Right camera (device video0)
ros2 run camera_ros camera_node --ros-args --param camera:=0 -r __ns:=/right --param frame_id:=narrow_stereo/right

# Disparity
ros2 run stereo_image_proc disparity_node --ros-args \
  -r /left/image_rect:=/left/camera/image_raw \
  -r /right/image_rect:=/right/camera/image_raw \
  -r /left/camera_info:=/left/camera/camera_info \
  -r /right/camera_info:=/right/camera/camera_info \
  -p approximate_sync:=true -p approximate_sync_tolerance_second:=0.3

# YOLO (Docker — uses ROS 2 Humble inside container)
docker run --rm --network host \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_udp.xml \
  -v /home/catabot-7/fastdds_udp.xml:/fastdds_udp.xml \
  yolo_ros bash -c 'source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash && \
  ros2 launch yolo_bringup yolo.launch.py input_image_topic:=/left/camera/image_raw device:=cpu imgsz_height:=600 imgsz_width:=800 use_debug:=True model:=yolov8n.pt'

# Image sync / obstacle detection
python3 ~/image_sub_sync.py

# MAVLink GPS bridge
python3 ~/mavlink_gps_node.py
```

## Architecture

### Data Pipeline

```
/dev/video1 → camera_ros (ns=/left)  ──┐
/dev/video0 → camera_ros (ns=/right) ──┼→ stereo_image_proc → /disparity, /points2
                                        └→ YOLO (Docker) → /yolo/detections

/dev/ttyACM0 (Pixhawk, 115200) → mavlink_gps_node.py → /mavlink/gps
                                                       → /dev/ttyUSB0 (915MHz radio forward)

/left/camera/image_raw + /disparity + /yolo/detections + /mavlink/gps
    → image_sub_sync.py → /output/vec (Float32MultiArray)
```

### `/output/vec` message layout

Indices 0–6 are always GPS: `[lat, lon, alt, heading, speed, fix_type, sats]`

Per detected object (7 floats each, appended): `[depth, angleX, ObjWidth, collide, ObjSide, angleLeft, angleRight]`

- **depth**: `(focal_length=2320 × baseline=0.06m) / disparity`
- **angleX**: `atan((x_center − 319.5) / 432.46)` — horizontal angle from image center
- **collide**: `1` = collision risk (depth < 6m, distance from center ≤ 0.4m), `0` = safe, `3` = far

### Key Source Files

| File | Role |
|------|------|
| `image_sub_sync.py` | Core processing node — fuses disparity + YOLO + GPS, computes depth/angle/collision, publishes `/output/vec` |
| `mavlink_gps_node.py` | Reads Pixhawk via serial, publishes GPS to `/mavlink/gps`, optionally forwards to ground station radio |
| `camera_ws/src/camera_ros/` | C++ libcamera driver node (ROS 2 Jazzy) |
| `ros2_yolo_msg_ws/src/yolo_msgs/` | Custom `DetectionArray` message definition (must source this workspace) |
| `start_ros.sh` | Orchestrates all nodes in tmux windows with auto-restart loops |
| `fastdds_udp.xml` | FastDDS middleware config — UDP only, no shared memory (required on Pi) |

### Workspace Dependencies

`yolo_ros` Docker container uses ROS 2 **Humble** (not Jazzy). It communicates with the host via `--network host` and the shared FastDDS UDP profile. Both sides must use the same `fastdds_udp.xml`.

Custom YOLO messages (`yolo_msgs`) must be built and sourced in any workspace that runs `image_sub_sync.py` or other nodes consuming `/yolo/detections`.

### Hardware

- `/dev/video0` — right camera, `/dev/video1` or `/dev/video2` — left camera
- `/dev/ttyACM0` — Pixhawk autopilot (115200 baud)
- `/dev/ttyUSB0` — 915 MHz telemetry radio (57600 baud, optional)
- Camera calibration: `~/camera_ws/camera_info.ini`
