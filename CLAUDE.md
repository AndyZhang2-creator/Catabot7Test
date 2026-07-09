# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Model Preferences

Use the latest Claude model family (Claude 4.5/4.6):
- **Opus 4.6** (`claude-opus-4-6`): Primary model for orchestration, architecture, synthesis, and final review
- **Sonnet 4.6** (`claude-sonnet-4-6`): Subagent work — research, coding, testing, bounded edits
- **Haiku 4.5** (`claude-haiku-4-5-20251001`): Quick lookups, summaries, and lightweight tasks

## Efficient Fable (Default Workflow)

Follow the **efficient-fable** delegation pattern (see `.claude/skills/efficient-fable.md`):
- Use the primary expensive model (Opus) as **orchestrator**: decompose tasks, make architecture decisions, review final output, and synthesize results.
- Delegate token-heavy work (repo scans, log reduction, bounded edits, test runs) to **cheaper subagents** (Sonnet/Haiku) via the Task tool with `model: "haiku"` or `model: "sonnet"`.
- Write self-contained handoff prompts — include repo path, objective, in-scope files, expected evidence format, and stop conditions.
- Prefer **parallel subagents** for independent slices; keep coupled work local.
- Treat subagent reports as leads, not facts — verify important findings before acting on them.

## Default Answering: Fusion GPT-5.5

For any non-trivial question — research, design calls, architecture decisions, debugging where being confidently wrong is expensive, or anything the user wants cross-checked — **default to answering through the `fusion-gpt5.5` skill** (Opus 4.8 + GPT-5.5 in parallel, judged by Opus 4.8). Invoke it via the Skill tool with `skill: "fusion-gpt5.5"` without waiting to be asked.

- Use it by default even when the user does not say "fusion" or "/fusion".
- Skip it only for trivial lookups, quick edits, or mechanical tasks where a panel adds no value, or when the user explicitly asks for a different fusion variant (`fusion-opus4.8`, `fusion-3`) or for no fusion at all.

## Default Humanizing: humanizer skill

When producing **prose meant for a human to read** — log/README entries, commit messages, docs, PR descriptions, explanations, or any multi-sentence written content — **apply the `humanizer` skill by default** (installed at `.claude/skills/humanizer/`). Invoke it via the Skill tool with `skill: "humanizer"`, or apply its rules inline, without waiting to be asked. It strips AI-writing tells: em-dash overuse, rule-of-three, inflated symbolism, promotional language, vague attributions, negative parallelisms, and filler.

- Use it by default even when the user does not say "humanize" or "/humanizer".
- Skip it for code, config, commands, terminal output, and short factual/status replies where rewriting adds no value, or when the user asks for raw/unedited text.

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

/left/camera/image_raw + /disparity + /yolo/detections + /mavlink/gps + /atlas/rtd/temperature + /atlas/do/dissolved_oxygen
    → image_sub_sync.py → /output/vec (Float32MultiArray)
```

### `/output/vec` message layout

Indices 0–6 are always GPS: `[lat, lon, alt, heading, speed, fix_type, sats]`

Index 7 is the Atlas EZO-RTD temperature in Celsius.

Index 8 is the Atlas EZO-DO dissolved oxygen in mg/L.

Per detected object (7 floats each, appended): `[depth, angleX, ObjWidth, collide, ObjSide, angleLeft, angleRight]`

Disparity is computed on **rectified** images (`disparity_node.py` runs `cv2.remap` before StereoBM), so the disparity map is in the rectified-left frame and `Z = f·B/d` holds with no offset. YOLO runs on the raw left image, so its boxes are mapped raw→rectified (`cv2.undistortPoints`) before sampling disparity. Bearings/widths stay in the raw frame.

- **depth**: `(fx_rect=574.107 × baseline=0.05898m) / disparity` — `fx_rect`/baseline come from the rectified P matrices (`DisparityImage.f`/`.t`)
- **angleX**: `atan((x_center − cx_raw=388.985) / fx_raw=541.088)` — horizontal angle from image center, raw-left frame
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

The `yolo_ros:jazzy-local` Docker image is built from `camera_ws/src/yolo_ros/Dockerfile` with `--build-arg ROS_DISTRO=jazzy` so its DDS matches the host (the stock Humble image hit Fast DDS participant errors). It communicates with the host via `--network host` and the shared FastDDS UDP profile. Both sides must use the same `fastdds_udp.xml`.

Custom YOLO messages (`yolo_msgs`) must be built and sourced in any workspace that runs `image_sub_sync.py` or other nodes consuming `/yolo/detections`.

### Hardware

- `/dev/video20` — right camera (CSI cam0), `/dev/video29` — left camera (CSI cam1); `start_ros.sh` waits on these
- `/dev/ttyACM0` — Pixhawk autopilot (115200 baud)
- `/dev/ttyUSB0` — 915 MHz telemetry radio (57600 baud, optional)
- `/dev/ttyAMA0` — Atlas EZO-RTD probe (UART, 9600 baud); EZO-DO probe on I2C bus 1 at `0x61`
- Camera calibration: `calibration/camera_info/*.yaml`, installed to `~/.ros/camera_info/` where camera_info_manager loads it (rebuild guide step 8); `~/camera_ws/camera_info.ini` is the raw calibrator output
