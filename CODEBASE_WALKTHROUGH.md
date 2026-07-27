# Catabot-7 codebase walkthrough

Last reviewed: 2026-07-20

## What this repository contains

Catabot-7 is an autonomous surface boat built around a Raspberry Pi 5,
ROS 2 Jazzy, two IMX219 cameras, a Pixhawk running ArduPilot Rover, two
Atlas Scientific water probes, and an electromagnet payload.

This repository is unusual because its root is the Pi user's home
directory. It contains the active robot code, ROS workspaces, hardware
configuration, calibration data, maintenance tools, old experiments, and
some large vendored projects. The robot does not run all of it. The active
system is mostly the Python files in the repository root, `start_ros.sh`,
`camera_ws`, `ros2_yolo_msg_ws`, `ros-gpio-control`, and the installed
libcamera build.

## Runtime data flow

```text
Left IMX219 camera ----+
                       +--> rectification + StereoBM --> /disparity ------+
Right IMX219 camera ---+                                             |
                                                                    |
Left camera image --> YOLO container --> /yolo/detections ----------+
                                                                    |
Pixhawk --> MAVROS --> GPS bridge --> /mavlink/gps -----------------+
RTD temperature probe --> /atlas/rtd/temperature -------------------+
DO probe --> /atlas/do/dissolved_oxygen ----------------------------+
                                                                    v
                                                       image_sub_sync.py
                                                                    |
                                                                    v
                                                             /output/vec
                                                                    |
                                                                    v
                                                       obstacle_publisher.py
                                                                    |
                                                                    v
                                                    /mavros/obstacle/send
                                                                    |
                                                                    v
                                                    ArduPilot BendyRuler
```

The electromagnet and bag-recording systems run alongside this pipeline.
They do not pass through `image_sub_sync.py`.

## How the system starts

The main entry point is `start_ros.sh`. A crontab entry runs it after boot.

The script:

- Acquires `/tmp/start_ros.lock` so two startup scripts cannot execute at
  the same time.
- Deletes any previous tmux session named `ros2`.
- Creates a detached tmux session with one window per process.
- Sources ROS and the required workspace setup files in each window.
- Wraps nearly every process in an infinite restart loop.
- Waits for required camera and serial devices before starting the nodes
  that need them.
- Uses `sg dialout` and `sg i2c` to provide serial and I2C access.

The active tmux windows are:

1. Left Camera
2. Right Camera
3. Disparity Node
4. YOLO
5. RTD Probe
6. DO Probe
7. Image Sync
8. MAVROS
9. MAVROS Bridge
10. Obstacle Pub
11. Cam Watchdog
12. Bag Manager
13. Bag Upload
14. Electromagnet
15. RC Magnet
16. Sensor Dash

Because most windows contain a `while true` loop, killing a node normally
causes it to return after five or ten seconds. Attach to the system with:

```bash
tmux attach -t ros2
```

## Camera capture

The two cameras use the C++ `camera_ros` driver in
`camera_ws/src/camera_ros/src/CameraNode.cpp`.

The boot settings are:

- Left camera: physical libcamera ID ending in `i2c@80000/imx219@10`,
  namespace `/left`, 800x600 RGB888.
- Right camera: physical libcamera ID ending in `i2c@88000/imx219@10`,
  namespace `/right`, 800x600 RGB888.
- Left frame ID: `narrow_stereo/left`.
- Right frame ID: `narrow_stereo/right`.

Each driver publishes:

- `/<side>/camera/image_raw`
- `/<side>/camera/image_raw/compressed`
- `/<side>/camera/camera_info`

`start_ros.sh` passes both the physical libcamera ID and an explicit
`camera_info_url` under `calibration/camera_info`. This binds each namespace
to the correct sensor and makes the tracked YAML the runtime source of truth,
instead of depending on camera enumeration order or a potentially stale copy
under `~/.ros/camera_info`.

The YAML `camera_name` is CameraInfoManager's physical device key and matches
the filename stem. It is not a ROS topic or TF frame: published messages keep
`header.frame_id` set to `narrow_stereo/left` or `narrow_stereo/right`.

The local `CameraNode.cpp` has two important changes from the upstream
driver.

First, libcamera allocates several requests and processes them in separate
threads. Under load, a newer request can finish before an older one. The
local code treats the frame sequence as an atomic high-water mark instead
of asserting that every processing thread finishes in order.

Second, libcamera's ISP pads each image row. For example, an 800-pixel BGR
row may occupy 2432 bytes instead of the tightly packed 2400 bytes. Python
`cv_bridge` did not handle that stride correctly and produced a diagonal
seam in the image. The driver now copies each row into a tightly packed ROS
image before publishing it.

JPEG compression is done only when the compressed topic has subscribers.
The bag recorder creates those subscriptions while it is recording.

`camera_watchdog.py` monitors both raw camera topics. It waits through a
60-second startup grace period. After that, if either camera publishes no
frame for 30 seconds, the watchdog sends `SIGTERM` to that camera process.
The tmux restart loop starts it again.

## Stereo disparity and depth

`disparity_node.py` replaces the heavier standard `stereo_image_proc`
pipeline.

For each approximately synchronized pair it:

1. Converts both camera images to grayscale.
2. Reads the intrinsic, distortion, rectification, and projection matrices
   from each `CameraInfo` message.
3. Builds OpenCV rectification maps.
4. Undistorts and rectifies both images with `cv2.remap`.
5. Runs OpenCV `StereoBM` with 64 disparity levels and a 15-pixel block.
6. Publishes `stereo_msgs/DisparityImage` on `/disparity`.

The cameras free-run rather than sharing a hardware trigger. The
`ApproximateTimeSynchronizer` keeps 30 images per camera and permits up to
1.5 seconds of timestamp difference. The node logs the real mean and
maximum timestamp drift every five seconds.

The node refuses to publish disparity until both cameras provide usable
calibration. That behavior is intentional. Computing disparity on the raw
images mixes different principal points and rotations, which makes the
normal stereo depth formula wrong.

For rectified stereo, depth is:

```text
depth_metres = focal_length_pixels * baseline_metres / disparity_pixels
```

The tracked calibration currently gives approximately:

```text
rectified focal length = 574.107 pixels
baseline               = 0.05898 metres
```

Those values come from the projection matrices in
`calibration/camera_info/*.yaml`. `DisparityImage.f` carries the rectified
focal length and `DisparityImage.t` carries the baseline so downstream code
does not have to duplicate the calibration calculation.

## YOLO object detection

YOLO runs in Docker. This keeps PyTorch, Ultralytics, and NCNN out of the
host Python installation.

The image is built from `camera_ws/src/yolo_ros/Dockerfile`. At boot the
container uses:

- ROS 2 Jazzy, matching the host.
- Host networking for DDS communication.
- The same UDP-only Fast DDS profile as the host.
- CPU inference.
- A YOLOv8n model exported to NCNN.
- 320x320 inference resolution.
- A maximum of 50 detections.
- No tracker, debug renderer, or separate 3D YOLO node.

The YOLO node subscribes to `/left/camera/image_raw`. It converts the ROS
image to OpenCV, runs Ultralytics inference, converts the resulting boxes
back to source-image pixel coordinates, and publishes
`yolo_msgs/DetectionArray` on `/yolo/detections`.

The container builds its own copy of `yolo_msgs`. The host also needs those
message definitions so `image_sub_sync.py` can import them. The host copy is
built separately from `ros2_yolo_msg_ws`.

## Sensor fusion and obstacle geometry

`image_sub_sync.py` is the central application node. It combines:

- `/disparity`
- `/left/camera/camera_info`
- `/yolo/detections`
- `/mavlink/gps`
- `/atlas/rtd/temperature`
- `/atlas/do/dissolved_oxygen`

YOLO runs much more slowly than disparity. The fusion node keeps the last
ten detection messages and selects the detection message closest to each
disparity timestamp. A detection can be reused for up to two seconds.

YOLO boxes are in the raw left-camera image, while the disparity map is in
the rectified left-camera image. The node transforms every box corner and
center with `cv2.undistortPoints` before looking up disparity. This keeps
depth and bearing in the same coordinate frame.

For each detected object, the node:

1. Maps its raw YOLO bounding box into the rectified image.
2. Collects valid disparity pixels inside the transformed box.
3. Uses the median disparity if at least four pixels are valid.
4. Calculates depth with `f * B / disparity`.
5. Calculates center, left-edge, and right-edge bearings.
6. Estimates the object's physical width.
7. Checks whether the object enters the boat's forward collision corridor.

The collision codes are:

- `1`: the object is closer than 6 m and either crosses the optical axis or
  its center is within 0.4 m laterally.
- `0`: the object is closer than 6 m but laterally clear.
- `3`: the object is farther away or has no usable depth.

The output is a positional `Float32MultiArray` on `/output/vec`.

| Indices | Contents |
|---|---|
| 0-6 | latitude, longitude, altitude, heading, speed, GPS fix type, satellite count |
| 7 | water temperature in degrees Celsius |
| 8 | dissolved oxygen in mg/L |
| 9 onward | seven floats per detected object |

Each object block is:

```text
[depth, center_angle, width, collide, side, left_angle, right_angle]
```

The angles are radians and positive to the right. `side` is `0` for left,
`1` for right, and `0.5` when the box crosses the optical axis.

The fusion message does not preserve YOLO class names or confidence scores.
Every detected class with usable depth is treated as an obstacle candidate.

## Converting detections for ArduPilot

`obstacle_publisher.py` converts `/output/vec` into a
`sensor_msgs/LaserScan` at 10 Hz.

It creates about 2.5-degree angular bins across 75 degrees left to 75
degrees right. For each detected object, the object's depth is written into
every bin from its left bearing to its right bearing. If objects overlap,
the closest depth wins.

The scan is published on `/mavros/obstacle/send`. MAVROS converts it to a
MAVLink `OBSTACLE_DISTANCE` message. ArduPilot's BendyRuler planner uses that
message to steer around the obstacle while continuing toward the mission
waypoint.

`obstacle_publisher.py` does not use the fusion node's `collide` value. It
forwards every object with a valid positive depth, clipped to the scan's
0.3-10 m range. BendyRuler makes the final avoidance decision.

## Pixhawk, GPS, and the telemetry radio

`start_mavros.sh` waits for `/dev/ttyACM0` and launches MAVROS at 115200
baud. If `/dev/ttyUSB0` exists, MAVROS also forwards the full MAVLink stream
to the 915 MHz telemetry radio at 57600 baud. Mission Planner connects to
the radio on the ground station.

`mavros_gps_bridge.py` collects several MAVROS topics and republishes them
in the older seven-float format expected by `image_sub_sync.py`:

```text
[latitude, longitude, altitude, heading, speed, fix_type, satellites]
```

It publishes that array on `/mavlink/gps` four times per second.

`mavlink_gps_node.py` is a fallback implementation that talks directly to
the Pixhawk through `pymavlink`. It is not started at boot. It should not run
at the same time as MAVROS because both processes would try to own the same
serial port.

## Water-quality probes

`atlas_rtd_node.py` controls the Atlas EZO-RTD temperature board over UART.

It:

- Tries `/dev/serial0` and `/dev/ttyAMA0` at 9600 baud.
- Queries device information, supply voltage, restart reason, calibration,
  scale, and LED state at startup.
- Polls the probe at 1 Hz.
- Converts Fahrenheit or Kelvin readings to Celsius when necessary.
- Publishes Celsius on `/atlas/rtd/temperature`.
- Publishes the probe's unconverted value on `/atlas/rtd/raw`.

`atlas_do_node.py` controls the Atlas EZO-DO board over `/dev/i2c-1` at
address `0x61`.

It implements the EZO I2C protocol directly. The first returned byte is a
status code, followed by a null-padded ASCII result. The node publishes
dissolved oxygen in mg/L and optionally percent saturation.

The DO node subscribes to the RTD temperature. When water temperature
changes by at least 0.3 degrees Celsius, it sends the new temperature to the
DO circuit for compensation.

`sensor_dashboard_node.py` displays the readings in two places:

- A browser page on port 5001, with JSON at `/data`.
- A summary in its tmux window every five seconds.

A reading older than five seconds is marked stale.

## Electromagnet payload

`ros-gpio-control/web_gpio_node.py` is the only process that should own
GPIO 18.

It provides:

- A web interface on port 5000.
- `/electromagnet/command`, a `std_msgs/Bool` command topic.
- `/electromagnet/state`, a transient-local state topic.
- `/electromagnet/set`, a `SetBool` service.
- `/electromagnet/toggle`, a `Trigger` service.

The relay is active-low. The software still uses normal semantics where
`true` means "magnet energized". `gpiozero` handles the physical inversion.
On a clean shutdown, the node releases the magnet.

`ros-gpio-control/rc_electromagnet_node.py` maps RC channel 7 to the command
topic:

- PWM at or above 1700 energizes the magnet.
- PWM at or below 1300 releases it.
- Values between those thresholds change nothing.
- Commands are published only when the switch changes state.
- Invalid or missing RC input holds the previous magnet state.

It listens to both `/mavros/rc/in` and raw MAVLink `RC_CHANNELS` frames. The
raw fallback exists because this Pixhawk sometimes carries valid channel
values even when MAVROS publishes an empty RC channel array. The node also
requests RC data at 10 Hz so switch changes arrive promptly.

The boot configuration drives GPIO 18 high before userspace starts. This is
important because an undriven active-low relay would energize the magnet.

## Bag recording and upload

`bag_manager.py` exposes these services:

```text
/bag/record/start
/bag/record/stop
/bag/play/start
/bag/play/stop
```

At boot it waits 15 seconds, then starts one continuous recording for the
mission. The recorder rolls to a new file every 300 seconds inside the same
bag directory and compresses each closed file with zstd.

It records only:

- Both JPEG camera topics.
- Both camera-info topics.
- Every `/mavros/.*` topic.

It does not record raw images, disparity, YOLO, `/output/vec`, or water
sensors. New recordings are refused when less than 5 GB is free.

Playback loops the requested bag. Because current bags contain JPEG images,
the manager starts two `image_transport republish` processes to recreate the
raw left and right image topics expected by the rest of the pipeline.

`bag_uploader.py` scans `~/bags` every 30 seconds.

- A clean bag has `metadata.yaml` and has been quiet for at least 20 seconds.
- A power-cut bag has no metadata and must be quiet for at least ten minutes.
- The script copies the bag using `rclone`.
- It verifies the remote copy with `rclone check`.
- It deletes the local directory only after verification succeeds.

Network and quota failures leave the local bag untouched for the next retry.
The current upload configuration warns that the Dropbox account is much
smaller than the amount of data produced by a long mission.

Two tools can turn bags into video:

- `mcap_compressed_to_mp4.py` reads CDR and MCAP without ROS and sends decoded
  frames to ffmpeg.
- `view_bag_direct.py` uses ROS libraries for interactive playback or MP4
  export.

`mcap_compressed_to_mp4.py` currently searches for `*.mcap`. It cannot open
`*.mcap.zstd` directly, so file-compressed bags must be decompressed first.

## Stereo calibration workflow

The calibration workflow has three main files.

`calibration/capture_calib_pairs.py` subscribes to both raw cameras,
synchronizes them, and detects either a checkerboard or an ArUco/AprilTag
grid. It saves a pair only when both images see enough of the target and the
target has moved far enough from the previous capture. A headless web preview
runs on port 5002 and shows detections and image coverage.

`calibration/calibrate_stereo.py` works offline. It reloads all captured
pairs and runs:

1. `cv2.calibrateCamera` for the left camera.
2. `cv2.calibrateCamera` for the right camera.
3. `cv2.stereoCalibrate` with fixed intrinsics.
4. `cv2.stereoRectify` to produce the rectification and projection matrices.

Without `--install`, it writes candidate YAML files to
`calibration/camera_info_new`. With `--install`, it backs up the current ROS
calibration and copies the new files into both `~/.ros/camera_info` and the
tracked `calibration/camera_info` directory. The tracked copy is the source
used by `start_ros.sh`; the home-directory copy supports manual runs that use
CameraInfoManager's default URL.

`calibration/RECALIBRATION.md` contains the complete capture, solve, install,
restart, and verification procedure.

The current recalibration note says the lenses were physically replaced and
the old calibration became invalid. Unless a new calibration has since been
solved and installed, stereo depth should not be trusted yet.

## Build and communication setup

The repository is not one ROS package. It contains several workspaces and
standalone nodes.

`camera_ws` contains:

- The compiled C++ `camera_ros` package.
- The `yolo_ros` source used to build the Docker image.

`ros2_yolo_msg_ws` contains the host-side `yolo_msgs` interface package.

`libcamera` is a vendored libcamera 0.5.1 source tree. It is built with Meson
and Ninja and installed into `/usr/local`. Ubuntu's packaged libcamera was
too old for this camera setup.

Every interactive shell that communicates with the running ROS graph should
use:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source /home/catabot-7/camera_ws/install/setup.bash
source /home/catabot-7/ros2_yolo_msg_ws/install/setup.bash
```

`fastdds_udp.xml` disables shared-memory transport and forces UDP. The Pi and
the YOLO container must use the same profile or they may not discover each
other. The bag recorder is the one exception: `bag_manager.py` removes that
environment variable for `ros2 bag record` because recordings captured zero
messages when it was present.

`config.txt.recovered` is the canonical Raspberry Pi boot configuration. It
enables both cameras, I2C, SPI, the GPIO 14/15 UART, and the early GPIO 18
high state. `restore_boot_config.sh` backs up the live boot file before
installing it.

The full rebuild procedure is in `used/rebuild_guide.md`. Boat wiring,
ArduPilot configuration, water tests, and BendyRuler setup are in
`used/setup_guide.md`.

## Which directories are active

Active at runtime or required to build the runtime:

- Root Python and shell files
- `camera_ws`
- `ros2_yolo_msg_ws`
- `ros-gpio-control`
- `calibration/camera_info`
- `libcamera`
- `yolo_models` at runtime, although model weights are intentionally ignored
  by Git

Not used by the current boot path:

- `camera_ws2`
- `ros2_yolo_ws`
- `test_ws`
- `cv_basics`
- `opencv_cam`
- `ros2_shared`
- `ros2_autostart`
- `archive`
- `fable-mode`
- `fusion-fable`
- The nested `atlas_ezo_ros2` repository

Those directories are old copies, upstream experiments, historical scripts,
or unrelated developer tooling. `archive/README.md` explains what replaced
the retired scripts.

Generated colcon `build`, `install`, and `log` directories are ignored by
Git. Bags, model weights, virtual environments, credentials, and most home
directory state are also ignored.

## Tests and known weak spots

The current focused tests cover:

- RTD UART parsing and temperature conversion: four tests.
- Electromagnet state control and Flask routes: five tests.

All nine passed during this review. The active shell scripts also pass
`bash -n` syntax checks.

There are no automated tests for stereo geometry, YOLO/disparity timestamp
matching, obstacle binning, the DO I2C protocol, bag lifecycle, or the full
ROS graph. Those paths are tested manually on the hardware.

The most fragile interface is `/output/vec`. It is an untyped positional
float array shared by several nodes and old bag formats. Adding a field in
the wrong position silently changes how downstream code interprets every
object. A custom ROS message would make this safer and could preserve YOLO
class names and confidence scores.

There are also two small documentation mismatches:

- Some older text in `CLAUDE.md` describes bearings with raw-camera
  intrinsics. The current source maps boxes and bearings into the rectified
  frame.
- Some documents call the obstacle scan "60 bins". The current endpoint-
  inclusive calculation produces 61 samples.

## Recommended reading order

For someone learning the code, this order follows the live data:

1. `start_ros.sh`
2. `camera_ws/src/camera_ros/src/CameraNode.cpp`
3. `disparity_node.py`
4. `camera_ws/src/yolo_ros/yolo_ros/yolo_ros/yolo_node.py`
5. `image_sub_sync.py`
6. `obstacle_publisher.py`
7. `start_mavros.sh` and `mavros_gps_bridge.py`
8. `atlas_rtd_node.py` and `atlas_do_node.py`
9. `ros-gpio-control/web_gpio_node.py`
10. `ros-gpio-control/rc_electromagnet_node.py`
11. `bag_manager.py` and `bag_uploader.py`
12. `calibration/RECALIBRATION.md`
