# Rebuild guide: blank SD card to a running catabot-7

This guide rebuilds the Pi side of the boat from this repository alone. At the end, every node starts at boot and publishes its topics. The boat side (motor wiring, ESC calibration, ArduPilot parameters, water tests) is covered separately in [`setup_guide.md`](setup_guide.md).

Everything assumes the username `catabot-7` with home at `/home/catabot-7`. Keep that username: the scripts hardcode absolute paths.

## Hardware

| Part | Connection | Shows up as |
|---|---|---|
| Raspberry Pi 5 Model B | | Ubuntu 24.04 LTS arm64 |
| 2× IMX219 camera modules | CSI `cam0` = right, `cam1` = left; baseline 58.98 mm | `/dev/video20` (right), `/dev/video29` (left) |
| Pixhawk 6C | USB | `/dev/ttyACM0` at 115200 |
| 915 MHz telemetry radio | USB | `/dev/ttyUSB0` at 57600 |
| Atlas EZO-RTD temperature probe | UART on GPIO 14/15 | `/dev/ttyAMA0` at 9600 |
| Atlas EZO-DO dissolved oxygen probe | I2C bus 1 | address `0x61` |
| Electromagnet through a relay (active low) | GPIO 18 | |
| RC receiver | into the Pixhawk | `/mavros/rc/in` |

EZO-DO wiring: TX → Pi pin 3 (SDA), RX → pin 5 (SCL), VCC → pin 1 (3.3 V, not 5 V), GND and PGND → pin 6. On the probe interface board, both ground prongs go to PGND and the signal wire to PRB. Solder those two wires to the board; push-on jumper caps lose contact (that intermittent open circuit cost a day of debugging, see the [2026-07-08 log](2026-07-08.md)).

Electromagnet warning: the relay input is active low, so an undriven pin energizes the magnet through the Pi's internal pull-down. The boot config holds GPIO 18 high from power-on and `web_gpio_node.py` holds it after that. If the magnet is on when it should not be, nothing is driving the pin.

## 1. Flash the OS

Ubuntu Server 24.04 LTS (64-bit) with Raspberry Pi Imager. Set the username to `catabot-7`.

## 2. Check the repo out into the home directory

The repo root is the home directory itself, so clone it in place rather than into a subfolder:

```bash
cd ~
git init
git remote add origin git@github.com:AEnldlya/Catabot7Test.git
git fetch origin main
git checkout -f -b main origin/main
```

Dotfiles such as `.bashrc` are gitignored and stay untouched.

## 3. Boot configuration

```bash
sudo bash ~/restore_boot_config.sh
sudo reboot
```

The script installs `config.txt.recovered` as `/boot/firmware/config.txt` after backing up the old file. That config enables I2C and SPI, enables the GPIO 14/15 UART (`enable_uart=1` plus `dtoverlay=uart0`), declares both IMX219 cameras explicitly (`camera_auto_detect=0`, `dtoverlay=imx219,cam0` and `cam1`), and holds GPIO 18 high from early boot (`gpio=18=op,dh`) so the magnet relay stays released.

After the reboot, `ls /dev/video*` should include `/dev/video20` and `/dev/video29`; `start_ros.sh` waits on exactly those two device nodes.

## 4. System packages

Install ROS 2 Jazzy from the official apt repository (follow the "Ubuntu (deb packages)" page in the ROS 2 Jazzy docs), then:

```bash
sudo apt install ros-jazzy-desktop ros-dev-tools python3-colcon-common-extensions \
  ros-jazzy-cv-bridge ros-jazzy-stereo-image-proc ros-jazzy-image-view \
  ros-jazzy-mavros ros-jazzy-mavros-extras \
  tmux docker.io i2c-tools \
  python3-flask python3-gpiozero python3-lgpio python3-serial \
  python3-opencv python3-numpy

sudo bash ~/install_geographiclib_datasets.sh   # MAVROS will not start without these

pip3 install --user --break-system-packages pymavlink smbus2
```

## 5. Groups, swap, and shell environment

```bash
sudo usermod -aG dialout,i2c,video,docker catabot-7
# log out and back in so the groups apply
```

Without `i2c`, the DO probe window in tmux hangs at a `Password:` prompt (the `sg i2c` wrapper in `start_ros.sh` asks for a group password). Without `dialout`, MAVROS and the RTD node cannot open their serial ports.

Grow swap to 4 GB. Colcon builds and the vision pipeline ran the Pi out of memory with the stock swap (see the [2026-04-16 log](2026-04-16.md)):

```bash
sudo fallocate -l 4G /swapfile && sudo chmod 600 /swapfile
sudo mkswap /swapfile && sudo swapon /swapfile
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
```

Every shell that talks to ROS needs this environment. `start_ros.sh` sets it for each node itself, but you need it in interactive shells too, so consider adding it to `.bashrc`:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
source ~/ros2_yolo_msg_ws/install/setup.bash
```

The Fast DDS profile forces UDP transport. Without it, Fast DDS tries shared memory, which fails on this Pi, and nodes silently cannot see each other (the Docker container included).

## 6. Build libcamera from source

`camera_ros` needs a newer libcamera than Ubuntu 24.04 ships (apt has 0.2, this build uses 0.5.1). The exact source tree is vendored at `~/libcamera`:

```bash
sudo apt install meson ninja-build pkg-config libyaml-dev python3-yaml python3-ply \
  python3-jinja2 libgnutls28-dev openssl libudev-dev libevent-dev

cd ~/libcamera
meson setup build --buildtype=release \
  -Dpipelines=rpi/vc4,rpi/pisp -Dipas=rpi/vc4,rpi/pisp \
  -Dv4l2=true -Dgstreamer=enabled -Dtest=false -Dlc-compliance=disabled \
  -Dcam=disabled -Dqcam=disabled -Ddocumentation=disabled -Dpycamera=enabled
ninja -C build
sudo ninja -C build install
sudo ldconfig
```

If `meson setup` complains about a missing dependency, install the package it names and rerun. The library lands in `/usr/local/lib/aarch64-linux-gnu/`, which is where the camera_ros build will find it.

## 7. Build the ROS workspaces

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_yolo_msg_ws && colcon build
cd ~/camera_ws && colcon build --symlink-install
```

`camera_ws` holds the camera_ros C++ driver. `ros2_yolo_msg_ws` holds the `yolo_msgs` definitions that `image_sub_sync.py` and `bag_manager.py` import; any shell that runs those nodes must source both install spaces (`start_ros.sh` already does).

## 8. Install the stereo calibration

```bash
mkdir -p ~/.ros/camera_info
cp ~/calibration/camera_info/*.yaml ~/.ros/camera_info/
```

camera_ros loads calibration through `camera_info_manager`, which looks the file up by camera name in `~/.ros/camera_info/`. The tracked filenames encode the Pi 5 CSI paths, so they resolve unchanged on the same hardware.

All of the depth math depends on these two files. `disparity_node.py` builds its rectification maps from the published CameraInfo and deliberately publishes nothing until it has both, and `image_sub_sync.py` converts disparity to metres using the rectified focal length and baseline. A missing calibration therefore shows up as a silent `/disparity` topic, not as an error.

If you change or remount the cameras, recalibrate (calibrator commands are in `archive/config/ros2-run-camera-calibration.txt`), replace the files in `~/.ros/camera_info/`, then copy them back into `~/calibration/camera_info/` and commit.

## 9. Build the YOLO Docker image and fetch the model

```bash
cd ~/camera_ws/src/yolo_ros
docker build -t yolo_ros:jazzy-local --build-arg ROS_DISTRO=jazzy .

mkdir -p ~/yolo_models
wget -O ~/yolo_models/yolov8n.pt \
  https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8n.pt

# Export to NCNN — start_ros.sh runs this export, not the .pt directly
# (~15% faster on the Pi's ARM cores, same accuracy; benchmarked 2026-07-09)
docker run --rm -v ~/yolo_models:/models yolo_ros:jazzy-local \
  yolo export model=/models/yolov8n.pt format=ncnn imgsz=320
```

Any YOLOv8n weights from Ultralytics work; `start_ros.sh` mounts `~/yolo_models` into the container and passes `model:=/models/yolov8n_ncnn_model`.

YOLO runs in a container so ultralytics and torch stay off the host Python. The image must be built from `ros:jazzy` (hence the build arg) to match the host DDS: the stock Humble-based image produced Fast DDS participant errors (see the [2026-06-30 log](2026-06-30.md)). The container runs with `--network host` and the same `fastdds_udp.xml` as the host.

## 10. Put the Atlas probes in the right mode

RTD: works in its factory UART mode on `/dev/ttyAMA0` at 9600. Nothing to configure.

DO: the chip ships in UART mode and must be switched to I2C once (the setting survives power cycles): power off, jumper PRB to TX, power on, wait for the LED to turn blue, remove the jumper. Steady green LED means still UART, steady blue means I2C. Verify with `i2cdetect -y 1`, which should show a device at `0x61`.

Then calibrate once in air (stored in the chip's EEPROM): stop the DO node first so two processes don't interleave I2C traffic, send the `Cal` command to the chip over I2C (a few lines with `smbus2`, or any I2C tool), and confirm `Cal,?` returns `?CAL,1`. A calibrated probe reads about 9 mg/L in room-temperature air. The full procedure with expected outputs is in the [2026-07-08 log](2026-07-08.md).

## 11. Autostart

```bash
crontab -e
```

Add:

```
@reboot /bin/bash -lc 'sleep 10 && /home/catabot-7/start_ros.sh >> /home/catabot-7/ros_startup.log 2>&1'
```

## 12. Reboot and verify

```bash
tmux attach -t ros2
```

Expected windows: Left Camera, Right Camera, Disparity Node, YOLO, RTD Probe, DO Probe, Image Sync, MAVROS, MAVROS Bridge, Obstacle Pub, Cam Watchdog, Bag Manager, Electromagnet, RC Magnet, Sensor Dash.

```bash
ros2 topic hz /left/camera/image_raw          # roughly 10 to 19 Hz
ros2 topic hz /right/camera/image_raw
ros2 topic hz /disparity
ros2 topic echo /yolo/detections --once
ros2 topic echo /atlas/rtd/temperature --once
ros2 topic echo /atlas/do/dissolved_oxygen --once
ros2 topic echo /mavros/state --once          # connected: true with the Pixhawk plugged in
ros2 topic echo /output/vec --once
ros2 topic hz /mavros/obstacle/send           # about 10 Hz
```

The electromagnet web UI is at `http://<pi-address>:5000` and the sensor dashboard at `http://<pi-address>:5001`.

Common failures:

| Symptom | Cause |
|---|---|
| DO tmux window shows `Password:` | User not in the `i2c` group, so `sg i2c` prompts |
| Nodes cannot see each other, Docker sees nothing | `FASTRTPS_DEFAULT_PROFILES_FILE` not set in that shell |
| `/disparity` never publishes | Calibration files missing from `~/.ros/camera_info/` (step 8) |
| Camera windows loop on "waiting for device" | Overlay lines missing from `/boot/firmware/config.txt` (step 3), or a camera ribbon is loose |
| MAVROS restarts in a loop | Pixhawk not on the Pi's USB, or geographiclib datasets not installed |
| Magnet energizes with the node down | Nothing driving GPIO 18; confirm `gpio=18=op,dh` in the boot config |
| DO reads a flat value that ignores the probe | Probe signal wire lost contact at the interface board (solder it) |

## 13. The boat side

Flash ArduPilot **Rover** firmware on the Pixhawk (Copter firmware produces misleading Mission Planner errors, see the [2026-05-18 log](2026-05-18.md)), then work through [`setup_guide.md`](setup_guide.md) phases 1 to 11: wiring, ESC calibration, sensor calibration, safety parameters, water tests, and obstacle avoidance.
