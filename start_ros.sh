#!/bin/bash

# Prevent multiple concurrent instances of this script
LOCKFILE=/tmp/start_ros.lock
exec 200>"$LOCKFILE"
flock -n 200 || { echo "[start_ros] already running, exiting."; exit 1; }

SESSION="ros2"
export QT_QPA_PLATFORM=offscreen
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml

# Kill any existing session with this name
tmux kill-session -t $SESSION 2>/dev/null || true
sleep 1

# Create a new detached tmux session (force bash in each window)
tmux new-session -d -s $SESSION -n "Left Camera" bash

# Left camera (auto-restart on crash, waits for device, pauses when /tmp/cameras_paused exists)
tmux send-keys -t $SESSION:"Left Camera" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do while [ -f /tmp/cameras_paused ]; do sleep 1; done; while [ ! -e /dev/video29 ]; do echo '[left camera] waiting for device...'; sleep 2; done; ros2 run camera_ros camera_node --ros-args --param camera:=/base/axi/pcie@120000/rp1/i2c@80000/imx219@10 --param camera_info_url:=file:///home/catabot-7/calibration/camera_info/imx219__base_axi_pcie_120000_rp1_i2c_80000_imx219_10_800x600.yaml --param format:=RGB888 --param width:=800 --param height:=600 --param orientation:=0 --param output_rotation:=0 -r __ns:=/left --param frame_id:=narrow_stereo/left; echo '[left camera] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Right camera (auto-restart on crash, waits for device before retrying)
tmux new-window -t $SESSION -n "Right Camera" bash
tmux send-keys -t $SESSION:"Right Camera" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do while [ -f /tmp/cameras_paused ]; do sleep 1; done; while [ ! -e /dev/video20 ]; do echo '[right camera] waiting for device...'; sleep 2; done; ros2 run camera_ros camera_node --ros-args --param camera:=/base/axi/pcie@120000/rp1/i2c@88000/imx219@10 --param camera_info_url:=file:///home/catabot-7/calibration/camera_info/imx219__base_axi_pcie_120000_rp1_i2c_88000_imx219_10_800x600.yaml --param format:=RGB888 --param width:=800 --param height:=600 -r __ns:=/right --param frame_id:=narrow_stereo/right; echo '[right camera] restarting in 5s...'; sleep 5; done" Enter

sleep 8

# Disparity node (auto-restart on crash)
# Custom Python disparity node (~/disparity_node.py): subscribes to /left+/right
# /camera/image_raw (bgra8), converts to mono8, ApproximateTimeSynchronizer with
# 1.5s slop (bumped from 0.3s on 2026-05-18 — see disparity_node.py for rationale),
# computes OpenCV StereoBM disparity, publishes stereo_msgs/DisparityImage on
# /disparity. We use this instead of stereo_image_proc.launch.py because the
# debayer step in that launch was starving the rectify_mono nodes (image_mono ~4Hz
# vs cameras at 11-19Hz), so /disparity never published. Cameras already provide
# decoded bgra8, so bypassing debayer+rectify is correct here.
# NOTE: After editing slop, the running disparity_node must be restarted to pick
# it up. From this host:  tmux send-keys -t ros2:"Disparity Node" C-c
tmux new-window -t $SESSION -n "Disparity Node" bash
tmux send-keys -t $SESSION:"Disparity Node" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do python3 /home/catabot-7/disparity_node.py; echo '[disparity] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Point cloud node — DISABLED 2026-05-11 to save CPU; image_sub_sync.py only uses /disparity.
# To re-enable, uncomment the three lines below.
# tmux new-window -t $SESSION -n "Point Cloud Node" bash
# tmux send-keys -t $SESSION:"Point Cloud Node" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do ros2 run stereo_image_proc point_cloud_node --ros-args -r left/image_rect_color:=/left/camera/image_raw -r left/camera_info:=/left/camera/camera_info -r right/camera_info:=/right/camera/camera_info -p approximate_sync:=true -p approximate_sync_tolerance_second:=0.3; echo '[point cloud] restarting in 5s...'; sleep 5; done" Enter
# sleep 2

# YOLO (docker, auto-restart on crash)
# Fast CPU profile: image_sub_sync.py consumes /yolo/detections directly, so the
# tracker is disabled to avoid a second full image conversion path.
tmux new-window -t $SESSION -n "YOLO" bash
tmux send-keys -t $SESSION:"YOLO" "while true; do docker run --rm --network host -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_udp.xml -e YOLO_CONFIG_DIR=/tmp/ultralytics -v /home/catabot-7/fastdds_udp.xml:/fastdds_udp.xml -v /home/catabot-7/yolo_models:/models yolo_ros:jazzy-local bash -c 'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 launch yolo_bringup yolo.launch.py input_image_topic:=/left/camera/image_raw device:=cpu imgsz_height:=320 imgsz_width:=320 image_reliability:=2 max_det:=50 use_debug:=False use_tracking:=False model:=/models/yolov8n_ncnn_model'; echo '[yolo] restarting in 10s...'; sleep 10; done" Enter

sleep 2

# RTD temperature probe — Atlas EZO-RTD on Pi GPIO14/15 UART (/dev/ttyAMA0)
# Publishes /atlas/rtd/temperature and /atlas/rtd/raw; image_sub_sync.py folds
# the latest Celsius reading into /output/vec index 7.
tmux new-window -t $SESSION -n "RTD Probe" bash
tmux send-keys -t $SESSION:"RTD Probe" "sg dialout -c 'while true; do bash -lc \"export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source /home/catabot-7/camera_ws/install/setup.bash && python3 /home/catabot-7/atlas_rtd_node.py\"; echo \[rtd\] restarting in 5s...; sleep 5; done'" Enter

sleep 2

# DO probe — Atlas EZO-DO on I2C bus 1, address 0x61 (LED cyan = I2C mode)
# Publishes /atlas/do/dissolved_oxygen (mg/L); temperature compensation comes
# from /atlas/rtd/temperature. Wrapped in 'sg i2c' for /dev/i2c-1 access.
tmux new-window -t $SESSION -n "DO Probe" bash
tmux send-keys -t $SESSION:"DO Probe" "sg i2c -c 'while true; do bash -lc \"export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source /home/catabot-7/camera_ws/install/setup.bash && python3 /home/catabot-7/atlas_do_node.py\"; echo \[do\] restarting in 5s...; sleep 5; done'" Enter

sleep 2

# Image sync node (auto-restart on crash)
tmux new-window -t $SESSION -n "Image Sync" bash
tmux send-keys -t $SESSION:"Image Sync" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && source /home/catabot-7/ros2_yolo_msg_ws/install/setup.bash && while true; do python3 /home/catabot-7/image_sub_sync.py; echo '[image sync] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# MAVROS — full MAVLink integration with Pixhawk; forwards to /dev/ttyUSB0 (radio) for Mission Planner
# Wrapped in 'sg dialout' so MAVROS has serial port access regardless of how groups are inherited
tmux new-window -t $SESSION -n "MAVROS" bash
tmux send-keys -t $SESSION:"MAVROS" "sg dialout -c 'while true; do bash /home/catabot-7/start_mavros.sh; echo \"[mavros] restarting in 5s...\"; sleep 5; done'" Enter

sleep 5

# MAVROS → /mavlink/gps bridge (backwards-compat for image_sub_sync.py)
tmux new-window -t $SESSION -n "MAVROS Bridge" bash
tmux send-keys -t $SESSION:"MAVROS Bridge" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source ~/camera_ws/install/setup.bash && while true; do python3 /home/catabot-7/mavros_gps_bridge.py; echo '[mavros bridge] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Obstacle publisher — /output/vec → /mavros/obstacle/send (LaserScan) for ArduPilot BendyRuler
tmux new-window -t $SESSION -n "Obstacle Pub" bash
tmux send-keys -t $SESSION:"Obstacle Pub" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source ~/camera_ws/install/setup.bash && while true; do python3 /home/catabot-7/obstacle_publisher.py; echo '[obstacle pub] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Camera watchdog — kills stuck camera nodes so the restart loop above revives them
tmux new-window -t $SESSION -n "Cam Watchdog" bash
tmux send-keys -t $SESSION:"Cam Watchdog" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source ~/camera_ws/install/setup.bash && while true; do python3 /home/catabot-7/camera_watchdog.py; echo '[watchdog] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Bag Manager — record/play bags via ROS 2 services
# ros2 service call /bag/record/start std_srvs/srv/Trigger
# ros2 service call /bag/record/stop  std_srvs/srv/Trigger
# ros2 service call /bag/play/start   std_srvs/srv/Trigger
# ros2 service call /bag/play/stop    std_srvs/srv/Trigger
# auto_record starts one continuous recording ~15s after boot and keeps it
# running until shutdown/power cut — one bag per boot (i.e. per mission),
# not 60s segments (changed 2026-07-14). The recorder rolls to a new file
# inside that single bag dir every 300s (--max-bag-duration) and
# zstd-compresses each file as it closes, so a power cut only costs the
# active file's compression plus metadata.yaml. bag_uploader.py (next
# window) ships the finished bag to Dropbox — a bag only finishes when
# recording stops, so that effectively happens at the NEXT boot — then
# deletes it locally.
# Records only the camera views + MAVROS (RECORD_TOPICS/RECORD_REGEX in
# bag_manager.py — /compressed image topics, camera_info, /mavros/.*; no
# /disparity) — storage is mcap, so files land as
# <bag_dir>/<name>_N.mcap.zstd. See commands.txt under "Bag Recording" for
# the measured sizes/compression time.
tmux new-window -t $SESSION -n "Bag Manager" bash
tmux send-keys -t $SESSION:"Bag Manager" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source /home/catabot-7/camera_ws/install/setup.bash && source /home/catabot-7/ros2_yolo_msg_ws/install/setup.bash && while true; do python3 /home/catabot-7/bag_manager.py --ros-args -p auto_record:=True -p record_on_arm:=False; echo '[bag manager] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Bag Upload — ships finished bags to Dropbox (rclone remote 'dropbox',
# one-time auth steps in commands.txt) and deletes each one locally after
# the upload verifies. Mission bags finish at shutdown/power cut, so they
# upload on the next boot. Needs no ROS environment.
# Destination (remote name + path) is read from ~/bag_upload.conf, falling
# back to dropbox/catabot_bags if that file is absent — see commands.txt
# under "Bag upload" for the config format and the current REMOTE_DIR TODO.
tmux new-window -t $SESSION -n "Bag Upload" bash
tmux send-keys -t $SESSION:"Bag Upload" "while true; do python3 /home/catabot-7/bag_uploader.py; echo '[bag upload] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Electromagnet — GPIO 18 via active-low relay (released = pin HIGH).
# Web UI on :5000, ROS control on /electromagnet/command|set|toggle.
# Must run at boot so the pin is actively held released and commands have a listener.
tmux new-window -t $SESSION -n "Electromagnet" bash
tmux send-keys -t $SESSION:"Electromagnet" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && while true; do python3 /home/catabot-7/ros-gpio-control/web_gpio_node.py --ros-args -p active_high:=false -p initial_state:=false; echo '[electromagnet] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# RC → Electromagnet bridge — RC transmitter switch (channel 7 by default, via
# MAVROS /mavros/rc/in) publishes to /electromagnet/command. Change the channel
# with -p rc_channel:=N; find your switch with -p log_channels:=true.
tmux new-window -t $SESSION -n "RC Magnet" bash
tmux send-keys -t $SESSION:"RC Magnet" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && while true; do python3 /home/catabot-7/ros-gpio-control/rc_electromagnet_node.py --ros-args -p rc_channel:=7; echo '[rc magnet] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Sensor dashboard — subscribes to /atlas/rtd/temperature and /atlas/do/* and
# shows live readings at http://<pi-ip>:5001 (JSON at /data) plus a summary
# line in this window every 5 s. Port 5000 is the electromagnet web UI.
tmux new-window -t $SESSION -n "Sensor Dash" bash
tmux send-keys -t $SESSION:"Sensor Dash" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && while true; do python3 /home/catabot-7/sensor_dashboard_node.py; echo '[sensor dash] restarting in 5s...'; sleep 5; done" Enter
