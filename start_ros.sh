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

# Left camera (auto-restart on crash, waits for device before retrying)
tmux send-keys -t $SESSION:"Left Camera" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do while [ ! -e /dev/video29 ]; do echo '[left camera] waiting for device...'; sleep 2; done; ros2 run camera_ros camera_node --ros-args --param camera:=1 -r __ns:=/left --param frame_id:=narrow_stereo/left; echo '[left camera] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Right camera (auto-restart on crash, waits for device before retrying)
tmux new-window -t $SESSION -n "Right Camera" bash
tmux send-keys -t $SESSION:"Right Camera" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do pkill -f 'camera:=0' 2>/dev/null; sleep 1; while [ ! -e /dev/video20 ]; do echo '[right camera] waiting for device...'; sleep 2; done; ros2 run camera_ros camera_node --ros-args --param camera:=0 -r __ns:=/right --param frame_id:=narrow_stereo/right; echo '[right camera] restarting in 5s...'; sleep 5; done" Enter

sleep 8

# Disparity node (auto-restart on crash)
tmux new-window -t $SESSION -n "Disparity Node" bash
tmux send-keys -t $SESSION:"Disparity Node" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do ros2 run stereo_image_proc disparity_node --ros-args -r /left/image_rect:=/left/camera/image_raw -r /right/image_rect:=/right/camera/image_raw -r /left/camera_info:=/left/camera/camera_info -r /right/camera_info:=/right/camera/camera_info -p approximate_sync:=true -p approximate_sync_tolerance_second:=0.3; echo '[disparity] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# Point cloud node (auto-restart on crash)
tmux new-window -t $SESSION -n "Point Cloud Node" bash
tmux send-keys -t $SESSION:"Point Cloud Node" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do ros2 run stereo_image_proc point_cloud_node --ros-args -r left/image_rect_color:=/left/camera/image_raw -r left/camera_info:=/left/camera/camera_info -r right/camera_info:=/right/camera/camera_info -p approximate_sync:=true -p approximate_sync_tolerance_second:=0.3; echo '[point cloud] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# YOLO (docker, auto-restart on crash)
tmux new-window -t $SESSION -n "YOLO" bash
tmux send-keys -t $SESSION:"YOLO" "while true; do docker run --rm --network host -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_udp.xml -v /home/catabot-7/fastdds_udp.xml:/fastdds_udp.xml yolo_ros bash -c 'source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 launch yolo_bringup yolo.launch.py input_image_topic:=/left/camera/image_raw device:=cpu imgsz_height:=416 imgsz_width:=416 use_debug:=False model:=yolov8n.pt'; echo '[yolo] restarting in 10s...'; sleep 10; done" Enter

sleep 2

# Image sync node (auto-restart on crash)
tmux new-window -t $SESSION -n "Image Sync" bash
tmux send-keys -t $SESSION:"Image Sync" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do python3 /home/catabot-7/image_sub_sync.py; echo '[image sync] restarting in 5s...'; sleep 5; done" Enter

sleep 2

# MAVLink GPS node — reads Pixhawk, publishes /mavlink/gps, forwards to 915MHz radio
# Radio forwarding starts automatically when /dev/ttyUSB0 is plugged in
tmux new-window -t $SESSION -n "MAVLink GPS" bash
tmux send-keys -t $SESSION:"MAVLink GPS" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source camera_ws/install/setup.bash && while true; do python3 /home/catabot-7/mavlink_gps_node.py; echo '[mavlink gps] restarting in 5s...'; sleep 5; done" Enter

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
tmux new-window -t $SESSION -n "Bag Manager" bash
tmux send-keys -t $SESSION:"Bag Manager" "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml && source /opt/ros/jazzy/setup.bash && source /home/catabot-7/camera_ws/install/setup.bash && source /home/catabot-7/ros2_yolo_msg_ws/install/setup.bash && while true; do python3 /home/catabot-7/bag_manager.py; echo '[bag manager] restarting in 5s...'; sleep 5; done" Enter
