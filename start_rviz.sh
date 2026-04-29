#!/bin/bash
# Open RViz2 with the catabot layout.
# Must be run inside the VNC desktop (not a headless SSH session).

export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source /home/catabot-7/camera_ws/install/setup.bash
source /home/catabot-7/ros2_yolo_msg_ws/install/setup.bash

exec rviz2 -d /home/catabot-7/catabot.rviz
