#!/bin/bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash

ros2 run image_view image_view --ros-args -r image:=/left/camera/image_raw &
ros2 run image_view image_view --ros-args -r image:=/right/camera/image_raw &
wait
