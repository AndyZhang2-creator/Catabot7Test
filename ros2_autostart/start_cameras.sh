#!/bin/bash
source /opt/ros/jazzy/setup.bash
# Optional: source your ROS 2 workspace if needed
# source ~/ros2_ws/install/setup.bash

# Start camera 0 in background (like terminal 1)
ros2 run camera_ros camera_node --ros-args \
  --param camera:=0 \
  --param format:=RGB888 \
  -r __ns:=/right \
  --param frame_id:=narrow_stereo/right &

# Start camera 1 in foreground (like terminal 2)
ros2 run camera_ros camera_node --ros-args \
  --param camera:=1 \
  --param format:=RGB888 \
  -r __ns:=/left \
  --param frame_id:=narrow_stereo/left
