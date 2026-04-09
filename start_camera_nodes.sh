#!/bin/bash

ROS2_SETUP="/opt/ros/jazzy/setup.bash"
WORKSPACE_SETUP="$source camera_ws/install/setup.bash"

CMD1="source $ROS2_SETUP && source $WORKSPACE_SETUP && \
ros2 run camera_ros camera_node --ros-args --param camera:=0 -r __ns:=/right --param frame_id:=narrow_stereo/right; echo 'Right camera exited with code $?' ; read -p 'Press Enter to close...'"

CMD2="source $ROS2_SETUP && source $WORKSPACE_SETUP && \
ros2 run camera_ros camera_node --ros-args --param camera:=1 -r __ns:=/left --param frame_id:=narrow_stereo/left; echo 'Left camera exited with code $?' ; read -p 'Press Enter to close...'"


gnome-terminal -- bash -c "$CMD1" &
gnome-terminal -- bash -c "$CMD2" &




