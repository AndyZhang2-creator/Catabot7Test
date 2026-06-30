
source camera_ws/install/setup.bash 


ros2 run camera_ros camera_node --ros-args --param camera:=0 -r __ns:=/right --param frame_id:=narrow_stereo/right

echo "Right Camera Up and Working!"
