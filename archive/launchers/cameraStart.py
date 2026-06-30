import subprocess

cmd1 = 'bash -c "source camera_ws/install/setup.bash && ros2 run camera_ros camera_node --ros-args --param camera:=0 -r __ns:=/right --param frame_id:=narrow_stereo/right"'
cmd2 = 'bash -c "source camera_ws/install/setup.bash && ros2 run camera_ros camera_node --ros-args --param camera:=1 -r __ns:=/left --param frame_id:=narrow_stereo/left"'

proc1 = subprocess.Popen(cmd1, shell=True)
proc2 = subprocess.Popen(cmd2, shell=True)
