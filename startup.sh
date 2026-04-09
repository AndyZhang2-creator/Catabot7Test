#!/bin/bash

SESSION="camera_session"

# Start tmux session
tmux new-session -d -s $SESSION

# === Window 1: Right Camera Node ===
tmux send-keys -t $SESSION 'source ~/camera_ws/install/setup.bash' C-m
tmux send-keys -t $SESSION 'ros2 run camera_ros camera_node --ros-args --param camera:=0 -r __ns:=/right --param frame_id:=narrow_stereo/right' C-m



# === Window 2: Left Camera Node ===
tmux new-window -t $SESSION
tmux send-keys -t $SESSION 'source ~/camera_ws/install/setup.bash' C-m
tmux send-keys -t $SESSION 'ros2 run camera_ros camera_node --ros-args --param camera:=1 -r __ns:=/left --param frame_id:=narrow_stereo/left' C-m

echo "Waiting for /left/camera/image_raw topic..."
until source ~/camera_ws/install/setup.bash && ros2 topic list | grep -q "/left/camera/image_raw"; do
    sleep 1
done
echo "/left/camera/image_raw is up!"

# === Window 3: Disparity Node ===
tmux new-window -t $SESSION
tmux send-keys -t $SESSION 'source ~/camera_ws/install/setup.bash' C-m
tmux send-keys -t $SESSION 'ros2 run stereo_image_proc disparity_node --ros-args -r /left/image_rect:=/left/camera/image_raw -r /right/image_rect:=/right/camera/image_raw -r /left/camera_info:=/left/camera/camera_info -r  /right/camera_info:=/right/camera/camera_info -p approximate_sync:=true -p approximate_sync_tolerance_second:=0.3' C-m

echo "Waiting for /disparity topic..."
until source ~/camera_ws/install/setup.bash && ros2 topic list | grep -q "/disparity"; do
    sleep 1
done
echo "/disparity is up!"

# === Window 4: RQT Reconfigure ===
#tmux new-window -t $SESSION
#tmux send-keys -t $SESSION 'source ~/camera_ws/install/setup.bash' C-m
#tmux send-keys -t $SESSION 'ros2 run rqt_reconfigure rqt_reconfigure' C-m

# === Window 5: YOLO Pipeline ===
tmux new-window -t $SESSION
tmux send-keys -t $SESSION 'source ~/camera_ws/install/setup.bash' C-m
tmux send-keys -t $SESSION 'source ~/yolo_msg/install/setup.bash' C-m
tmux send-keys -t $SESSION 'ros2 daemon start' C-m
tmux send-keys -t $SESSION 'docker run -it --rm --network host yolo_ros' C-m
tmux send-keys -t $SESSION 'sudo apt install -y ros-humble-rmw-cyclonedds-cpp' C-m
tmux send-keys -t $SESSION 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' C-m
tmux send-keys -t $SESSION 'ros2 launch yolo_bringup yolo.launch.py input_image_topic:=/left/camera/image_raw device:=cpu imgsz_height:=600 imgsz_width:=800 use_debug:=True model:=yolov8n.pt' C-m

echo "Waiting for /yolo/detections topic..."
until source ~/camera_ws/install/setup.bash && ros2 topic list | grep -q "/yolo/detections"; do
    sleep 1
done
echo "YOLO is up!"

# === Window 6: Python Subscriber ===
tmux new-window -t $SESSION
tmux send-keys -t $SESSION 'source ~/camera_ws/install/setup.bash' C-m
tmux send-keys -t $SESSION 'python3 image_sub_sync.py' C-m

# Attach to tmux session
tmux attach -t $SESSION
