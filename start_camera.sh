#!/usr/bin/env bash

# Wait a bit so the desktop is fully ready
sleep 5

# Terminal 1 – right camera
gnome-terminal -- bash -lc "source ~/camera_ws/install/setup.bash && ros2 run camera_ros camera_node --ros-args --param camera:=0 -r __ns:=/right --param frame_id:=narrow_stereo/right; exec bash"

# Tiny delay so the windows don't collide
sleep 2

# Terminal 2 – left camera
gnome-terminal -- bash -lc "source ~/camera_ws/install/setup.bash && ros2 run camera_ros camera_node --ros-args --param camera:=1 -r __ns:=/left --param frame_id:=narrow_stereo/left; exec bash"


sleep 3

gnome-terminal -- bash -lc "sudo chmod 777 /dev/ttyACM0 && \ros2 run mavros mavros_node --ros-args --param fcu_url:=/dev/ttyACM0:5760; exec bash"


sleep 2

gnome-terminal -- bash -lc "\
source /opt/ros/jazzy/setup.bash && \
ros2 daemon start && \
docker run -it --rm --network host yolo_ros && \
sudo apt install -y ros-humble-rmw-cyclonedds_cpp && \
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && \
ros2 launch yolo_bringup yolo.launch.py \
    input_image_topic:=/left/camera/image_raw \
    device:=cpu \
    imgsz_height:=600 \
    imgsz_width:=800 \
    use_debug:=True \
    model:=yolov8n.pt; \
exec bash"
