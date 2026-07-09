ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO} AS deps

# Create ros2_ws and copy files
WORKDIR /root/ros2_ws
SHELL ["/bin/bash", "-c"]
COPY . /root/ros2_ws/src

# Install dependencies
RUN apt-get update
RUN apt-get -y --quiet --no-install-recommends install python3 python3-pip
RUN rosdep install --from-paths src --ignore-src -r -y

# Install CPU-only PyTorch first. The default PyPI torch wheels pull CUDA
# runtime packages on aarch64, which bloats this Raspberry Pi image.
RUN if [ "$(lsb_release -rs)" = "24.04" ] || [ "$(lsb_release -rs)" = "24.10" ]; then \
    pip3 install torch==2.12.1+cpu torchvision==0.27.1+cpu --index-url https://download.pytorch.org/whl/cpu --break-system-packages; \
    else \
    pip3 install torch==2.12.1+cpu torchvision==0.27.1+cpu --index-url https://download.pytorch.org/whl/cpu; \
    fi

RUN if [ "$(lsb_release -rs)" = "24.04" ] || [ "$(lsb_release -rs)" = "24.10" ]; then \
    pip3 install -r src/requirements.txt --break-system-packages; \
    else \
    pip3 install -r src/requirements.txt; \
    fi

# Build the ws with colcon
FROM deps AS builder
ARG CMAKE_BUILD_TYPE=Release
RUN source /opt/ros/${ROS_DISTRO}/setup.bash && colcon build

# Source the ROS 2 setup file
RUN echo "source /root/ros2_ws/install/setup.bash" >> ~/.bashrc

# NCNN runtime so ultralytics can load *_ncnn_model exports (faster than
# PyTorch on the Pi's ARM cores). Appended last to keep earlier layers cached.
RUN if [ "$(lsb_release -rs)" = "24.04" ] || [ "$(lsb_release -rs)" = "24.10" ]; then \
    pip3 install ncnn --break-system-packages; \
    else \
    pip3 install ncnn; \
    fi

# Run a default command, e.g., starting a bash shell
CMD ["bash"]
