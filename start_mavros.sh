#!/bin/bash
# Launch MAVROS with Pixhawk on /dev/ttyACM0 and forward all MAVLink to the
# 915 MHz radio on /dev/ttyUSB0 so Mission Planner sees the full stream.
#
# fcu_url:  Pixhawk over USB
# gcs_url:  Telemetry radio (Ground Control Station)
#
# If the radio isn't plugged in, we still want MAVROS running, so we
# detect /dev/ttyUSB0 and only set gcs_url when present.

export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash

FCU_URL="/dev/ttyACM0:115200"

# Wait for Pixhawk
while [ ! -e /dev/ttyACM0 ]; do
    echo "[mavros] waiting for /dev/ttyACM0..."
    sleep 2
done

if [ -e /dev/ttyUSB0 ]; then
    GCS_URL="/dev/ttyUSB0:57600"
    echo "[mavros] launching with radio forwarding to $GCS_URL"
    exec ros2 launch mavros apm.launch \
        fcu_url:="$FCU_URL" \
        gcs_url:="$GCS_URL"
else
    echo "[mavros] launching without radio (no /dev/ttyUSB0)"
    exec ros2 launch mavros apm.launch \
        fcu_url:="$FCU_URL"
fi
