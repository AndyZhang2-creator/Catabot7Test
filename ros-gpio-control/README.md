# ros-gpio-control

Electromagnet control for BCM GPIO 18 on the Raspberry Pi.

`web_gpio_node.py` owns the GPIO line and exposes both manual and ROS 2 control:

- Web UI: `http://<pi-ip>:5000`
- Command topic: `/electromagnet/command` (`std_msgs/msg/Bool`, `true` energizes)
- State topic: `/electromagnet/state` (`std_msgs/msg/Bool`, transient-local)
- Set service: `/electromagnet/set` (`std_srvs/srv/SetBool`)
- Toggle service: `/electromagnet/toggle` (`std_srvs/srv/Trigger`)

Run manually:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
python3 ~/ros-gpio-control/web_gpio_node.py
```

Robot commands:

```bash
ros2 topic pub --once /electromagnet/command std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /electromagnet/command std_msgs/msg/Bool "{data: false}"
ros2 service call /electromagnet/set std_srvs/srv/SetBool "{data: true}"
ros2 service call /electromagnet/toggle std_srvs/srv/Trigger "{}"
ros2 topic echo /electromagnet/state
```

Useful parameters:

```bash
python3 ~/ros-gpio-control/web_gpio_node.py --ros-args \
  -p gpio_pin:=18 \
  -p active_high:=true \
  -p initial_state:=false \
  -p web_port:=5000
```

The startup state defaults to released/off. GPIO 18 is only a 3.3 V logic output;
drive the electromagnet coil through a MOSFET or relay with proper flyback
protection.
