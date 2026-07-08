# ros-gpio-control

Electromagnet control for BCM GPIO 18 on the Raspberry Pi.

`web_gpio_node.py` owns the GPIO line and exposes both manual and ROS 2 control:

- Web UI: `http://<pi-ip>:5000`
- Command topic: `/electromagnet/command` (`std_msgs/msg/Bool`, `true` energizes)
- State topic: `/electromagnet/state` (`std_msgs/msg/Bool`, transient-local)
- Set service: `/electromagnet/set` (`std_srvs/srv/SetBool`)
- Toggle service: `/electromagnet/toggle` (`std_srvs/srv/Trigger`)

`start_ros.sh` runs this node at boot in the tmux window "Electromagnet".
Only one process can claim GPIO 18, so stop that window first if you want to
run it by hand:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
python3 ~/ros-gpio-control/web_gpio_node.py
```

The FASTRTPS profile export matters: without it the node and the `ros2` CLI
end up on different transports and commands never arrive.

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
  -p active_high:=false \
  -p initial_state:=false \
  -p web_port:=5000
```

The relay board is active-low (input LOW energizes the coil), so `active_high`
defaults to `false`: released drives GPIO 18 HIGH, energized drives it LOW. The
node handles the inversion, so `true` on `/electromagnet/command` always means
"magnet on". The startup state defaults to released. GPIO 18 is only a 3.3 V
logic output; drive the coil through a MOSFET or relay with proper flyback
protection.

Note: while no process holds the pin (boot, or the node crashed), GPIO 18 falls
back to its pull-down and reads LOW, which the active-low relay treats as
"energize". To keep the magnet released from power-on, add `gpio=18=op,dh` to
`/boot/firmware/config.txt` (needs sudo + reboot).

## RC transmitter control

`rc_electromagnet_node.py` maps a switch on the RC transmitter to the magnet.
It subscribes to `/mavros/rc/in` and raw MAVLink `RC_CHANNELS` frames from
`/uas1/mavlink_source`, then publishes to `/electromagnet/command` when the
switch flips. The raw fallback is required for Mission Planner joystick output
on this Pixhawk because MAVROS reports `/mavros/rc/in` with an empty channel
array even though the raw MAVLink frame carries channel 7. `start_ros.sh` runs
the node at boot in the tmux window "RC Magnet", watching channel 7.

Channel values above 1700 µs energize, below 1300 µs release, and anything in
between changes nothing. Commands go out only on switch transitions, so the web
UI and ROS services still work between flips. If RC drops out (transmitter off,
receiver unplugged, garbage PWM), the magnet keeps its last state instead of
releasing a payload mid-run.

To find which channel your switch is on, flip it while watching either of:

```bash
ros2 topic echo /mavros/rc/in
python3 ~/ros-gpio-control/rc_electromagnet_node.py --ros-args -p log_channels:=true
```

The node requests `RC_CHANNELS` at 10 Hz through MAVROS on startup. Without that
rate request, Mission Planner button presses can take several seconds to arrive.

Parameters:

```bash
python3 ~/ros-gpio-control/rc_electromagnet_node.py --ros-args \
  -p rc_channel:=7 \
  -p on_threshold:=1700 \
  -p off_threshold:=1300 \
  -p invert:=false \
  -p request_rc_rate_hz:=10.0
```

`rc_channel` is 1-indexed, matching Mission Planner and transmitter labels.
Set `invert:=true` if your switch reads high in the position you want to mean
"released".
