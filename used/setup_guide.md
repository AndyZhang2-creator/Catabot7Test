# Catabot-7 — Full Setup Guide
## From current state to autonomous mission with obstacle avoidance

This is the complete checklist. Work through it phase-by-phase. **Don't skip phases** — each one assumes the previous worked.

---

## What's already done (don't redo)

✅ Raspberry Pi running ROS 2 Jazzy, all nodes auto-start on boot via `~/start_ros.sh`
✅ Stereo cameras → disparity (~16-20 Hz) → image_sub_sync → `/output/vec`
✅ YOLO running in Docker, publishing `/yolo/detections`
✅ Pixhawk 6C connected to Pi at `/dev/ttyACM0`, MAVROS connected (`/mavros/state.connected = true`)
✅ MAVROS forwards MAVLink to 915 MHz radio at `/dev/ttyUSB0` for Mission Planner
✅ `obstacle_publisher.py` running, publishes `/mavros/obstacle/send` (LaserScan, 60 bins ±75°, 10 Hz)
✅ Bag recording via `ros2 service call /bag/record/start`

## What's left to do

🔲 Phase 1 — Wire the two motors
🔲 Phase 2 — Set ArduPilot frame & servo parameters
🔲 Phase 3 — ESC calibration
🔲 Phase 4 — Mandatory sensor calibrations (accel, compass, RC)
🔲 Phase 5 — Bench direction test (props OFF)
🔲 Phase 6 — Set safety parameters
🔲 Phase 7 — In-water MANUAL test + cruise speed learning
🔲 Phase 8 — PID tuning
🔲 Phase 9 — First AUTO mission (no obstacles)
🔲 Phase 10 — Enable BendyRuler obstacle avoidance
🔲 Phase 11 — Integration test with vision obstacles

---

# Phase 1 — Wire the two motors

## Wiring layout (differential thrust, no rudder)

```
Battery (XT60/XT90)
    │
    ├──> Left ESC ──► Left motor
    │       │
    │       └─ Signal cable ──► Pixhawk MAIN OUT 1
    │
    └──> Right ESC ──► Right motor
            │
            └─ Signal cable ──► Pixhawk MAIN OUT 3

Pixhawk POWER port ← one of:
    (a) ESC's BEC (5V from ESC signal cable)  -- only if BEC capable
    (b) Dedicated 5V UBEC                      -- recommended for boats
```

**⚠️ Only ONE 5V source feeding the Pixhawk.** Multiple BECs fighting causes brownouts.

## Channel mapping (Pixhawk 6C → ESC)

| ESC | Pixhawk pin | ArduPilot output |
|---|---|---|
| Left | MAIN OUT 1 | `SERVO1` |
| Right | MAIN OUT 3 | `SERVO3` |

Note: skip MAIN OUT 2 and 4 (legacy aileron/rudder channels for fixed-wing). Some users wire differently — but `73`/`74` functions on `SERVO1`/`SERVO3` is the canonical pattern.

## Power & ground

- ESC power leads → battery via deans/XT60
- ESC ground → Pixhawk ground (via the 3-pin signal cable)
- Pixhawk POWER port ↔ 5V regulated source

## Verification

- LED on each ESC turns on when battery connected
- Pixhawk LED comes on with USB *OR* battery (test both)
- No magic smoke

🔲 **Done. Move to Phase 2.**

---

# Phase 2 — ArduPilot frame and servo parameters

## Connect to Mission Planner

1. Plug paired 915 MHz radio into laptop USB
2. Mission Planner → top-right: select COM port, baud **57600**, click **Connect**
3. Confirm telemetry stream (HUD shows attitude, battery)

## Set parameters

Mission Planner → **CONFIG** → **Full Parameter List**, search and set each:

### Frame
| Param | Value | Note |
|---|---|---|
| `FRAME_CLASS` | `2` | Boat |
| `FRAME_TYPE` | `1` | Skid steering = differential thrust |

### Servo functions
| Param | Value | Note |
|---|---|---|
| `SERVO1_FUNCTION` | `73` | ThrottleLeft → MAIN 1 |
| `SERVO3_FUNCTION` | `74` | ThrottleRight → MAIN 3 |
| `SERVO2_FUNCTION` | `0` | Disabled |
| `SERVO4_FUNCTION` | `0` | Disabled |

### Servo PWM endpoints (matches typical ESC calibration)
| Param | Value |
|---|---|
| `SERVO1_MIN` | `1100` |
| `SERVO1_TRIM` | `1500` |
| `SERVO1_MAX` | `1900` |
| `SERVO3_MIN` | `1100` |
| `SERVO3_TRIM` | `1500` |
| `SERVO3_MAX` | `1900` |

### Motor / throttle
| Param | Value | Note |
|---|---|---|
| `MOT_PWM_TYPE` | `0` | Normal PWM; set `4` only if your ESC is DShot150 |
| `MOT_PWM_FREQ` | `50` | 50 Hz standard. If DShot, ignore |
| `MOT_THR_MIN` | `0` (forward-only ESC) or `-100` (reversible) | Allow reverse if your ESC supports it |
| `MOT_SLEWRATE` | `100` | Max % change per second; protects driveline |

### Steering behavior
| Param | Value | Note |
|---|---|---|
| `PILOT_STEER_TYPE` | `0` | Default (works for most skid boats) |
| `ARMING_CHECK` | `1` | All checks ON for first flights |

### Click "Write Params"
Then **disconnect, power-cycle the Pixhawk**, reconnect. Parameter changes need a reboot.

## Verification

- After reboot, `ros2 service call /mavros/param/get mavros_msgs/srv/ParamGet "{param_id: 'FRAME_CLASS'}"` returns `2`
- HUD doesn't show "Bad Frame Class" or similar prearm errors

🔲 **Done. Move to Phase 3.**

---

# Phase 3 — ESC calibration

ESCs need to learn the throttle stick endpoints so they know what's "full forward" vs "stopped".

## Method A — Mission Planner (recommended)

Mission Planner → **Initial Setup** → **Optional Hardware** → **ESC Calibration** → click button. Follow prompts. Pixhawk will trigger both ESCs simultaneously.

## Method B — All-at-once manual (faster, but no GUI)

1. Battery DISCONNECTED. Transmitter on.
2. Push throttle stick to **full up** (max). Keep it there.
3. Connect the battery. ESC beeps "max" tone (typically high-pitch beeps).
4. Wait ~2 seconds. Pull throttle stick to **full down**. ESC beeps "min" tone.
5. Disconnect battery. Done.
6. Reconnect battery. Normal startup beeps confirm calibration saved.

## Verification

- Both ESCs play the same startup tones — if one differs, recalibrate it alone
- Arm in MANUAL (briefly), tap throttle stick — both motors twitch identically

🔲 **Done. Move to Phase 4.**

---

# Phase 4 — Mandatory sensor calibrations

Mission Planner → **Initial Setup** → **Mandatory Hardware**

## 4a — Accel Calibration

Click **Accel Calibration** → "Calibrate Accel". The wizard walks you through 6 positions:
1. Level (flat)
2. On left side
3. On right side
4. Nose down
5. Nose up
6. Upside down

Hold each ~2 seconds, click Next. Click "Calibrate Level" at end.

## 4b — Compass Calibration

Click **Compass** → "Onboard Mag Calibration" → "Start".

- Pick up the boat
- Rotate slowly around each axis (yaw, roll, pitch) for ~60 seconds
- Progress bars fill to 100% for each compass
- Click "Accept" when done

> Do this **away from metal, motors, and batteries** (i.e. not on a metal workbench, not over a steel rebar floor, not with the battery plugged in if avoidable). Re-do at the launch site if your indoor location was magnetically noisy.

## 4c — Radio (RC) Calibration

Click **Radio Calibration** → "Calibrate Radio".

- Move every stick and switch to its extremes
- Confirm channel mapping (default: 1=roll, 2=pitch, 3=throttle, 4=yaw, 5=mode switch, 6=aux)
- Click "Click when Done"

## 4d — Flight Modes

Click **Flight Modes**. Configure your RC mode switch positions:

| Switch position | Mode | Use |
|---|---|---|
| 1 (low) | MANUAL | Bench/manual driving |
| 2 (mid) | HOLD | Emergency stop |
| 3 (high) | AUTO | Autonomous mission |

Or pick whatever suits your transmitter — but always have MANUAL on one switch position and HOLD/RTL on another.

## 4e — Optional but recommended: failsafe RC switches

`RCx_OPTION` settings (replace `x` with your aux channel):
| Switch | `RCx_OPTION` | Effect |
|---|---|---|
| Aux 1 | `31` | Motor emergency stop |
| Aux 2 | `153` | Arm/disarm |
| Aux 3 | `95` | Learn Cruise Speed (used in Phase 7) |

## Verification

- Mission Planner HUD shows correct attitude when you tilt the boat
- HUD heading matches a compass when you point it north
- All RC sticks move smoothly 1000-2000 µs

🔲 **Done. Move to Phase 5.**

---

# Phase 5 — Bench direction test (PROPS OFF)

> ⚠️ **REMOVE PROPS.** Run motors freely.

## Test sequence

1. Battery connected, transmitter on, mode switch = MANUAL
2. **Arm**: throttle stick low + rudder stick full right, hold 3 seconds (or use your arming switch). HUD shows "ARMED".
3. **Throttle forward** (left stick up): **both motors spin forward**
   - One motor backwards? Swap any two of its three brushless wires. OR set `SERVO1_REVERSED = 1` (for left) or `SERVO3_REVERSED = 1` (for right)
4. **Steering right** (right stick right): **left motor speeds up, right slows/reverses**
   - Both motors do the same thing? Wiring is wrong — verify left is on MAIN 1 and right is on MAIN 3
   - Reversed (boat would turn left)? Swap which ESC is on which output, OR set both `SERVO1_REVERSED = 1` AND `SERVO3_REVERSED = 1`
5. **Steering left** (right stick left): opposite
6. Disarm
7. **Install propellers**

## Verification from the Pi

In a Pi terminal:
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
ros2 topic echo /mavros/rc/out
```

Watch `channels[0]` (MAIN 1, left motor) and `channels[2]` (MAIN 3, right motor):
- Neutral: both ~1500 µs
- Throttle full forward: both ~1900 µs
- Steering full right: ch0 ~1900, ch2 ~1100 (or close)

🔲 **Done. Move to Phase 6.**

---

# Phase 6 — Safety parameters

Set these BEFORE first water test:

## Geofence
| Param | Value | Note |
|---|---|---|
| `FENCE_ENABLE` | `1` | Master switch |
| `FENCE_TYPE` | `7` | Alt + Circle + Polygon all on |
| `FENCE_RADIUS` | `50` | meters — stay within 50m of home |
| `FENCE_MARGIN` | `2` | meters of buffer |
| `FENCE_ACTION` | `1` | Hold position on breach (for boat) |

## Failsafes
| Param | Value | Note |
|---|---|---|
| `FS_THR_ENABLE` | `1` | If RC lost → HOLD |
| `FS_GCS_ENABLE` | `1` | If telemetry lost → HOLD |
| `FS_EKF_ACTION` | `1` | If EKF unhealthy → HOLD |
| `FS_CRASH_CHECK` | `0` | Disable while tuning — re-enable later |

## Battery failsafe
| Param | Value | Note |
|---|---|---|
| `BATT_MONITOR` | `4` | Analog voltage + current (if you have a power module) |
| `BATT_LOW_VOLT` | `(your low voltage)` | e.g. 10.5V for 3S LiPo |
| `BATT_FS_LOW_ACT` | `2` | RTL on low battery |
| `BATT_CRT_VOLT` | `(critical voltage)` | e.g. 10.0V for 3S |
| `BATT_FS_CRT_ACT` | `1` | Hold position critically |

## Bench-test failsafes

1. Turn off transmitter mid-armed — mode should change to HOLD (motors stop)
2. Disconnect 915 MHz radio from laptop — same
3. Re-arm in MANUAL to confirm normal operation restored

🔲 **Done. Move to Phase 7.**

---

# Phase 7 — First in-water MANUAL test

## Pre-launch checklist

- [ ] Propellers installed
- [ ] All sensor calibrations done (Phase 4)
- [ ] Failsafes verified on bench (Phase 6)
- [ ] Boat has a leash or you're in shallow water
- [ ] GPS fix outdoor (3D fix, ≥ 12 sats, HDOP < 1.5) — Mission Planner HUD shows green
- [ ] EKF green in Mission Planner HUD
- [ ] Transmitter has working kill switch
- [ ] Spotter watching the boat

## Drive in MANUAL

1. Arm in MANUAL on the shore (boat in shallow water)
2. Gentle throttle, observe straight-line behavior
3. Test left/right turns at low speed
4. Test reverse (if your ESCs support it)
5. Drive at ~50% throttle for 30 seconds in a straight line
6. Flip the **"Learn Cruise Speed"** aux switch (assigned in Phase 4e, `RCx_OPTION = 95`)
   - This auto-sets `CRUISE_SPEED` (m/s) and `CRUISE_THROTTLE` (%)
   - Verify in Mission Planner Full Parameter List that those two changed

## If steering misbehaves

| Symptom | Fix |
|---|---|
| Boat veers in one direction at neutral | Trim the steering stick OR adjust `SERVO1_TRIM` / `SERVO3_TRIM` |
| Boat is sluggish to turn | Increase `ACRO_TURN_RATE` (default 90 deg/s) |
| Boat oscillates yaw | Skip ahead to Phase 8 — needs PID tuning |

🔲 **Done. Move to Phase 8.**

---

# Phase 8 — PID tuning

## Option A — `rover-quicktune.lua` (recommended)

1. Download `rover-quicktune.lua` from:
   https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Scripting/applets/rover-quicktune.lua

2. Copy to Pixhawk SD card path `APM/scripts/`. (Pull SD card OR use Mission Planner MAVFTP → Console → "savefile").

3. Set in Mission Planner:
   ```
   SCR_ENABLE = 1
   SCR_HEAP_SIZE = 50000
   ```
   Reboot Pixhawk.

4. Assign an RC switch: `RCx_OPTION = 300` (Scripting1).

5. Boat in open water. Arm in MANUAL.

6. Flip the Scripting1 switch ON.

7. Drive figure-8 patterns at cruise speed for ~2 minutes.

8. Script auto-tunes steering rate and speed PIDs. Flip switch OFF when done.

9. Verify `ATC_STR_RAT_*` and `ATC_SPEED_*` params changed.

## Option B — Manual ACRO tuning

Per `~/used/ardupilot_waypoint_guide.md` §2-3.

Starting values for a sub-meter boat:
- `ATC_STR_RAT_FF = 0.20`, `_P = 0.20`, `_I = 0.20`, `_D = 0.00`
- `ATC_STR_ANG_P = 2.0`
- `ATC_SPEED_FF = 0.25`, `_P = 0.20`, `_I = 0.20`
- `NAVL1_PERIOD = 8.0`

Then iterate per the [Rover tuning docs](https://ardupilot.org/rover/docs/rover-tuning.html).

## Verification

- Boat tracks a straight line in MANUAL without oscillating
- Steering response is crisp, not laggy
- Speed holds at `CRUISE_SPEED` setpoint

🔲 **Done. Move to Phase 9.**

---

# Phase 9 — First AUTO mission (no obstacles)

## Choose a safe location

- Open water with NO obstacles
- Clear sky view (GPS reliability)
- Within 50m of you (geofence)
- Easy to walk to recover the boat if it RTLs

## Plan mission

Mission Planner → **PLAN** tab:
1. Click on map to add waypoints. Start with **2 waypoints**, 10-15 meters apart, forming a back-and-forth.
2. Set parameters per waypoint: command = `NAV_WAYPOINT`, accept radius = `2` m, altitude = 0
3. End with `RTL` (return to launch home)
4. Click **Write** to upload to Pixhawk
5. Click **Read** to verify the mission was written correctly

## Set mission speed (optional)

```
WP_SPEED = 1.0       # m/s (start slow)
WP_RADIUS = 2.0      # m (waypoint accept distance)
TURN_RADIUS = 1.0    # m (turn-around radius)
```

## Execute

1. Boat in water. Arm in MANUAL.
2. Drive a few meters away from shore.
3. **Flip mode switch to AUTO**.
4. Boat starts the mission.
5. Watch the **cross-track error** on Mission Planner HUD — should track waypoint line smoothly.

## Emergency intervention

- **Flip mode switch to HOLD**: motors stop, boat holds heading
- **Flip mode switch to MANUAL**: take direct control
- **RC e-stop aux switch** (`RCx_OPTION = 31`): kills motors immediately
- **Disconnect RC**: failsafe fires, mode changes to HOLD

## Verification from Pi

```bash
ros2 topic echo /mavros/state                  # mode should be AUTO during mission
ros2 topic echo /mavros/mission/waypoints      # confirm waypoints uploaded
ros2 topic echo /mavros/nav_controller_output/output  # cross-track, target bearing
```

🔲 **Done. Move to Phase 10.**

---

# Phase 10 — Enable BendyRuler obstacle avoidance

> ⚠️ **Only after Phase 9 works.** A boat that can't track a mission cleanly can't be expected to avoid obstacles cleanly either.

## Set BendyRuler params

In Mission Planner → Full Parameter List:

| Param | Value | Note |
|---|---|---|
| `OA_TYPE` | `1` | BendyRuler algorithm |
| `OA_BR_TYPE` | `1` | Horizontal (correct for boats) |
| `OA_BR_LOOKAHEAD` | `8.0` | meters to look ahead |
| `OA_MARGIN_MAX` | `2.0` | meters of buffer around obstacles |
| `PRX1_TYPE` | `2` | MAVLink obstacle source (`obstacle_publisher.py` feeds this) |
| `PRX1_ORIENT` | `0` | Sensor faces forward |
| `AVOID_ENABLE` | `3` | Bitmask: fence + proximity (NOT 7 — that enables BeaconFence which we don't have) |
| `AVOID_ANGLE_MAX` | `75.0` | Max deflection in degrees |
| `AVOID_BEHAVE` | `0` | Slide around (vs. 1 = stop) |

**Write Params**, then reboot the Pixhawk.

## Verify on Pi

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash

# Confirm obstacle_publisher running:
ros2 topic hz /mavros/obstacle/send             # should be ~10 Hz
ros2 topic echo /mavros/obstacle/send --once    # eyeball ranges array

# Confirm ArduPilot is receiving:
ros2 service call /mavros/param/get mavros_msgs/srv/ParamGet "{param_id: 'OA_TYPE'}"
# returns integer_value: 1
```

## Bench obstacle test

> ⚠️ **Boat on a stand, props removed, disarmed.**

1. Power up everything.
2. Place a person or large object 2-3 meters in front of the stereo cameras.
3. Watch the LaserScan:
   ```bash
   ros2 topic echo /mavros/obstacle/send --once
   ```
   - Bins near angle `0` (forward) should show range ≈ `2-3 m`
   - Default "no obstacle" range is `11.0 m`
4. Mission Planner should show a proximity blip on the map.

🔲 **Done. Move to Phase 11.**

---

# Phase 11 — Integration test with vision obstacles

## Setup

- Open water with **one known obstacle** (buoy, anchored object, dock corner)
- Mission Planner mission: 2 waypoints that pass **near** the obstacle (not through it)
- Boat starts a few meters away

## Execute

1. Arm in MANUAL, drive into mission start zone
2. Switch to AUTO
3. Boat heads toward first waypoint
4. As it approaches obstacle, BendyRuler should:
   - Detect via `obstacle_publisher.py` → `/mavros/obstacle/send`
   - Compute a deflection
   - Steer around the obstacle
   - Resume course to waypoint after passing

## Watch live

In Mission Planner: **Status** panel shows BendyRuler's path adjustments.

In a Pi terminal:
```bash
ros2 topic echo /mavros/statustext/recv     # autopilot logs (look for "BendyRuler" messages)
ros2 topic hz /mavros/obstacle/send         # confirms vision pipeline is feeding
ros2 topic echo /output/vec                 # confirms detections reaching obstacle_publisher
```

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Boat ignores the obstacle | `OA_TYPE != 1`, `AVOID_ENABLE != 3`, or vision pipeline empty | Check params, check `/output/vec` has detections |
| Boat oscillates around obstacles | `OA_BR_LOOKAHEAD` too small, or `OA_MARGIN_MAX` too small | Increase both 25-50% |
| Boat deflects but never resumes | `OA_BR_LOOKAHEAD` too large, or stuck on phantom obstacle | Decrease lookahead; ensure detections clear when obstacle is behind |
| Detected obstacle far from real one | `obstacle_publisher.py` math wrong | Check `image_sub_sync.py` outputs — re-run math audit |

## Recovery in field

- Flip to HOLD instantly if boat looks unsafe
- Flip to MANUAL and pilot it back if disoriented
- RTL aux switch if you lose visual

🔲 **Done. Robot is autonomous with obstacle avoidance.**

---

# Quick reference — all critical commands

## On the Pi
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash

# System state
tmux attach -t ros2
ros2 topic list
ros2 topic hz /mavros/state
ros2 topic hz /mavros/obstacle/send

# Pixhawk control
ros2 service call /mavros/cmd/arming   mavros_msgs/srv/CommandBool "{value: true}"
ros2 service call /mavros/cmd/arming   mavros_msgs/srv/CommandBool "{value: false}"
ros2 service call /mavros/set_mode     mavros_msgs/srv/SetMode    "{custom_mode: 'AUTO'}"
ros2 service call /mavros/set_mode     mavros_msgs/srv/SetMode    "{custom_mode: 'HOLD'}"
ros2 service call /mavros/set_mode     mavros_msgs/srv/SetMode    "{custom_mode: 'MANUAL'}"
ros2 service call /mavros/set_mode     mavros_msgs/srv/SetMode    "{custom_mode: 'RTL'}"

# Parameter set/get
ros2 service call /mavros/param/set mavros_msgs/srv/ParamSetV2 \
  "{param_id: 'OA_TYPE', value: {type: 2, integer_value: 1}}"
ros2 service call /mavros/param/get mavros_msgs/srv/ParamGet \
  "{param_id: 'OA_TYPE'}"

# Mission upload (via MAVROS — Mission Planner is easier)
ros2 service call /mavros/mission/clear mavros_msgs/srv/WaypointClear "{}"
# See ~/used/ardupilot_waypoint_guide.md §4 Option B for full WaypointPush syntax

# Bag recording
ros2 service call /bag/record/start std_srvs/srv/Trigger
ros2 service call /bag/record/stop  std_srvs/srv/Trigger
ros2 topic echo /bag/status
```

## On the laptop
- Mission Planner over 915 MHz: COM port, baud 57600
- Full Parameter List for every param change
- Plan tab for waypoint missions
- Flight Data tab for live telemetry

---

# References

- ArduPilot Rover docs: https://ardupilot.org/rover/
- Boat configuration: https://ardupilot.org/rover/docs/boats.html
- Tuning: https://ardupilot.org/rover/docs/rover-tuning.html
- BendyRuler avoidance: https://ardupilot.org/rover/docs/common-oa-bendyruler.html
- Project-specific: `~/used/ardupilot_waypoint_guide.md` (deeper detail on each ArduPilot parameter)
- System architecture: `~/CLAUDE.md`
