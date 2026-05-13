# ArduRover (Boat) Autonomous Waypoint Guide — catabot-7

Pixhawk 6C + ArduRover (Boat frame) + ROS 2 Jazzy + MAVROS 2.12 + 915 MHz radio.

> Live FCU check was attempted (`/mavros/state`) but MAVROS topics did not appear during research — confirm `connected: true` before relying on any live parameter commands. This guide is based on the official docs: https://ardupilot.org/rover/

---

## 1. Pre-flight checklist (must pass before AUTO)

Use Mission Planner over the 915 MHz radio for calibration; it is far easier than CLI.

- [ ] **Frame**: `FRAME_CLASS = 2` (Boat). Reboot after change.
- [ ] **Accelerometer cal** — 6-orientation. (Mission Planner → Initial Setup → Accel Calibration)
- [ ] **Compass cal** — onboard, away from metal/motors. `COMPASS_LEARN=0` after.
- [ ] **Level horizon** — boat flat on water/level surface.
- [ ] **Radio cal** — all sticks/switches full range. Verify channel mapping.
- [ ] **ESC cal** — throttle endpoints (`RC3_MIN`/`MAX`/`TRIM`).
- [ ] **GPS lock**: HDOP < 1.5 and ≥ **12 sats** before arming for AUTO. Cold start outdoors with clear sky view.
- [ ] **EKF healthy** — Mission Planner HUD must show no red EKF warning. `AHRS_EKF_TYPE = 3` (EKF3).
- [ ] **Failsafes set** (see §2).
- [ ] **Arming check** — try arming in MANUAL on land with props removed.

Ref: https://ardupilot.org/rover/docs/rover-first-drive.html

---

## 2. Key ArduRover parameters for a boat

| Param | Recommended | Notes |
|---|---|---|
| `FRAME_CLASS` | `2` | Boat |
| `WP_RADIUS` | `2.0` m | Distance to consider WP reached. Small boat: 2–3 m. |
| `WP_SPEED` | `1.5` m/s | Cruise speed during AUTO missions. |
| `CRUISE_SPEED` | `1.5` m/s | Target speed used by speed controller. Match WP_SPEED. |
| `CRUISE_THROTTLE` | `40` % | Throttle that produces CRUISE_SPEED. Tune on-water. |
| `SERVO1_FUNCTION` | `26` | GroundSteering |
| `SERVO3_FUNCTION` | `70` | Throttle |
| `MOT_THR_MIN` | `0` | Boats with brushless ESCs |
| `PILOT_STEER_TYPE` | `0` | Default 4-wheel-style; OK for boats with single rudder |
| `FS_THR_ENABLE` | `1` | RC failsafe → HOLD |
| `FS_GCS_ENABLE` | `1` | GCS failsafe (radio drop) |
| `FS_EKF_ACTION` | `1` | Hold on EKF failure |
| `FS_CRASH_CHECK` | `1` | Disable initially while tuning |

Ref: https://ardupilot.org/rover/docs/parameters.html

---

## 3. PID tuning for a boat

ArduRover separates **steering** (rudder/differential thrust) and **throttle** (speed) controllers, plus the **L1 navigation** controller that produces lateral acceleration demands.

### Steering rate controller (innermost loop)

| Param | Start | Adjust if… |
|---|---|---|
| `ATC_STR_RAT_P` | `0.20` | Lazy turns → up. Oscillates → down. |
| `ATC_STR_RAT_I` | `0.20` | Drifts off heading in steady current → up. Slow oscillation → down. |
| `ATC_STR_RAT_D` | `0.00` | Most boats: leave at 0. Add `0.001`–`0.005` only if high-freq overshoot. |
| `ATC_STR_RAT_FF` | `0.20` | Feed-forward — biggest single gain for crisp response. Tune first. |
| `ATC_STR_RAT_FLTT` | `5` Hz | Target filter. |
| `ATC_STR_RAT_FLTE` | `5` Hz | Error filter; lower if noisy mag. |

### Steering angle → rate (outer)

- `ATC_STR_ANG_P = 1.8` — increase for tighter heading hold. Halve if S-shaped path tracking.

### Throttle / speed controller

| Param | Start | Notes |
|---|---|---|
| `ATC_SPEED_P` | `0.20` | Speed loop P. |
| `ATC_SPEED_I` | `0.20` | Removes drag-induced steady error. |
| `ATC_SPEED_D` | `0.00` | Usually 0 on boats. |
| `ATC_SPEED_FF` | `0.10` | Throttle/speed feed-forward. |
| `ATC_ACCEL_MAX` | `1.0` m/s² | Acceleration limit — keep low to avoid wake/heel. |
| `ATC_DECEL_MAX` | `1.0` m/s² | |

### L1 navigation (cross-track follower)

- `NAVL1_PERIOD = 8` s — small boats: 5–10 s. **Lower = tighter tracking but more oscillation.** Start at 8, drop to 6 if it cuts corners.
- `NAVL1_DAMPING = 0.75` — bump to `0.8` if cross-track oscillation persists.

### Autotune

ArduRover supports **AUTOTUNE** for steering:

```
MODE = AUTOTUNE
AUTOTUNE_AXES = 1   # 1=Steering, 2=Speed, 3=both
```

Procedure: arm in open water, switch to AUTOTUNE, drive forward at cruise speed and command full-stick S-turns for ~2 minutes. New gains saved on disarm. Re-test in ACRO/STEERING, then AUTO.

Ref: https://ardupilot.org/rover/docs/rover-tuning-steering-rate.html, https://ardupilot.org/rover/docs/rover-tuning-throttle-and-speed.html

---

## 4. Upload & execute a waypoint mission

### Option A — Mission Planner
1. Connect over 915 MHz, **Flight Plan** tab, drag waypoints on the map.
2. **Write** mission. **Read** back to verify.
3. **Actions** tab → **Set Mode → AUTO** → **Arm**.

### Option B — MAVROS from the Pi

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/catabot-7/fastdds_udp.xml
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash

# Confirm FCU connected
ros2 topic echo /mavros/state --once

# Push a 2-waypoint mission (lat/lon in degrees, alt in meters above home)
ros2 service call /mavros/mission/push mavros_msgs/srv/WaypointPush "{start_index: 0, waypoints: [
  {frame: 3, command: 16, is_current: true,  autocontinue: true, param1: 0, param2: 2.0, param3: 0, param4: 0, x_lat: 42.3601, y_long: -71.0589, z_alt: 0},
  {frame: 3, command: 16, is_current: false, autocontinue: true, param1: 0, param2: 2.0, param3: 0, param4: 0, x_lat: 42.3602, y_long: -71.0590, z_alt: 0}
]}"

# Switch to AUTO (ArduRover mode strings: MANUAL, HOLD, AUTO, GUIDED, LOITER, ACRO, STEERING)
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'AUTO'}"

# Arm
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```

`command: 16` = `MAV_CMD_NAV_WAYPOINT`. `frame: 3` = global rel-alt. `param2` = acceptance radius (m).

---

## 5. First-run procedure (safest path)

1. **Tethered/shore test, MANUAL mode**: arm, gentle throttle forward/reverse, full L/R rudder. Verify ESC direction (reverse with `SERVO3_REVERSED` or motor wire swap if needed).
2. **HOLD mode** mid-water: boat should stop and hold heading. (ArduRover `HOLD` = stop motors; for position-hold-against-current use `LOITER`.)
3. **LOITER mode**: confirms GPS+heading control keeps the boat near a point against wind/current.
4. **AUTO with 2 close WPs (≤ 20 m apart, near shore, ≤ 30 m offshore)**. Watch cross-track in Mission Planner HUD. Have RC override ready — flip to MANUAL with the mode switch if it misbehaves.
5. Iterate tuning (§3) before adding more waypoints or higher `WP_SPEED`.

---

## 6. Boat-specific gotchas

- **Yaw oscillation / S-pattern between WPs** → reduce `ATC_STR_RAT_P` and/or `ATC_STR_RAT_FF`; increase `NAVL1_PERIOD`.
- **Wide, lazy turns / corner cutting** → decrease `NAVL1_PERIOD`, increase `WP_OVERSHOOT` is *not* a thing — instead lower `WP_RADIUS` and raise `ATC_STR_ANG_P`.
- **Velocity overshoot at WP** → lower `ATC_ACCEL_MAX`/`ATC_DECEL_MAX`; verify `CRUISE_THROTTLE` matches actual cruise.
- **Drift in current/wind** → ensure `ATC_STR_RAT_I` and `ATC_SPEED_I` are non-zero; consider `WP_PIVOT_ANGLE` for stop-turn-go behavior on slow boats.
- **Reverse throttle / prop direction** — single-prop boats: set `MOT_THR_MIN = 0`, `SERVO3_REVERSED` as needed. Differential-thrust (twin motor) boats: `FRAME_TYPE = 1` (Skid steering), `SERVO1_FUNCTION = 73` (ThrottleLeft), `SERVO3_FUNCTION = 74` (ThrottleRight).
- **Compass interference from motor current** — recalibrate with motors running (CompassMot) or move compass farther from battery leads.
- **EKF velocity innovation spikes on planing hulls** — set `EK3_VELNE_M_NSE = 0.5` if you see EKF lane-switches.

Refs:
- Boat setup: https://ardupilot.org/rover/docs/boats.html
- Tuning overview: https://ardupilot.org/rover/docs/rover-tuning.html
- Mission commands: https://ardupilot.org/rover/docs/common-mavlink-mission-command-messages-mav_cmd.html

---

## 7. Obstacle avoidance — BendyRuler with vision data

Mission Planner uploads the global waypoint path; **ArduPilot's onboard BendyRuler avoidance dynamically dodges obstacles using stereo-vision data from the Pi.**

### Architecture

```
Mission Planner (laptop)
   │ uploads waypoints over MAVLink
   ▼
Pixhawk in AUTO mode ────────► drives toward next waypoint
   ▲
   │ obstacle data (MAVLink OBSTACLE_DISTANCE)
   │
ArduPilot Object Avoidance ───► deviates around obstacles, resumes course
(BendyRuler algorithm)

   ▲
   │ /mavros/obstacle/send  (sensor_msgs/LaserScan)
   │
obstacle_publisher.py  (new node)
   ▲
   │ /output/vec  [GPS + per-detection: depth, angleX, ObjWidth, ...]
   │
image_sub_sync.py
```

ArduPilot already has a mature avoidance planner. We don't write the avoidance algorithm — we just *feed it obstacles* via MAVLink `OBSTACLE_DISTANCE` and turn the right params on.

### Why BendyRuler (not Dijkstra)

- **BendyRuler:** picks a deflection angle to skirt the nearest obstacle. Fast, reactive, no map needed. Best for sparse-obstacle water and first version.
- **Dijkstra:** builds an occupancy grid + finds globally shortest valid path. Needs more compute and a closed fence boundary. Switch later if obstacles get dense.

### ArduPilot params for BendyRuler + vision input

| Param | Value | Meaning |
|---|---|---|
| `OA_TYPE` | `1` | 1 = BendyRuler, 2 = Dijkstra |
| `OA_BR_LOOKAHEAD` | `5`–`10` m | how far ahead to plan |
| `OA_MARGIN_MAX` | `2` m | min buffer around obstacles |
| `OA_BR_TYPE` | `1` | 1 = horizontal (for boats) |
| `PRX1_TYPE` | `2` | MAVLink obstacle source |
| `PRX1_ORIENT` | `0` | sensor faces forward |
| `AVOID_ENABLE` | `3` | **bitmask** (verified from ArduPilot docs): bit 0 = UseFence, bit 1 = UseProximitySensor, bit 2 = UseBeaconFence. 3 = fence + proximity (correct for catabot). 7 would also enable BeaconFence which we don't have. |
| `AVOID_ANGLE_MAX` | `75` deg | max deflection from path |
| `AVOID_BEHAVE` | `0` | slide (vs stop) |

Set via Mission Planner Full Parameter List OR:
```bash
ros2 service call /mavros/param/set mavros_msgs/srv/ParamSetV2 \
  "{param_id: 'OA_TYPE', value: {type: 2, integer_value: 1}}"
ros2 service call /mavros/param/set mavros_msgs/srv/ParamSetV2 \
  "{param_id: 'PRX1_TYPE', value: {type: 2, integer_value: 2}}"
# ...
```

### `obstacle_publisher.py` (to be written by agent)

- Subscribes to `/output/vec` (Float32MultiArray): GPS at indices 0–6, then per-detection blocks `[depth, angleX, ObjWidth, collide, ObjSide, angleLeft, angleRight]`
- Converts each detection into one or more rays of a `sensor_msgs/LaserScan`
- Publishes to `/mavros/obstacle/send`
- MAVROS forwards as MAVLink `OBSTACLE_DISTANCE`

LaserScan field plan:
- `angle_min = -1.31` rad (-75°), `angle_max = 1.31` rad (+75°)
- `angle_increment = 0.0436` rad (2.5°) → 60 bins
- `range_min = 0.3`, `range_max = 10.0` m (matches `OA_BR_LOOKAHEAD`)
- Default range = `range_max + 1` (= no obstacle)
- For each detection, set the bin nearest `angleX` to `depth`. Optionally fill adjacent bins based on `ObjWidth` / `depth` ratio (so wider objects block more angles).

### Sanity-check before water test

1. Run `obstacle_publisher.py` on bench with bag playback or live cameras pointed at an object
2. `ros2 topic echo /mavros/obstacle/send` shows nonzero LaserScan ranges where the object is
3. `ros2 service call /mavros/param/get mavros_msgs/srv/ParamGet "{param_id: 'OA_TYPE'}"` returns 1
4. In Mission Planner, the obstacle should appear on the map as a proximity blip when within `OA_BR_LOOKAHEAD`
5. Run a short bench mission with the boat held still and verify deflection: Mission Planner HUD will show `OA_DESIRED_HEADING` swing when an obstacle blocks the path

### References

- BendyRuler: https://ardupilot.org/rover/docs/common-oa-bendyruler.html
- Object Avoidance overview: https://ardupilot.org/rover/docs/common-object-avoidance.html
- OBSTACLE_DISTANCE MAVLink message: https://mavlink.io/en/messages/common.html#OBSTACLE_DISTANCE
- MAVROS obstacle plugin: ros-jazzy-mavros-extras `obstacle_distance.cpp`
