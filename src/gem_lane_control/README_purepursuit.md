# GNSS Pure Pursuit

Waypoint-following stack for the GEM E2. Reads a pre-recorded GPS track (CSV), computes Pure Pursuit steering from live Septentrio GNSS/INS, and sends commands through PACMod. No camera required.

## Nodes

| Node | Role |
|------|------|
| `gnss_pure_pursuit` | Loads CSV waypoints, runs Pure Pursuit, publishes front-wheel angle |
| `pacmod_lane_controller` | Translates heading → PACMod vehicle commands (shared with lane-following) |

## Workflow

### 1. Record a track

Drive the route manually with joystick while recording waypoints:

```bash
# Play a rosbag or drive live, then:
ros2 run gem_gnss_control waypoint_recorder \
  --ros-args -p output_file:=/home/tyler/gem_ws_robotaxi/track_e2.csv \
             -p min_distance:=0.5
```

Press **Ctrl+C** when the loop is complete. The recorder logs a `*** LOOP CLOSED ***` message when the vehicle returns within 5 m of the start.

### 2. Trim the CSV (optional)

Delete leading rows until the first point is as close to the last point as possible — this minimises the jump when the loop restarts.

### 3. Bringup

```bash
# Terminal 1 — sensors
ros2 launch basic_launch sensor_init.launch.py vehicle_name:=e2

# Terminal 2 — PACMod
ros2 launch pacmod2 pacmod2.launch.xml

# Terminal 3 — GNSS Pure Pursuit
source ~/gem_ws_robotaxi/install/setup.bash
ros2 launch gem_lane_control e2_gnss_pursuit.launch.py
```

Tap joystick **LB (button 6)** once to arm. Tap again to safe-stop.

### 4. Build

```bash
cd ~/gem_ws_robotaxi
colcon build --packages-select gem_lane_control
source install/setup.bash
```

## Key Parameters (`config/e2_gnss_pursuit.yaml`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `waypoint_file` | `track_e2.csv` | Absolute path to (lon, lat, heading) CSV |
| `lookahead_m` | 3.0 | Pure Pursuit lookahead distance [m] — increase for smoother turns, decrease for tighter tracking |
| `wheelbase_m` | 1.75 | GEM E2 wheelbase [m] |
| `loop` | true | Loop back to start after last waypoint |
| `desired_speed_mps` | 0.5 | Target speed [m/s] |
| `steering_gain` | 1.0 | Keep at 1.0 — Pure Pursuit already outputs correct front-wheel angle |

## Topics

**Subscribed**
- `/navsatfix` — GPS position (NavSatFix)
- `/insnavgeod` — INS heading (Septentrio)
- `/pacmod/enabled`, `/pacmod/vehicle_speed_rpt`

**Published**
- `/gem_lane_control/lane_heading` — Pure Pursuit front-wheel angle [rad]
- `/gem_lane_control/lane_valid` — validity flag

## Safety

Safe stop is triggered if any of the following goes stale or invalid: GPS/INS data, vehicle speed, PACMod enable, joystick deadman.

## Runtime Conflict

Run only one PACMod command source at a time:
- Manual: `ros2 launch basic_launch dbw_joystick.launch.py`
- Lane following: `ros2 launch gem_lane_control e2_lane_following.launch.py`
- GNSS Pure Pursuit: `ros2 launch gem_lane_control e2_gnss_pursuit.launch.py`
