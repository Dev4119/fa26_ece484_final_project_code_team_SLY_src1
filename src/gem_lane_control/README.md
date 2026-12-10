# gem_lane_control

Lane-following stack for the GEM E2. Uses a CNN lane detector by default, with traditional CV white-line detection available as an optional fallback. Does not modify `basic_launch`, PACMod drivers, or `gem_gnss_control`.

## Nodes

| Node | Role |
|------|------|
| `lane_perception` | Runs the CNN lane mask model and BEV lane fit |
| `cv_lane_perception` | Optional white-line fallback detector |
| `pacmod_lane_controller` | Translates heading → PACMod vehicle commands |

## Bringup

```bash
# Terminal 1 — sensors
source ~/gem_ws_robotaxi/install/setup.bash
ros2 launch basic_launch sensor_init.launch.py vehicle_name:=e2

# Terminal 2 — PACMod
source ~/gem_ws_robotaxi/install/setup.bash
ros2 launch pacmod2 pacmod2.launch.xml

# Terminal 3 — lane control
source ~/gem_ws_robotaxi/install/setup.bash
ros2 launch gem_lane_control e2_lane_following.launch.py
```

Tap joystick **LB (button 6)** once to arm, once more to safe-stop (`deadman_latch: true`).

## Key Parameters (`config/e2_lane_following.yaml`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `white_l_min` | 160 | HLS L-channel lower bound for white detection |
| `white_s_max` | 50 | HLS S-channel upper bound for white detection |
| `use_canny` | true | Add Canny edges within white regions |
| `use_pure_pursuit` | true | Pure Pursuit heading (false = atan slope fallback) |
| `lookahead_m` | 1.0 | Pure Pursuit lookahead distance [m] |
| `wheelbase_m` | 1.75 | GEM E2 wheelbase [m] |
| `desired_speed_mps` | 0.5 | Target speed [m/s] |
| `checkpoint_path` | `mp1-sp26-molten_core/.../epoch100.pth` | MP1 CNN lane mask checkpoint |
| `bev_output_width` / `bev_output_height` | 800 / 600 | BEV output size matching MP1 calibration |

## Topics

**Subscribed**
- `/zed/zed_node/rgb/image_rect_color`
- `/pacmod/enabled`, `/pacmod/vehicle_speed_rpt`

**Published**
- `/gem_lane_control/lane_heading` — Pure Pursuit steering angle [rad]
- `/gem_lane_control/lane_valid` — detection validity flag
- `/gem_lane_control/bev_image` — BEV with fitted lane lines (debug)
- `/gem_lane_control/raw_mask` — white-line mask before BEV warp (debug)
- `/gem_lane_control/bev_roi` — camera image with BEV trapezoid overlay (debug)

## BEV Calibration

Source trapezoid corners come from `mp1-sp26-molten_core/src/mp1/data/bev_config.json` for the 800x600 MP1 camera calibration frame. Verify calibration by viewing `/gem_lane_control/bev_roi` — the green trapezoid should frame the road region used for the BEV warp.

## Safety

Safe stop is triggered if any of the following goes stale or invalid: lane detection, vehicle speed, PACMod enable, joystick deadman. Default timeouts: lane 0.4 s, speed 0.5 s.

## Runtime Conflict

Run only one PACMod command source at a time:
- Manual: `ros2 launch basic_launch dbw_joystick.launch.py`
- GNSS waypoint: `ros2 run gem_gnss_control pure_pursuit`
- Lane following: `ros2 launch gem_lane_control e2_lane_following.launch.py`
