# ROS 2 Autonomy Assignment

Three-module ROS 2 Jazzy assignment covering EKF localization, vision-based
velocity control, and Nav2 configuration/waypoint execution.

## Environment

- Ubuntu 24.04.5 LTS, ROS 2 Jazzy
- `robot_localization` 3.8.4
- `navigation2` / `nav2_smac_planner` / `nav2_regulated_pure_pursuit_controller`
  / `nav2_simple_commander` 1.3.14
- OpenCV 4.6.0, Python 3.12.3

The original, unmodified assignment files are kept in `original/`.

## Repository layout

```
module_a_localization/
  config/ekf_buggy.yaml          original broken EKF config
  config/ekf_fixed.yaml          fixed EKF config
  launch/localization.launch.py  mock sensors + imu_link TF + EKF
  rviz/localization.rviz         TF and odometry visualization
  mock_sensors.py                provided 20 Hz wheel odom + IMU simulator
module_b_vision_control/
  vision_control.py              complete vision controller
  sample_path.mp4                15 s, 640x480, 30 fps test clip
module_c_nav2/
  config/nav2_params.yaml        RPP + Smac Hybrid + footprint
  nav2_commander_task.py         3-waypoint mission + /pause_nav abort
  mock_nav2_server.py            provided mock server (async sleep fixed)
  rviz/footprint.rviz            footprint, pose, waypoint visualization
scripts/run_logged.sh            raw-output capture helper
evidence/                        before/after logs, topic dumps, screenshots
```

## Module A: EKF localization

### Run

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch module_a_localization/launch/localization.launch.py
```

The launch starts `mock_sensors.py`, a static `base_link -> imu_link`
transform, and `ekf_node` with `config/ekf_fixed.yaml`. In other terminals:

```bash
ros2 topic hz /odometry/filtered
ros2 run tf2_tools view_frames
rviz2 -d module_a_localization/rviz/localization.rviz
```

### Root causes found

1. `sensor_timeout: 0.01` was shorter than the 50 ms sensor period. The filter
   kept timing out and produced 30 Hz output with large position jumps.
2. `/wheel/odom` contains an invalid all-zero orientation quaternion. Fusing
   odometry yaw therefore pinned the heading at zero.
3. The TF tree had no `imu_link`, so IMU yaw-rate data could not be transformed
   into the filter frame. The measured yaw rate was about 0.11 rad/s instead of
   0.2 rad/s.

### Fix

`config/ekf_fixed.yaml` uses:

- `frequency: 20.0`, `sensor_timeout: 0.1`
- `two_d_mode: true`, `publish_tf: true`, `print_diagnostics: true`
- fuse wheel pose `x`, `y` only (not odom yaw)
- fuse IMU `vyaw` only (not orientation)
- no twist or acceleration fusion, to avoid zero-covariance inputs

The launch file adds the missing `base_link -> imu_link` static transform.

### Before/after (10 s captures)

| Metric | Before | After |
|---|---|---|
| `/odometry/filtered` rate | 30 Hz | 20 Hz |
| Position jitter RMS 2nd diff x | 0.033845 | 0.000162 |
| Position jitter RMS 2nd diff y | 0.012161 | 0.000143 |
| Yaw change over 10 s | -0.001161 rad (stuck) | 1.999997 rad |
| Mean yaw rate | noisy (heading stuck) | 0.200000 rad/s |
| TF tree | missing `imu_link` | complete |
| Diagnostics | not reported | all OK |

Evidence (listed before file first, then the matching after file):

- `/odometry/filtered` rate: `evidence/A_01_before_hz.txt`,
  `evidence/A_02_after_hz.txt`
- IMU / yaw rate: `evidence/A_03_before_imu.txt`, `evidence/A_04_after_imu.txt`
- Position jitter: `evidence/A_05_before_jitter.txt`,
  `evidence/A_06_after_jitter.txt`
- Position estimate: `evidence/A_07_before_position.txt`,
  `evidence/A_08_after_position.txt`
- TF tree: `evidence/A_09_before_view_frames.txt`,
  `evidence/A_10_after_view_frames.txt`
- Wheel odometry: `evidence/A_11_before_wheel_odom.txt`,
  `evidence/A_12_after_wheel_odom.txt`
- Diagnostics (after only): `evidence/A_15_after_diagnostics.txt`
- Launch output (after only): `evidence/A_16_after_launch.txt`
- Broken EKF run (before only): `evidence/A_13_before_ekf.txt`
- Sensor output (before only): `evidence/A_14_before_sensors.txt`
- RViz screenshot: `evidence/A_17_localization_rviz.png`

The expected console warnings from the broken config do not appear in this
Jazzy build. `robot_localization` 3.8.4 has the zero-covariance warning path
disabled by an upstream indexing bug, and missing-TF warnings are commented out
in `ros_filter_utilities.cpp`. The diagnosis therefore uses quantitative
jitter, yaw, TF-tree, and diagnostic evidence instead of relying on warnings.
See `DEBUG_LOG.md` for the full investigation.

## Module B: vision control

### Run

```bash
source /opt/ros/jazzy/setup.bash
cd module_b_vision_control
python3 vision_control.py
```

In another terminal:

```bash
ros2 topic echo /cmd_vel
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
```

The node falls back to resolving `sample_path.mp4` relative to its own
directory, so it works from the repository root or the module directory.
Parameters can be overridden with `--ros-args -p name:=value`.

### Control design

- Green target mask: HSV `[35, 60, 60]` to `[85, 255, 255]`.
- Normalized horizontal error: `(cx - w/2) / (w/2)`.
- Steering: `angular.z = -steering_gain * error`, so a target to the right
  (`cx > w/2`) produces a negative yaw rate.
- Deadband: `|error| < 0.05` forces `angular.z` to exactly `0.0`.
- Low-pass smoothing: `alpha = 0.3` on linear and angular commands.
- Turn slowdown: `linear.x = max_linear * max(1 - 0.7*|error|, 0.3)`.
- Clamps: `linear.x` in `[0, 0.5]`; `angular.z` in
  `[-0.4167, 0.4167]`, where `0.4167 = min(0.8, 0.5/1.2)` respects the
  vehicle's 1.2 m minimum turning radius.
- Manual override: a `True` message publishes an explicit zero `Twist`
  immediately; autonomy stays disabled until a `False` message.
- Watchdog: a separate 20 Hz timer publishes an explicit zero `Twist` if no
  frame has been processed for 0.3 s (requirement is 0.5 s).
- Video end: publishes an explicit zero `Twist` and cancels the frame timer.
- Threading: `MultiThreadedExecutor` with separate mutually exclusive callback
  groups for frames, override, and watchdog, plus a lock for shared state.

### Verification

| Test | Result |
|---|---|
| Max linear command | 0.500000 m/s |
| Max angular command | 0.416667 rad/s |
| Center intervals | 100% exact zero angular |
| Right turn | negative angular |
| Left turn | positive angular |
| Turn slowdown | 0.2746 m/s right turn vs 0.4995 m/s center |
| Video end zero | within 0.03 s |
| Manual override zero | 0.0016 s after `True` |
| Override disabled | 0.0615 s after `False` |
| Watchdog zero | 0.3332 s after frames stopped |

Evidence: `evidence/B_video_*`, `evidence/B_manual_override*`,
`evidence/B_watchdog*`.

## Module C: Nav2 configuration and waypoint mission

### Run

Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
cd module_c_nav2
python3 mock_nav2_server.py --ros-args \
  -p params_file:="$PWD/config/nav2_params.yaml"
```

Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
cd module_c_nav2
python3 nav2_commander_task.py
```

Pause/abort from another terminal:

```bash
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
```

Footprint visualization:

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --frame-id map --child-frame-id base_link
rviz2 -d module_c_nav2/rviz/footprint.rviz
```

The static transform is only for the mock visualization; the mock server does
not publish TF.

### Configuration

- Controller: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`
  with `use_rotate_to_heading: false` (no rotate-in-place),
  `allow_reversing: false`, `desired_linear_vel: 0.5`, and
  `regulated_linear_scaling_min_radius: 1.2`.
- Planner: `nav2_smac_planner::SmacPlannerHybrid` with
  `minimum_turning_radius: 1.2`, `allow_unknown: false`,
  `motion_model_for_search: "DUBIN"`.
- Footprint replaces `robot_radius`:
  `"[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]"`.
  Assumption: origin at the rectangle center, x forward, y left, so the
  footprint is 0.8 m long by 0.6 m wide.
- The same footprint is set in the local and global costmap sections.

### Commander behavior

- Sends three waypoints: `(1.0, 0.0)`, `(2.0, 1.0)`, `(3.0, 0.0)`.
- Does not call `waitUntilNav2Active()`.
- Subscribes to `/pause_nav`. On `True`, the callback logs a warning and sets a
  flag; the main loop calls `cancelTask()` on the main thread. This avoids
  nested executor spinning inside a subscription callback.
- Reports `TaskResult.SUCCEEDED`, `CANCELED`, or `FAILED`.

### Mock server bug fix

The provided `execute_callback` is `async` but used blocking `time.sleep(0.1)`,
which prevented cancel requests from being processed. The first attempted fix,
`await asyncio.sleep(0.1)`, fails under rclpy's executor with
`RuntimeError: no running event loop`, because rclpy steps coroutines manually
and does not run an asyncio loop. The final fix awaits an `rclpy.task.Future`
completed by a one-shot timer, which yields to the executor without blocking.

### Verification

| Test | Result |
|---|---|
| Active planner | `nav2_smac_planner::SmacPlannerHybrid` |
| Active controller | `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` |
| Active footprint | `[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]` |
| Success path | 3 waypoints accepted and reached |
| Pause abort | cancel requested 0.10 s after `/pause_nav`; final canceled 0.15 s after `/pause_nav`; no waypoints reached |

Evidence: `evidence/C_server_success.log`, `evidence/C_commander_success.log`,
`evidence/C_footprint_topic.txt`, `evidence/C_pose_topic.txt`,
`evidence/C_markers_topic.txt`, `evidence/C_footprint_rviz.png`,
`evidence/C_server_pause.log`, `evidence/C_commander_pause.log`,
`evidence/C_pause_publish.log`.

## Assumptions and limitations

- All results are from the provided mocks; no physical robot or real Nav2 stack
  was run. Module C parameters were checked against the installed Jazzy plugin
  parameter declarations and against the mock server's plugin/footprint checks.
- The wheel odometry orientation is invalid (zero quaternion) and is not fused.
- The filtered twist has a small spurious `linear.y` value because the state
  estimate is not constrained in that direction. Module C does not consume that
  twist; the controller commands are generated by Nav2.
- The Module B HSV thresholds and gains are tuned for `sample_path.mp4`.
- The Module A RViz screenshot uses the real TF tree from the launch file. The
  Module C RViz screenshot uses a static `map -> base_link` transform because
  the mock server publishes no TF.

## AI use

AI assistance was used. Mistakes, failed hypotheses, and the fixes are recorded
in `DEBUG_LOG.md`, including the `pkill -f` self-match incident, the incorrect
`asyncio.sleep` fix, the `sensor_timeout` regression, the invalid odom-yaw
fusion, and the watchdog timing margin.
