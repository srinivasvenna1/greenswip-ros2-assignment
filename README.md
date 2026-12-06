# ROS 2 Autonomy Assignment

Three ROS 2 Jazzy modules: EKF localization, vision-based velocity control, and
Nav2 configuration with waypoint execution. The unmodified starter files are
kept in `original/`; all finished code is in the three `module_*` folders and all
raw evidence is in `evidence/`.

## Environment

- Ubuntu 24.04.5 LTS, ROS 2 Jazzy
- `robot_localization` 3.8.4
- `navigation2`, `nav2_smac_planner`,
  `nav2_regulated_pure_pursuit_controller`, `nav2_simple_commander` 1.3.14
- OpenCV 4.6.0, Python 3.12.3

## Repository layout

```
ros2_assignment/
├── README.md
├── DEBUG_LOG.md                        Debug & Prompt Log + verification
├── VIDEO_DEMONSTRATION.txt             recording script for the 2-3 min demo
├── original/                           unmodified starter files
├── module_a_localization/
│   ├── config/
│   │   ├── ekf_buggy.yaml              original broken EKF config
│   │   └── ekf_fixed.yaml              fixed EKF config
│   ├── launch/
│   │   └── localization.launch.py      mock sensors + imu_link TF + EKF
│   ├── rviz/
│   │   └── localization.rviz           TF and odometry visualization
│   └── mock_sensors.py                 provided 20 Hz odom + IMU simulator
├── module_b_vision_control/
│   ├── vision_control.py               complete vision controller
│   └── sample_path.mp4                 15 s, 640x480, 30 fps test clip
├── module_c_nav2/
│   ├── config/
│   │   └── nav2_params.yaml            RPP + Smac Hybrid + footprint
│   ├── nav2_commander_task.py          3-waypoint mission + /pause_nav
│   ├── mock_nav2_server.py             provided mock server (async fixed)
│   └── rviz/
│       └── footprint.rviz              footprint, pose, waypoint view
├── scripts/
│   ├── run_logged.sh                   raw-output capture helper
│   ├── live_plot_cmd_vel.py            live /cmd_vel graph while running
│   └── plot_cmd_vel_evidence.py        replot the recorded Module B logs
└── evidence/
    ├── A_01_before_hz.txt ... A_18_after_tf_extra.pdf   Module A raw logs
    ├── A_09_before_view_frames.png / A_10_after_view_frames.png  TF trees
    ├── A_17_localization_rviz.png      Module A RViz2 screenshot
    ├── B_live_video_cmd_vel.png        Module B live recorded graph
    ├── B_live_manual_override.png      Module B live override graph
    ├── B_*.txt / B_*.log               Module B raw logs
    ├── C_*.log / C_*.txt               Module C raw logs
    └── C_footprint_rviz.png            Module C RViz2 screenshot
```

---

## Module A - EKF localization

### Problem and root causes

1. `frequency: 30.0` forced a 30 Hz output from 20 Hz sensors, and
   `sensor_timeout: 0.01` was below the 50 ms sensor period, which is unsafe
   for this update rate. The output showed position jumps (max step 0.0375 m)
   instead of the smooth 0.0201 m step at 20 Hz.
2. `/wheel/odom` contains an invalid all-zero orientation quaternion, so fusing
   odometry yaw pinned the heading at zero (yaw change -0.001161 rad over 10 s).
3. The TF tree had no `imu_link`, so `/imu/data` (`vyaw = 0.2 rad/s`) could not
   be transformed into the filter frame. After adding the static transform the
   filter turned at 0.200000 rad/s.

### Fix

`config/ekf_fixed.yaml` uses `frequency: 20.0`, `sensor_timeout: 0.1`,
`print_diagnostics: true`, fuses wheel pose `x, y` only and IMU `vyaw` only,
and fuses no twist/acceleration fields. The launch file adds the missing static
`base_link -> imu_link` transform.

### Run

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch module_a_localization/launch/localization.launch.py
```

In other terminals:

```bash
ros2 topic hz /odometry/filtered
ros2 run tf2_tools view_frames
rviz2 -d module_a_localization/rviz/localization.rviz
```

### Result

| Metric | Before | After |
|---|---|---|
| `/odometry/filtered` rate | 30 Hz | 20 Hz |
| Position jitter RMS 2nd diff x | 0.033845 | 0.000162 |
| Position jitter RMS 2nd diff y | 0.012161 | 0.000143 |
| Yaw change over 10 s | -0.001161 rad (stuck) | 1.999997 rad |
| Mean yaw rate | -0.412 +/- 0.729 rad/s (heading stuck) | 0.200000 rad/s |
| TF tree | missing `imu_link` | complete |
| Diagnostics | not reported | all OK |

### Evidence

Localization and TF moving smoothly in RViz2:

![Module A localization in RViz2](evidence/A_17_localization_rviz.png)

TF tree before and after the fix:

| Before (no `imu_link`) | After (complete tree) |
|---|---|
| ![TF tree before](evidence/A_09_before_view_frames.png) | ![TF tree after](evidence/A_10_after_view_frames.png) |

Raw files: `A_01_before_hz.txt` -> `A_02_after_hz.txt`,
`A_03_before_imu.txt` -> `A_04_after_imu.txt`,
`A_05_before_jitter.txt` -> `A_06_after_jitter.txt`,
`A_07_before_position.txt` -> `A_08_after_position.txt`,
`A_09_before_view_frames.txt` -> `A_10_after_view_frames.txt`,
`A_11_before_wheel_odom.txt` -> `A_12_after_wheel_odom.txt`,
plus `A_13_before_ekf.txt`, `A_14_before_sensors.txt`,
`A_15_after_diagnostics.txt`, `A_16_after_launch.txt`,
`A_18_after_tf_extra.pdf`.

> The usual zero-covariance/TF warnings do not appear in this Jazzy build, even
> with `print_diagnostics: true`, so there is no warning string to quote.
> `A_13`/`A_14` are the capture notes for those before-fix terminal runs; the
> diagnosis uses quantitative jitter, yaw, TF-tree, and diagnostic evidence.

---

## Module B - vision control

Completed file: `vision_control.py` (the provided `vision_control_starter.py`).

### Design

- Green HSV mask `[35, 60, 60]` to `[85, 255, 255]`; normalized error
  `(cx - w/2) / (w/2)`.
- Steering `angular.z = -steering_gain * error` (right target -> negative yaw).
- Deadband `|error| < 0.05` -> exactly `0.0` angular.
- Low-pass smoothing `alpha = 0.3`; turn slowdown with a minimum speed ratio.
- Clamps: `linear.x` in `[0, 0.5]`; `angular.z` in `[-0.4167, 0.4167]`, where
  `0.4167 = min(0.8, 0.5/1.2)` keeps the full-speed arc within the 1.2 m
  minimum turning radius. The base Ackermann controller clips steering at
  lower speeds, where the same yaw request implies a tighter arc.
- `/manual_override True` publishes an explicit zero immediately and disables
  autonomy until `False`.
- A separate 20 Hz watchdog publishes zero if no frame is processed for 0.3 s
  (requirement 0.5 s); video end also publishes zero and stops the frame timer.
- `MultiThreadedExecutor` with separate callback groups and a state lock.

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

### Result

| Test | Result |
|---|---|
| Max linear command | 0.500000 m/s |
| Max angular command | 0.416667 rad/s |
| Center intervals | 100% exact zero angular |
| Right / left turn | negative / positive angular |
| Turn slowdown | 0.2746 m/s turning vs 0.4995 m/s centered |
| Video end zero | within 0.03 s |
| Manual override zero | 0.0016 s after `True` |
| Override disabled | 0.0615 s after `False` |
| Watchdog zero | 0.3332 s after frames stopped |

### Evidence

Live-recorded `/cmd_vel` while the node tracks `sample_path.mp4` (the command
reaches the 0.5 m/s and 0.4167 rad/s limits, then falls to zero at video end):

![Module B live cmd_vel](evidence/B_live_video_cmd_vel.png)

Live-recorded manual override: after `/manual_override True` (red line) the
command is exactly zero until `False` (green line):

![Module B live manual override](evidence/B_live_manual_override.png)

Raw files: `B_live_video_cmd_vel.png`/`.txt`,
`B_live_manual_override.png`/`.txt`, `B_video_cmd_vel.txt`,
`B_video_analysis.txt`, `B_video_target_timeline.txt`, `B_video_run.log`,
`B_manual_override.txt`, `B_manual_override_analysis.txt`,
`B_manual_override_run.log`, `B_watchdog_test.txt`, `B_watchdog_analysis.txt`.

### How these graphs were recorded

With `vision_control.py` running in another terminal, the live recorder was run
headless. For the tracking graph:

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/live_plot_cmd_vel.py --no-show --duration 17 \
  --out evidence/B_live_video_cmd_vel.png
```

For the override graph, the same recorder was run while publishing an override:

```bash
python3 scripts/live_plot_cmd_vel.py --no-show --duration 12 \
  --out evidence/B_live_manual_override.png
# in another terminal, during the recording:
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
# ~5 s later:
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
```

Drop `--no-show` to watch the graph update in real time; it draws a vertical
line at each `/manual_override` event (red = ON, green = OFF) and saves the PNG
plus a matching `.txt` CSV. The older log-derived plots can be rebuilt with
`python3 scripts/plot_cmd_vel_evidence.py`.

---

## Module C - Nav2 configuration and waypoint mission

Completed config: `config/nav2_params.yaml` (the provided
`nav2_params_snippet.yaml`).

### Configuration

- Controller `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`
  with `use_rotate_to_heading: false`, `allow_reversing: false`,
  `desired_linear_vel: 0.5`, `regulated_linear_scaling_min_radius: 1.2`.
- Planner `nav2_smac_planner::SmacPlannerHybrid` with
  `minimum_turning_radius: 1.2`, `allow_unknown: false`,
  `motion_model_for_search: "DUBIN"`.
- Footprint replaces `robot_radius`:
  `"[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]"`, i.e. 0.8 m long by
  0.6 m wide (origin at center, x forward, y left), in both local and global
  costmaps.

### Commander behavior

- Sends three waypoints: `(1.0, 0.0)`, `(2.0, 1.0)`, `(3.0, 0.0)`.
- Does not call `waitUntilNav2Active()`.
- `/pause_nav True` sets a flag; the main thread calls `cancelTask()` so the
  executor is never nested inside a subscription callback.
- Reports `TaskResult.SUCCEEDED`, `CANCELED`, or `FAILED`.

### Mock server fix

The provided `execute_callback` is `async` but used blocking `time.sleep(0.1)`,
which delayed cancel requests. `await asyncio.sleep(0.1)` fails under rclpy with
`RuntimeError: no running event loop`. The final fix awaits an `rclpy.task.Future`
completed by a one-shot timer, which yields to the executor without blocking.

### Run

Start the visualizer before the commander: the mock mission lasts about 7.5 s.

Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
cd module_c_nav2
python3 mock_nav2_server.py --ros-args \
  -p params_file:="$PWD/config/nav2_params.yaml"
```

Terminal 2 (from the repository root) - static frame for RViz2:

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --frame-id map --child-frame-id base_link
```

Terminal 3 (from the repository root) - footprint and waypoints:

```bash
rviz2 -d module_c_nav2/rviz/footprint.rviz
```

Terminal 4 (after RViz2 is ready) - mission:

```bash
source /opt/ros/jazzy/setup.bash
cd module_c_nav2
python3 nav2_commander_task.py
```

Pause/abort from another terminal:

```bash
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
```

### Result

| Test | Result |
|---|---|
| Active planner | `nav2_smac_planner::SmacPlannerHybrid` |
| Active controller | `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` |
| Active footprint | `[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]` |
| Success path | 3 waypoints accepted and reached |
| Pause abort | cancel requested 0.10 s after `/pause_nav`; final canceled 0.15 s after; no waypoints reached |

### Evidence

Rectangular footprint moving toward the waypoints in RViz2:

![Module C footprint in RViz2](evidence/C_footprint_rviz.png)

Raw files: `C_server_success.log`, `C_commander_success.log`,
`C_footprint_topic.txt`, `C_pose_topic.txt`, `C_markers_topic.txt`,
`C_server_pause.log`, `C_commander_pause.log`, `C_pause_publish.log`.

---

## Assumptions and limitations

- All results use the provided mocks; no physical robot or real Nav2 stack was
  run. Module C parameters were checked against the installed Jazzy plugin
  parameter declarations and the mock server's plugin/footprint checks.
- Wheel odometry orientation is invalid (zero quaternion) and is not fused.
- The filtered twist has a small spurious `linear.y`; Module C does not consume
  it.
- Module B HSV thresholds and gains are tuned for `sample_path.mp4`.
- The Module C RViz screenshot uses a static `map -> base_link` transform
  because the mock server publishes no TF.

## AI use

AI assistance was used. Tools, initial prompts, specific AI mistakes, and the
verification method are in [`DEBUG_LOG.md`](DEBUG_LOG.md). The unedited 2-3
minute demo script is in [`VIDEO_DEMONSTRATION.txt`](VIDEO_DEMONSTRATION.txt).
