# Debug & Prompt Log

Short technical log of the AI-assisted workflow for all three modules. Raw
outputs are in `evidence/`; the unmodified starter files are in `original/`.

## 1. Which AI tool(s) did you use?

- **opencode CLI**, model `opencode/deepseek-v4.1-flash-free`.
- Used for diagnosis, implementation, and drafting evidence-capture commands.
- Every suggested command was run on ROS 2 Jazzy and checked against raw topic
  and log output; nothing was accepted on the AI's claim alone.

## 2. What initial prompts did you run?

1. "Analyze this ROS 2 Jazzy assignment repo. `original/` has the unmodified
   files. Diagnose Module A EKF, complete Module B vision control, and finish
   Module C Nav2 config and waypoint commander."
2. "Capture before/after evidence for each module and explain the root causes,
   keeping `original/` unchanged."
3. "Add comments in the code marking what changed from the originals and why."
4. "Reorganize `evidence/` so each before file is followed by its matching
   after file, and prepare the video demonstration notes."
5. "Make the Debug & Prompt Log answer the mandatory questions: tools, initial
   prompts, AI mistakes, and systematic verification."

## 3. What specific technical mistakes or hallucinations did the AI generate?

| AI mistake / hallucination | Why it was wrong | Fix |
|---|---|---|
| `await asyncio.sleep(0.1)` in `mock_nav2_server.py` | rclpy steps coroutines manually with no asyncio loop: `RuntimeError: no running event loop` | Await an `rclpy.task.Future` completed by a one-shot timer |
| `pkill -f robot_localization/ekf_node` | Pattern matched the invoking shell and killed it | Bracket pattern: `pgrep -f '[/]opt/ros/jazzy/lib/robot_localization/ekf_node'` |
| Assumed smaller `sensor_timeout` is better | 0.01 s was below the 50 ms sensor period (unsafe for this rate); 30 Hz also exceeded the 20 Hz sensor rate | `sensor_timeout: 0.1`, `frequency: 20.0` |
| Fused wheel-odom yaw | `/wheel/odom` orientation is an all-zero quaternion, pinning heading at 0 | Fuse wheel `x, y` only; fuse IMU `vyaw` only |
| Missed missing `imu_link` TF | IMU `vyaw = 0.2 rad/s` could not be transformed into the filter frame; heading stayed stuck (yaw change -0.001161 rad over 10 s) | Static `base_link -> imu_link` in the launch file |
| First watchdog timeout 0.4 s | Measured zero latency ~0.44 s, too close to the 0.5 s limit | Reduced to 0.3 s (measured ~0.33 s) |
| Stale `last_frame_time_ns` after override | False "no frame for 3.03 s" warning on resume | Reset the timestamp when override turns off |
| Unlocked SIGINT shutdown | `failed to initialize wait set` / `rcl_shutdown already called` tracebacks | Shut down in `finally`, only when `rclpy.ok()` |
| Expected zero-covariance/TF warnings from the broken EKF | This Jazzy build emitted no WARN lines for the buggy config, even with `print_diagnostics: true` (re-verified with the original config) | Diagnosed quantitatively (jitter, yaw, TF tree, diagnostics) |
| Fixed video-time windows in the first Module B analysis | Recorder started ~0.8 s after the node, so intervals were misaligned | Derive the offset from the last non-zero command |

## 4. How were runtime errors systematically isolated and fixes verified?

1. **Reproduce and capture first.** Ran the broken original before changing
   anything (`evidence/A_01_before_*` ... `A_13_before_ekf.txt`).
2. **Inspect raw messages, not just message types.** Dumping `/wheel/odom`
   exposed the all-zero quaternion; `/imu/data` confirmed yaw rate was present.
3. **Check the TF tree.** `ros2 run tf2_tools view_frames` showed no `imu_link`
   before and a complete `odom -> base_footprint -> base_link -> imu_link`
   tree after.
4. **Use metrics, not console warnings.** Measured output rate, jitter RMS,
   total yaw change, yaw rate, and watchdog/override latency.
5. **Verify parameter names from the installed Jazzy headers** before writing
   the RPP and Smac Hybrid config.
6. **Test success and failure paths.** Module C: 3/3 waypoints reached, then
   `/pause_nav` cancels with no waypoints reached.
7. **Re-run and compare before/after** with identical mock inputs.

## 5. Root causes and fixes

### Module A - EKF localization
- `sensor_timeout: 0.01` was shorter than the 50 ms sensor period.
- Wheel odom yaw came from an invalid zero quaternion.
- No `imu_link` TF existed, so IMU data could not be transformed.
- Fix (`config/ekf_fixed.yaml` + launch): 20 Hz, timeout 0.1, fuse wheel
  `x, y` only, fuse IMU `vyaw` only, `print_diagnostics`, and a static
  `base_link -> imu_link` transform.

### Module B - vision control
- Starter only computed a centroid offset and published an empty `Twist`.
- `vision_control.py` adds: green HSV mask, normalized error, steering sign,
  `0.05` deadband, `alpha = 0.3` smoothing, turn slowdown, clamps
  (`angular <= 0.4167` rad/s for the 1.2 m min radius), `/manual_override`
  zero, a 20 Hz watchdog, video-end zero, and a `MultiThreadedExecutor`.

### Module C - Nav2 and waypoint mission
- `nav2_params.yaml`: RPP (no rotate-in-place, no reversing, min radius 1.2),
  Smac Hybrid (DUBIN, min radius 1.2), and a 0.8 m x 0.6 m footprint replacing
  `robot_radius` in both costmaps.
- `nav2_commander_task.py`: sends 3 waypoints; `/pause_nav` sets a flag and the
  main thread calls `cancelTask()`.
- `mock_nav2_server.py`: replaced blocking `time.sleep(0.1)` with a timer-backed
  await so cancel requests are handled promptly.

## 6. Verification results

| Module | Check | Result |
|---|---|---|
| A | `/odometry/filtered` rate | 20 Hz after (30 Hz before) |
| A | Terminal warning text before fix | none emitted by this Jazzy build, even with `print_diagnostics: true` |
| A | Jitter RMS 2nd diff x / y | 0.000162 / 0.000143 after |
| A | Yaw change over 10 s | 1.999997 rad after (stuck before) |
| A | TF tree / diagnostics | complete / all OK |
| B | Max linear / angular command | 0.500000 m/s / 0.416667 rad/s |
| B | Manual override zero | 0.0016 s after `True` |
| B | Watchdog zero | 0.3332 s after frames stop (limit 0.5 s) |
| C | Active planner / controller | SmacHybrid / RegulatedPurePursuit |
| C | Waypoint mission | 3/3 reached |
| C | `/pause_nav` cancel | ~0.15 s, no waypoints reached |

## 7. Evidence map

Each before file is immediately followed by its matching after file:

- Hz: `A_01_before_hz.txt` / `A_02_after_hz.txt`
- IMU: `A_03_before_imu.txt` / `A_04_after_imu.txt`
- Jitter: `A_05_before_jitter.txt` / `A_06_after_jitter.txt`
- Position: `A_07_before_position.txt` / `A_08_after_position.txt`
- TF: `A_09_before_view_frames.txt|.pdf` / `A_10_after_view_frames.txt|.pdf`
- Wheel odom: `A_11_before_wheel_odom.txt` / `A_12_after_wheel_odom.txt`
- Capture notes (no WARN text in this build): `A_13_before_ekf.txt`,
  `A_14_before_sensors.txt`
- Other A files: `A_15_after_diagnostics.txt`, `A_16_after_launch.txt`,
  `A_17_localization_rviz.png`, `A_18_after_tf_extra.pdf`
- Module B: `B_video_*`, `B_manual_override*`, `B_watchdog*`
- Module C: `C_server_*`, `C_commander_*`, `C_footprint_*`, `C_pose_topic.txt`,
  `C_markers_topic.txt`, `C_pause_publish.log`
