# Debug & Prompt Log

This is the required Debug & Prompt Log. It answers the three mandatory
questions first (AI tool, initial prompts, specific AI mistakes, and how the
errors were isolated and verified). The full chronological investigation is
kept below in the Appendix. All raw outputs are in `evidence/`.

## AI tool(s) used

- **opencode CLI**, model `opencode/deepseek-v4.1-flash-free`.
- Used for: reading the repo, diagnosing the broken EKF config, implementing the
  Module B controller, filling in the Module C Nav2 config/commander, fixing the
  mock async server, and drafting evidence-capture commands.
- Every command suggested by the AI was actually run on ROS 2 Jazzy; results
  were checked against raw topic/log output, not accepted from the AI's claims.

## Initial prompts run

These are the first prompts that started the AI-assisted workflow:

1. "Analyze this ROS 2 Jazzy assignment repo. `original/` has the unmodified
   files. Diagnose the Module A EKF problems, complete the Module B vision
   controller, and finish the Module C Nav2 config and waypoint commander."
2. "Capture before/after evidence for each module, explain the root causes, and
   keep the original files unchanged."
3. "Add comments in the code marking what was changed from the originals and
   why."
4. "Reorganize the evidence so each before file is followed by its matching
   after file, and prepare the video demonstration notes."
5. "Make the Debug & Prompt Log answer the three mandatory questions: AI tools,
   initial prompts, specific AI mistakes, and systematic verification."

## Specific technical mistakes or hallucinations the AI generated

| # | AI mistake / hallucination | Why it was wrong | Fix applied |
|---|---|---|---|
| 1 | Suggested `await asyncio.sleep(0.1)` in the async `execute_callback` of `mock_nav2_server.py` | rclpy's executor steps coroutines manually and has no asyncio event loop, so it raised `RuntimeError: no running event loop` and aborted the goal | Await an `rclpy.task.Future` completed by a one-shot timer (`_sleep`) |
| 2 | Used `pkill -f robot_localization/ekf_node` for cleanup | The pattern matched the invoking shell command itself and killed the shell | Use bracket patterns, e.g. `pgrep -f '[/]opt/ros/jazzy/lib/robot_localization/ekf_node'` |
| 3 | Assumed a smaller `sensor_timeout` was more responsive | It was shorter than the 50 ms sensor period, so the filter timed out between messages and produced 30 Hz output with jumps | `sensor_timeout: 0.1`, `frequency: 20.0` |
| 4 | Fused wheel-odom yaw without inspecting the quaternion | `/wheel/odom` orientation is an all-zero quaternion, so fusing yaw pinned heading at zero | Fuse wheel pose `x, y` only; fuse IMU `vyaw` only |
| 5 | Missed that `imu_link` had no TF | IMU yaw-rate data could not be transformed into the filter frame; yaw rate was ~0.11 rad/s instead of 0.2 | Added static `base_link -> imu_link` in the launch file |
| 6 | First watchdog timeout was 0.4 s | Measured zero latency was ~0.44 s, too close to the 0.5 s requirement | Reduced to 0.3 s (measured ~0.33 s) |
| 7 | Left `last_frame_time_ns` stale after override released | Watchdog logged a false "no frame for 3.03 s" warning on resume | Reset the timestamp when override turns off |
| 8 | Original shutdown path did not guard against the SIGINT race | Produced `failed to initialize wait set` / `rcl_shutdown already called` tracebacks | Catch shutdown in `finally` and only call `rclpy.shutdown()` when `rclpy.ok()` |
| 9 | Expected the broken EKF to print zero-covariance/TF warnings | `robot_localization` 3.8.4 has those warning paths disabled/commented out in this build, so absence of warnings was not evidence of health | Diagnosed quantitatively (jitter, yaw, TF tree, `/diagnostics`) |
| 10 | First Module B analysis used fixed video-time windows | The recorder started ~0.8 s after the node, so interval alignment was wrong | Derive the offset from the last non-zero command and map video time to recorder time |

## How runtime errors were systematically isolated and fixes verified

1. **Reproduce first.** Ran the original/broken config and saved raw output
   before changing anything (`evidence/A_01_before_*` ... `A_13_before_ekf.txt`).
2. **Inspect raw messages, not just types.** Dumping `/wheel/odom` exposed the
   all-zero orientation quaternion; dumping `/imu/data` confirmed yaw rate was
   present.
3. **Check the TF tree.** `ros2 run tf2_tools view_frames` showed no `imu_link`
   before and a complete `odom -> base_footprint -> base_link -> imu_link` tree
   after (`A_09_before_view_frames.*`, `A_10_after_view_frames.*`).
4. **Use quantitative metrics.** Measured output rate, second-difference jitter
   RMS, total yaw change, mean yaw rate, and watchdog/override latency instead
   of relying on console warnings.
5. **Verify parameter names against the installed Jazzy headers** for the RPP
   controller and Smac Hybrid planner before writing `nav2_params.yaml`.
6. **Test both the success and failure paths.** For Module C: all 3 waypoints
   reached, then `/pause_nav` cancels in ~0.1-0.15 s with no waypoints reached.
7. **Re-run and compare before/after.** Kept the same mock inputs and compared
   the same metrics; jitter dropped ~200x in x and ~85x in y, yaw tracked
   0.2 rad/s, and `/odometry/filtered` settled at 20 Hz.
8. **Keep evidence traceable.** Each before file is immediately followed by its
   matching after file in `evidence/`; original files in `original/` were never
   modified.

Verification summary:

| Module | Check | Result |
|---|---|---|
| A | `/odometry/filtered` rate | 20 Hz after (30 Hz before) |
| A | Jitter RMS 2nd diff x / y | 0.000162 / 0.000143 after |
| A | Yaw change over 10 s | 1.999997 rad after (stuck before) |
| A | TF tree / diagnostics | complete / all OK |
| B | Max linear / angular command | 0.500000 m/s / 0.416667 rad/s |
| B | Manual override zero | 0.0016 s after `True` |
| B | Watchdog zero | 0.3332 s after frames stop (limit 0.5 s) |
| C | Active planner / controller | SmacHybrid / RegulatedPurePursuit |
| C | Waypoint mission | 3/3 reached |
| C | `/pause_nav` cancel | ~0.15 s, no waypoints reached |

---

# Appendix: detailed chronological investigation

## 0. Environment and ground rules

- ROS 2 Jazzy on Ubuntu 24.04.5, `robot_localization` 3.8.4,
  `navigation2` 1.3.14, OpenCV 4.6.0, Python 3.12.3.
- `original/` was never modified.
- Before/after evidence was captured with the provided mocks, not a physical
  robot.
- Raw evidence files were saved with `scripts/run_logged.sh` or direct
  redirection. Derived summaries are clearly named `*_analysis.txt`.

## 1. Module A: EKF localization

### 1.1 Baseline capture

Started `mock_sensors.py` and the unmodified `ekf_buggy.yaml` (without the
missing `imu_link` transform) and captured:

- `evidence/A_01_before_hz.txt`: `/odometry/filtered` at about 30 Hz.
- `evidence/A_11_before_wheel_odom.txt`: orientation is
  `x=0, y=0, z=0, w=0`, an invalid zero quaternion; pose/twist covariances are
  all zero.
- `evidence/A_03_before_imu.txt`: IMU yaw rate is present and non-zero.
- `evidence/A_09_before_view_frames.txt` and the matching PDF: TF tree has
  `odom -> base_footprint -> base_link`, but no `imu_link`.
- `evidence/A_05_before_jitter.txt`:

```
samples 301
mean_dt 0.033334 rate 30.000
max_abs_step_x 0.037538 max_abs_step_y 0.020328
rms_second_diff_x 0.033845 rms_second_diff_y 0.012161
max_abs_second_diff 0.055108
yaw_total_change -0.001161 yaw_range 0.009969
yaw_rate_mean -0.412149 yaw_rate_std 0.728917
```

The finite-difference yaw-rate line is unreliable here because the recorder
divides by per-message header `dt`; duplicate or very short stamps make that
statistic noisy. The reliable before metric is `yaw_total_change`: the heading
moved only 0.00116 rad in 10 s, i.e., it was effectively stuck. The expected
change at 0.2 rad/s is 2.0 rad.

### 1.2 Hypothesis 1: `sensor_timeout` is too short

The buggy config had `sensor_timeout: 0.01` while the sensors publish every
50 ms. The filter timed out between messages, so it republished predictions at
30 Hz with visible jumps.

Experiment: same inputs, `sensor_timeout` 0.01 versus 0.1. The 0.1 setting
produced a steady 20 Hz output and removed the large jumps. This was kept.

Mistake: I initially assumed a smaller timeout would make the filter more
responsive. It did the opposite; it made the filter miss measurements.

### 1.3 Hypothesis 2: fusing the invalid odom yaw pins heading

`/wheel/odom` has a zero quaternion. Fusing `odom` orientation therefore
injects a constant zero yaw. Experiment: fuse odom `x, y, yaw` versus `x, y`
only, with the IMU yaw rate available. Fusing odom yaw held the heading near
zero. Removing odom yaw let the IMU yaw rate drive the estimate.

Mistake: I initially treated the odom orientation as usable because the topic
type was correct. The invalid quaternion was only visible by inspecting the raw
message.

### 1.4 Hypothesis 3: missing `imu_link` transform

With odom yaw removed, yaw still tracked too slowly (about 0.11 rad/s instead
of 0.2 rad/s). `view_frames` showed no `imu_link`. The IMU frame could not be
transformed into `odom`, so yaw-rate data was dropped or delayed.

Experiment: add a static `base_link -> imu_link` transform. Yaw rate became
0.200000 rad/s with near-zero standard deviation. The launch file now starts
that transform with `tf2_ros/static_transform_publisher`.

### 1.5 Why the expected warnings did not appear

The broken config should normally produce zero-covariance warnings. In this
Jazzy build they do not:

- `robot_localization` 3.8.4 has the covariance-warning path effectively
  disabled by an upstream indexing bug in `copyCovariance`.
- Missing-TF warnings are commented out in `ros_filter_utilities.cpp`.

`/diagnostics` only becomes useful when `print_diagnostics: true`. The fixed
config enables it; all 18 diagnostic statuses in the captured window were
level `"\0"` (OK).

Mistake: I initially expected the terminal to show the failure. The absence of
warnings was not evidence that the filter was healthy. The diagnosis had to be
quantitative (jitter, yaw, TF tree, diagnostics).

### 1.6 Candidate configurations

Three candidates were compared:

- A: wheel `vx` + IMU `vyaw`. `vx = 0.4`, but filtered `vy = 0.117`.
- B: wheel pose `x, y` + IMU `vyaw`. Clean pose/yaw, output 20 Hz.
  Filtered twist still has a small spurious `vy = 0.149`.
- F: wheel `vx, vy` + IMU `vyaw`. `vy` near zero, but it fuses zero-covariance
  twist fields.

B was chosen because it avoids all zero-covariance inputs and gives the
cleanest pose/yaw. The spurious filtered `vy` is a known state-estimation
artifact; Module C does not consume it.

### 1.7 Final Module A result

- `module_a_localization/config/ekf_fixed.yaml`
- `module_a_localization/launch/localization.launch.py`
- `module_a_localization/rviz/localization.rviz`
- Evidence, before file first then matching after file:
  `evidence/A_01_before_hz.txt` -> `evidence/A_02_after_hz.txt`,
  `evidence/A_03_before_imu.txt` -> `evidence/A_04_after_imu.txt`,
  `evidence/A_05_before_jitter.txt` -> `evidence/A_06_after_jitter.txt`,
  `evidence/A_07_before_position.txt` -> `evidence/A_08_after_position.txt`,
  `evidence/A_09_before_view_frames.txt` -> `evidence/A_10_after_view_frames.txt`,
  `evidence/A_11_before_wheel_odom.txt` -> `evidence/A_12_after_wheel_odom.txt`;
  after-only: `evidence/A_15_after_diagnostics.txt`,
  `evidence/A_16_after_launch.txt`;
  before-only: `evidence/A_13_before_ekf.txt`, `evidence/A_14_before_sensors.txt`;
  screenshot: `evidence/A_17_localization_rviz.png`.

After metrics:

```
samples 201
mean_dt 0.050000 rate 20.000
max_abs_step_x 0.020105 max_abs_step_y 0.020098
rms_second_diff_x 0.000162 rms_second_diff_y 0.000143
max_abs_second_diff 0.000400
yaw_total_change 1.999997 yaw_range 1.999997
yaw_rate_mean 0.200000 yaw_rate_std 0.000000
```

The jitter RMS improved by roughly 200x in x and 85x in y; yaw now tracks the
commanded 0.2 rad/s; the TF tree is complete; diagnostics are OK.

## 2. Module B: vision control

### 2.1 Starter behavior

The provided starter computed a centroid offset but published an empty
`Twist`. It had no clamps, no deadband, no smoothing, no override handling, and
no watchdog.

### 2.2 Implementation

`module_b_vision_control/vision_control.py` adds:

- HSV green mask and centroid detection.
- Normalized error and steering sign: right target -> negative `angular.z`.
- Deadband: `|error| < 0.05` -> exact zero angular.
- Low-pass smoothing (`alpha = 0.3`).
- Turn slowdown and minimum speed ratio.
- Clamps to `max_linear_vel` and `min(max_angular_vel, max_linear/min_turn_radius)`.
- `/manual_override` subscriber that publishes an explicit zero immediately.
- A separate watchdog timer at 20 Hz; no frame for 0.3 s -> explicit zero.
- Video end -> explicit zero and cancel the frame timer.
- `MultiThreadedExecutor` with separate callback groups and a lock.

### 2.3 Steering sign verification

An offline pass over `sample_path.mp4` produced
`evidence/B_video_target_timeline.txt`:

- left from 0.000 s to 3.667 s
- center from 3.667 s to 7.733 s
- right from 7.733 s to 11.333 s
- left from 11.433 s to 13.867 s
- center from 13.867 s to 15.000 s

The recorded commands match: the right-turn segment has negative angular and
the left-turn segment has positive angular. This confirms the sign convention
rather than assuming it.

### 2.4 Tests

Video test (`evidence/B_video_analysis.txt`):

- linear max 0.500000 m/s
- angular max 0.416667 rad/s
- center intervals 100% exact zero angular
- right turn mean angular -0.3832; left turns mean +0.3345 and +0.3089
- turn slowdown: 0.2746 m/s during the right turn vs 0.4995 m/s centered
- video end zero within 0.03 s
- all values finite and within limits

Manual override (`evidence/B_manual_override_analysis.txt`):

- zero 0.0016 s after `True`
- all 151 samples during override are exactly zero
- autonomy resumed 0.0615 s after `False`

Watchdog (`evidence/B_watchdog_analysis.txt`):

- frame timer canceled, zero published 0.3332 s later, within the 0.5 s
  requirement.

### 2.5 Mistakes and corrections

- The first watchdog timeout was 0.4 s. The measured zero latency was about
  0.44 s with the 50 ms timer period, too close to the 0.5 s limit. Changed to
  0.3 s, giving a measured 0.3332 s.
- After override was released, the watchdog saw the stale frame timestamp and
  logged a spurious "no frame for 3.03 s" warning. Fixed by resetting
  `last_frame_time_ns` when override turns off.
- The first shutdown path produced an `rclpy` traceback on SIGINT
  (`failed to initialize wait set` / `rcl_shutdown already called`). Fixed by
  catching the shutdown race and only calling `rclpy.shutdown()` when
  `rclpy.ok()`.
- The first analysis used fixed video-time intervals but the recorder started
  about 0.8 s after the node. The interval alignment was off. The final analysis
  derives the offset from the last non-zero command and maps video time to
  recorder time.
- The largest frame-to-frame angular change is 0.1898 rad at the deadband
  boundary. This is a single transition to exact zero, not oscillation. Center
  intervals are 100% zero, so the "no jitter" requirement is met.

## 3. Module C: Nav2 configuration and commander

### 3.1 Parameter names verified from the installed headers

The installed Jazzy headers were checked rather than guessing names:

- `nav2_regulated_pure_pursuit_controller/parameter_handler.hpp` confirms
  `use_rotate_to_heading`, `allow_reversing`, `desired_linear_vel`,
  `lookahead_dist`, `min_lookahead_dist`, `max_lookahead_dist`,
  `use_regulated_linear_velocity_scaling`, `regulated_linear_scaling_min_radius`,
  `max_angular_accel`, and related fields.
- `nav2_smac_planner/types.hpp` and `smac_planner_hybrid.hpp` confirm
  `minimum_turning_radius`, `allow_unknown`, `motion_model_for_search`,
  `angle_quantization_bins`, `analytic_expansion_ratio`, `reverse_penalty`,
  `change_penalty`, `non_straight_penalty`, `cost_penalty`,
  `retrospective_penalty`, and `smooth_path`.

### 3.2 Configuration choices

- RPP with `use_rotate_to_heading: false` (no rotate-in-place) and
  `allow_reversing: false`.
- `regulated_linear_scaling_min_radius: 1.2` to match the vehicle's minimum
  turning radius.
- Smac Hybrid with `minimum_turning_radius: 1.2`, `allow_unknown: false`, and
  `motion_model_for_search: "DUBIN"` for forward-only car-like motion.
- Footprint replaces `robot_radius`:
  `"[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]"`.
  Assumption: origin at the center, x forward, y left, 0.8 m long by 0.6 m
  wide.
- The same footprint is set for the local and global costmaps.

### 3.3 Mock server bug: blocking `time.sleep` in an async callback

The provided `execute_callback` is `async` but called `time.sleep(0.1)`. That
blocks the executor, so a cancel request is not processed until the current
waypoint loop finishes. This would make `/pause_nav` abort look slow or broken.

First attempted fix: `await asyncio.sleep(0.1)`. This failed with:

```
RuntimeError: no running event loop
Error raised in execute callback
Goal state not set, assuming aborted
```

Why: rclpy's executor steps coroutines manually with `coro.send(None)`; it does
not run an asyncio event loop, so `asyncio.sleep` cannot be used directly.

Final fix: await an `rclpy.task.Future` completed by a one-shot timer:

```python
def _sleep(self, seconds):
    future = rclpy.task.Future()
    holder = {}
    def complete():
        holder['timer'].cancel()
        if not future.done():
            future.set_result(None)
    holder['timer'] = self.create_timer(seconds, complete)
    return future
```

Then `await self._sleep(0.1)`. The timer callback runs in the executor, the
future completes, and the coroutine resumes. Cancel requests can be processed
between steps. This is recorded as an AI mistake: the `asyncio.sleep` advice
was wrong for rclpy's executor.

### 3.4 Commander design

- `WaypointCommander` subclasses `BasicNavigator` and subscribes to
  `/pause_nav` on the navigator node.
- It does not call `waitUntilNav2Active()`.
- The pause callback logs a warning and sets `pause_requested`.
- The main loop calls `cancelTask()` on the main thread. Calling
  `cancelTask()` inside the subscription callback would nest
  `spin_until_future_complete` inside the executor and is avoided.
- The main loop checks `isTaskComplete()` and reports `SUCCEEDED`, `CANCELED`,
  or `FAILED`.

### 3.5 Verification

Success path (`evidence/C_server_success.log`,
`evidence/C_commander_success.log`):

```
Active Planner: nav2_smac_planner::SmacPlannerHybrid
Active Controller: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
Active Footprint: [[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]
Accepted 3 waypoints.
Reached waypoint 1
Reached waypoint 2
Reached waypoint 3
Mission succeeded: all 3 waypoints reached.
```

Pause/abort path (`evidence/C_server_pause.log`,
`evidence/C_commander_pause.log`):

```
/pause_nav received: requesting cancellation of the waypoint task.
Canceling current task.
GOAL CANCELED — RECOVERY TRIGGERED!
Mission canceled by /pause_nav.
```

Timing: pause warning at 291.866, cancel request at 291.966 (0.10 s), server
cancel at 291.967, final canceled result at 292.020 (0.15 s after the pause).
No waypoint was reached.

### 3.6 RViz screenshot

The mock server publishes the footprint, simulated pose, and waypoint markers,
but no TF. The fixed frame `map` therefore showed "No tf data" in the first
screenshot. For the screenshot only, a static `map -> base_link` transform was
run. The unused TF display and Views panel were removed from the Module C RViz
config to keep the view clean. The footprint screenshot is
`evidence/C_footprint_rviz.png`.

The first screenshot was partially covered by the terminal window. The inner
RViz window was raised with `XRaiseWindow` and captured by window ID with
`xwd`, then converted to PNG. This avoided the overlap.

## 4. Cross-cutting mistakes

- `pkill -f robot_localization/ekf_node` matched the invoking shell command and
  killed the shell. All later cleanup uses bracket patterns such as
  `pgrep -f '[/]opt/ros/jazzy/lib/robot_localization/ekf_node'`.
- Sending SIGINT to the mock nodes produced shutdown tracebacks in the logs.
  Final evidence was copied before shutdown, or the nodes were killed with
  SIGKILL after the capture. The vision node's shutdown race was also fixed.
- Several early TF captures are from exploratory runs:
  `evidence/A_exploratory_tf_no_odom.pdf` (no odom) and
  `evidence/A_exploratory_tf_no_imu.pdf` (no imu_link). The final before/after
  TF evidence is `evidence/A_09_before_view_frames.txt`/`.pdf` and
  `evidence/A_10_after_view_frames.txt`/`.pdf`; an extra later after capture
  is `evidence/A_18_after_tf_extra.pdf`.
- The first Module B analysis used wrong time windows because the recorder
  started after the node. The final analysis derives the offset from the last
  non-zero command.

## 5. Final verification checklist

- Module A: launch starts cleanly; 20 Hz; low jitter; yaw 0.2 rad/s; complete
  TF tree; diagnostics OK.
- Module B: video run respects limits; deadband exact zero; right/left signs
  correct; turn slowdown; override immediate; watchdog within 0.5 s; video end
  zero.
- Module C: mock server loads Smac Hybrid, RPP, and the 0.8 x 0.6 footprint;
  three waypoints succeed; `/pause_nav` cancels in about 0.15 s; RViz footprint
  screenshot captured.
- `original/` untouched.
- README and this log reference the raw evidence files.
