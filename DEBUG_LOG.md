# GreenSwip AutoNav — Debug & Engineering Log

---

## A. AI Tools Used

- **Google Antigravity Agent Mode** (Gemini-powered coding & ROS 2 diagnostics agent) was used throughout Phases 0–4 to inspect the workspace, run ROS 2 CLI and Python diagnostics, write modular nodes/configurations/tests, and verify runtime behavior.
- No external unverified scripts or third-party simulation generators were used.

## B. Initial Prompts (Reconstructed Phase Summaries)

Verbatim full multi-page user prompt texts are summarized below by assignment phase as recorded in the workspace session:

- **Phase 0 (Workspace Audit & Environment Prep):** Inspect all 7 supplied files, check OS/Python/ROS 2 Humble packages (`rclpy`, `robot_localization`, `nav2_bringup`, `nav2_simple_commander`, `rviz2`, `tf2_ros`, `tf2_tools`, `cv2`, `numpy`), organize directory structure without nested project folders or modifying starter files, initialize Git, and create initial `README.md` and `DEBUG_LOG.md`.
- **Phase 1 (Module A — Localization, TF Tree & EKF Diagnosis):** Inspect `mock_sensors.py` and `ekf_buggy.yaml`, capture baseline runtime warnings and topic rates, diagnose EKF/TF/covariance root causes, implement `config/ekf_corrected.yaml` + TF fix + automated validation, and document before/after rates without fabricating data.
- **Phase 2 (Module B — Perception-to-Control & Safety):** Inspect `Vision_control_starter.py` and `sample_path.mp4`, implement OpenCV green detection, deadbanded damped steering, turn speed modulation, `/manual_override` (`std_msgs/Bool`), `<0.5 s` monotonic watchdog and EOF stop, plus automated tests (`src/perception/test_module_b.py`).
- **Phase 3 (Module C — Nav2 Ackermann Planning & Commander):** Configure `config/nav2_params.yaml` (`0.8 m × 0.6 m` rectangular footprint, `1.2 m` turning radius, `SmacPlannerHybrid` `DUBIN`, `allow_unknown: false`, `RegulatedPurePursuitController`), implement `BasicNavigator` 3-waypoint commander with `/pause_nav` cancellation and `mock_nav2_server.py`, verify via RViz2 and `src/navigation/test_module_c.py`.
- **Final Audit & Refactoring:** Eliminate the remaining Module A zero-covariance clamping notice non-destructively, capture verbatim baseline warning evidence, reconcile `README.md` and `DEBUG_LOG.md`, refactor/clean unnecessary logs and absolute paths, re-run all regression tests, and regenerate the final PDF report, video script, and submission checklist.

---

## C. AI-Generated Mistakes, Incorrect Assumptions & Independent Debugging

During implementation, several initial assumptions or AI-generated configurations failed empirical checks and were caught through independent ROS 2 testing rather than accepted blindly:

### 1. Omitting `predict_to_current_time: true` in `config/ekf_corrected.yaml` (Module A)
1. **Initial symptom:** After fixing `sensor_timeout` from `0.01 s` to `0.15 s`, `/odometry/filtered` publishing rate measured by `ros2 topic hz` dropped from `~30.0 Hz` to `19.995–20.308 Hz` (`min: 0.033 s, max: 0.068 s`) and `view_frames` showed `odom -> base_footprint` at `20.197 Hz`, even though `/diagnostics` reported `30.001 Hz`.
2. **Root cause:** With `sensor_timeout: 0.15 s` and `predict_to_current_time: false` (default), `ekf_filter_node` no longer timed out between 20 Hz sensor arrivals, so on 30 Hz timer ticks with `0` queued measurements it skipped publishing `/odometry/filtered` and `/tf`.
3. **Diagnostic command:** `ros2 topic hz /odometry/filtered` plus `debug:=true` log inspection (`0 measurements in queue.` followed by no `Ekf::predict`).
4. **Correction:** Added `predict_to_current_time: true` to [config/ekf_corrected.yaml](config/ekf_corrected.yaml).
5. **Verification result:** Live `ros2 topic hz /odometry/filtered` returned to `29.980–29.993 Hz` (`min: 0.033 s, max: 0.034 s`) and `view_frames` measured `30.200 Hz` with `0` sensor timeouts.

### 2. Leaving `odom.twist.covariance` Unconditioned in Initial Module A Fix
1. **Initial symptom:** Although terminal stdout/stderr showed no warnings, `ekf_node` with `debug:=true` still logged `95` occurrences of `WARNING: measurement had very small error covariance for index 6` in 5 s.
2. **Root cause:** `mock_sensors.py` (which must remain untouched) sets `odom.twist.covariance` to all `0.0`, causing `robot_localization` to clamp `vx` variance to `1e-9` whenever `odom0` fuses `vx`.
3. **Diagnostic command:** `ros2 run robot_localization ekf_node ... -p debug:=true -p debug_out_file:=/tmp/ekf_debug.txt` and `grep -c "WARNING: measurement had very small error covariance"`.
4. **Correction:** Added non-destructive preprocessing node [src/localization/sensor_covariance_adapter.py](src/localization/sensor_covariance_adapter.py) subscribing to `/wheel/odom` and `/imu/data`, preserving all measurements/stamps verbatim, and publishing `/wheel/odom/conditioned` (with `twist.covariance[0]=0.02`, `[7]=0.02`, `[35]=0.02`) and `/imu/data/conditioned` (`angular_velocity_covariance[8]=0.01`, etc.), wired into [config/ekf_corrected.yaml](config/ekf_corrected.yaml) and [launch/module_a_localization.launch.py](launch/module_a_localization.launch.py).
5. **Verification result:** Debug-mode verification measured `small covariance warning count: 0`, `Sensor timeout count: 0`, `Could not transform count: 0`, and `imu0_twist` / `odom0_pose` / `odom0_twist` all actively enqueued; `test_module_a_localization.py --self-contained` passed `7/7`.

### 3. Spurious Startup Watchdog Trip on `_last_valid_frame_time = None` (Module B)
1. **Initial symptom:** Integration test output showed `[WARN] Camera watchdog timeout (>= 0.40s without valid frame)` within `~0.05 s` of node startup before `0.40 s` had elapsed.
2. **Root cause:** `_last_valid_frame_time` was initialized to `None`, and `_watchdog_callback` treated `None` as immediately timed out on the first `0.05 s` timer tick before frame `#0` finished decoding.
3. **Diagnostic command:** Observed timestamped `[WARN]` log during `python3 src/perception/test_module_b.py` execution.
4. **Correction:** Initialized `self._startup_time = time.monotonic()` in `VisionControlNode.__init__` and computed elapsed time against `self._last_valid_frame_time` if set, otherwise `self._startup_time`.
5. **Verification result:** Spurious startup warnings disappeared; `test_10_camera_watchdog_timeout_under_0_5s` measured genuine stall latency `0.4191 s` (evidence run) / `0.4207 s` (final regression run) (`0.3 s < latency < 0.5 s`).

### 4. Mutating `sys.argv` After `rclpy.init()` for Node Parameters (Module B Test)
1. **Initial symptom:** `test_11_12_video_eof_stop_and_no_autonomous_after_completion` failed after `3.0 s` without hitting EOF on the 15-frame synthetic test video.
2. **Root cause:** Modifying `sys.argv` with `--ros-args -p video_path:=...` *after* `rclpy.init()` had already run had no effect in ROS 2 `rclpy`, so the test node opened the 15-second `sample_path.mp4` instead of the 0.5-second test clip.
3. **Diagnostic command:** `python3 src/perception/test_module_b.py` traceback + checking `VisionControlNode` constructor parameter resolution.
4. **Correction:** Added `video_path_override: Optional[str] = None` to `VisionControlNode.__init__` and passed the temporary clip path directly in the test.
5. **Verification result:** `test_11_12` passed cleanly, confirming immediate EOF zero `Twist` and `0.0, 0.0` persistence post-EOF.

### 5. PGM Trinary Unknown-Space Threshold Misassumption (Module C)
1. **Initial symptom:** Sending a `ComputePathToPose` goal into the `205`-pixel region of `config/test_map.pgm` succeeded with `198` poses instead of being rejected by `allow_unknown: false`.
2. **Root cause:** Under `nav2_map_server`'s default `mode: trinary` (`free_thresh: 0.25`, `occupied_thresh: 0.65`), pixel `205` has occupancy `(255 - 205)/255 = 0.196 < 0.25`, so `map_server` interpreted `205` as **FREE** (`0`) rather than **NO_INFORMATION** (`255`).
3. **Diagnostic command:** Live `ComputePathToPose` probe against `map_server` + `planner_server` (`SmacPlannerHybrid`).
4. **Correction:** Changed unknown cells in [config/test_map.pgm](config/test_map.pgm) to pixel `128` (`(255 - 128)/255 = 0.498`, strictly between `0.25` and `0.65`).
5. **Verification result:** Live `ComputePathToPose` into the `(15.0, 15.0)` unknown zone returned `0` poses and failed (`status != SUCCEEDED`).

---

## D. Module A Baseline vs. Corrected Verification Evidence

### Baseline Terminal Warning — Before Fix

When running untouched `mock_sensors.py` with `ekf_buggy.yaml` (`debug: false`, `print_diagnostics: false`):
- `ekf_node` stdout/stderr (`logs/baseline_ekf.log`) produced `0` bytes because `robot_localization` 3.5.4 routes TF/timeout/covariance diagnostics to `/diagnostics` and `debug_out_file`.
- Exact verbatim `tf2_echo` error (`logs/baseline_diagnostics.log`, lines 250–252):
```text
[INFO] [1796302145.030480000] [tf2_echo]: Waiting for transform base_footprint ->  imu_link: Invalid frame ID "imu_link" passed to canTransform argument source_frame - frame does not exist
```
- Exact verbatim `/diagnostics` topic error (`logs/baseline_diagnostics_topic.log`, lines 7–10):
```text
- level: "\x02"
  name: 'ekf_filter_node: odometry/filtered topic status'
  message: No events recorded.
```
- Exact verbatim `ekf_node` debug warnings (`logs/baseline_ekf_debug_excerpt.log`):
```text
Could not transform measurement into base_footprint. Ignoring...
Did *not* enqueue measurement for imu0_twist_twist
Could not transform measurement into base_footprint. Ignoring...
Did *not* enqueue measurement for imu0_acceleration_acceleration
WARNING: measurement had very small error covariance for index 6. Adding some noise to maintain filter stability.
WARNING: measurement had very small error covariance for index 7. Adding some noise to maintain filter stability.
```
- Additionally, `Sensor timeout!` triggered `125` times in ~12 s (`delta is 0.0367 s > sensor_timeout 0.01 s`), and `tf2_echo odom base_footprint` showed yaw stuck at `1.217°–1.250°` due to fusing `/wheel/odom`'s uninitialized `(0,0,0,0)` orientation quaternion.

### Corrected Runtime — After Fix

Running `ros2 launch launch/module_a_localization.launch.py` (`mock_sensors.py` + `sensor_covariance_adapter.py` + `base_link -> imu_link` static TF + `ekf_node` with `config/ekf_corrected.yaml`):
- `/diagnostics` (`evidence/corrected_validation.log`, lines 55–65):
```text
- level: "\0"
  name: 'ekf_filter_node: Filter diagnostic updater'
  message: The robot_localization state estimation node appears to be functioning properly.
```
- `ekf_node` debug-mode verification counts (`5 s` run): `Sensor timeout count: 0`, `Could not transform count: 0`, `small covariance warning count: 0`, `imu0_twist enqueued count: 94`, `odom0_pose enqueued count: 95`, `odom0_twist enqueued count: 95`.
- Note on rate: `/odometry/filtered` published at `~30 Hz` in both baseline (`29.992–30.000 Hz`, driven by 125 forced timeout predictions and pinned yaw) and corrected runs (`29.980–29.993 Hz`, smooth continuous prediction with `0` timeouts and `+0.200 rad/s` yaw integration). Rate did not increase; stability, IMU fusion, and yaw accuracy were fixed.

### Before / After Measurement Table (Module A)

| Topic / Metric | Baseline (`ekf_buggy.yaml`) | Corrected (`ekf_corrected.yaml` + Adapter) |
| --- | --- | --- |
| `/wheel/odom` | `19.986–19.999 Hz` (`0.049–0.051 s`) | `20.000–20.011 Hz` (`0.048–0.052 s`) |
| `/imu/data` | `19.989–20.000 Hz` (`0.048–0.052 s` / `0.049–0.051 s`) | `19.988–19.996 Hz` (`0.048–0.052 s`) |
| `/odometry/filtered` | `29.992–30.000 Hz` (yaw pinned `~1.2°`) | `29.980–29.993 Hz` (`0.033–0.034 s`, yaw `+0.200 rad/s`) |
| `Sensor timeout!` count | `125` (~12 s debug run) | `0` (5 s debug run) |
| `imu0` transform drops / enqueued | `480` dropped / `0` enqueued | `0` dropped / `94` enqueued (5 s) |
| Small-covariance debug warnings | `720` (~12 s debug run) | `0` (5 s debug run) |
| TF `base_footprint -> imu_link` | Failed (`frame does not exist`) | `(0.000, 0.000, 0.150) m` |

---

## E. Module B & Module C Verification Summary *(Pre-Remediation Historical Snapshot)*

> **Chronological Clarification:** Measurements in Section E below record the **pre-remediation milestone results** captured prior to the post-milestone technical audit remediation (under the initial `0.40 s` watchdog, `0.01 m` Nav2 footprint padding, and `NavigateToPose` commander configuration). Final **post-remediation test results** (separate subsequent runs: Module B `9/9 OK` with tightened `0.25 s` watchdog / `0.2722 s` measured stop latency; Module C `12/12 OK`) are documented in [Audit Remediation & Final Compliance Updates](#audit-remediation--final-compliance-updates) and the current logs in `evidence/`.

- **Module B (`python3 src/perception/test_module_b.py` — pre-remediation result):** `9/9 OK` (`3.323 s`); measured watchdog stop latency `0.4207 s` in that pre-remediation regression (`0.4191 s` in earlier evidence run), strictly `< 0.5 s`. Live `sample_path.mp4` demo (`evidence/module_b_runtime_demo.log`) confirmed smooth tracking, `/manual_override` immediate zero stop & release resumption, and continuous `0.0, 0.0` after 15 s EOF.
- **Module C (`python3 src/navigation/test_module_c.py` — pre-remediation result):** `9/9 OK` (`15.283 s`); real Nav2 `planner_server` (`SmacPlannerHybrid`, `DUBIN`, `allow_unknown: false`), `controller_server` (`RegulatedPurePursuitController`, `use_rotate_to_heading: false`, `regulated_linear_scaling_min_radius: 1.2` for speed regulation), and `map_server` verified `[(0.41, 0.31), (0.41, -0.31), (-0.41, -0.31), (-0.41, 0.31)]` footprint, `101`-pose curved path (`min_turning_radius = 1.200 m`), and unknown-space rejection. `BasicNavigator` + `MockNav2Server` verified `3/3` waypoint completion and `/pause_nav=True` halting at `1/3` waypoints (`TaskResult.CANCELED`). RViz2 launched cleanly (`evidence/module_c_rviz_demo.log`, with non-fatal Mesa GLSL shader advisory).

---

## Late-Arriving Official Assignment Resource *(Pre-Remediation Historical Account)*

- **Context:** After Module C implementation and final verification were complete, a follow-up email from **GreenSwip / Revati Technologies** supplied the previously missing official `mock_nav2_server.py` (`"A file (mock_nav2_server.py) was missing earlier. I've attached the updated resources now."`).
- **Original vs. Late-Arriving Starter (Pre-Remediation State):** The initial workspace archive contained a `0`-byte root-level placeholder (`mock_nav2_server.py`, preserved unmodified). Before the post-milestone audit remediation, the newly received non-empty official starter (`100` lines) was preserved unmodified at [resources/mock_nav2_server.py](resources/mock_nav2_server.py) (copied verbatim from the supplied conversation attachment because `/mnt/data/mock_nav2_server.py` was not present on the local filesystem). *(In the later audit remediation, `resources/mock_nav2_server.py` received a minimal concurrency fix documented below so `FollowWaypoints` cancellation is not blocked.)*
- **Interface Differences & Retention Rationale (Pre-Remediation State):**
  - The newly received official starter implements only the `FollowWaypoints` (`follow_waypoints`) action server under single-threaded `rclpy.spin(node)` (without `FollowWaypoints.Feedback`, `bt_navigator/get_state`, or `NavigateToPose`), while additionally reading `params_file` and publishing `/local_costmap/published_footprint`, `/nav2_visual_markers`, and `/simulated_nav_pose`.
  - Our custom implementation in [src/navigation/mock_nav2_server.py](src/navigation/mock_nav2_server.py) implements **both** `FollowWaypoints` (`follow_waypoints` with `current_waypoint` feedback and `missed_waypoints` result) **and** `NavigateToPose` (`navigate_to_pose`), plus lifecycle `bt_navigator/get_state` and `amcl/get_state` (`ACTIVE`) services and `ReentrantCallbackGroup` + `MultiThreadedExecutor(num_threads=4)` for responsive preemption.
  - Because [src/navigation/nav2_commander_task.py](src/navigation/nav2_commander_task.py) originally called `BasicNavigator.waitUntilNav2Active()` (`bt_navigator/get_state`) and `goToPose()` (`NavigateToPose`), [src/navigation/mock_nav2_server.py](src/navigation/mock_nav2_server.py) was used during the pre-remediation run. *(During the subsequent audit remediation, `src/navigation/nav2_commander_task.py` was updated to use `followWaypoints()` for direct compatibility with `resources/mock_nav2_server.py`.)*
- **Verification Note (Pre-Remediation State):** Prior to the post-milestone audit remediation, [resources/mock_nav2_server.py](resources/mock_nav2_server.py) was **inspected and preserved only** and had **not** been executed or independently tested. The subsequent audit remediation tested the unmodified `resources/mock_nav2_server.py`, identified single-threaded cancellation starvation, applied the minimal `MultiThreadedExecutor` + `ReentrantCallbackGroup` fix, and verified it with passing tests (`test_13`, `test_14`) as recorded in Section [Audit Remediation & Final Compliance Updates](#audit-remediation--final-compliance-updates).

### Comparison: Official Starter vs. Completed Implementation *(Pre-Remediation Snapshot)*

| Feature | Official Starter ([resources/mock_nav2_server.py](resources/mock_nav2_server.py), pre-remediation) | Custom Implementation ([src/navigation/mock_nav2_server.py](src/navigation/mock_nav2_server.py), pre-remediation) |
| --- | --- | --- |
| `FollowWaypoints` action (`follow_waypoints`) | Yes (no feedback published; empty result on cancel) | Yes (`current_waypoint` feedback; `missed_waypoints` populated on cancel) |
| `NavigateToPose` action (`navigate_to_pose`) | No | Yes (interpolated pose & `distance_remaining` feedback) |
| Lifecycle `GetState` (`bt_navigator/get_state`, `amcl/get_state`) | No | Yes (returns `ACTIVE`, plus `/initialpose -> /amcl_pose` relay) |
| Executor / preemption | Single-threaded `rclpy.spin(node)` with `time.sleep(0.1)` *(blocked cancel prior to remediation)* | `ReentrantCallbackGroup` + `MultiThreadedExecutor(num_threads=4)` |
| Config / RViz2 visualization | Reads `params_file`; publishes footprint, markers, simulated pose | Parameterized speed/rate; footprint/path visualization provided by real `nav2_controller` / `nav2_planner` |
| Runtime testing status (pre-remediation) | Inspected only (not executed/tested before audit remediation; tested post-remediation in `test_13`–`test_14`) | Pre-remediation `src/navigation/test_module_c.py` (`9/9 OK`); post-remediation `12/12 OK` |


---

## Audit Remediation & Final Compliance Updates

This section documents fixes applied during the post-milestone technical audit while preserving the contemporaneous development log above untouched.

### 1. Supplied `resources/mock_nav2_server.py` Compatibility & Concurrency Fix (Module C)
- **Original failure:** Live testing of `resources/mock_nav2_server.py --ros-args -p params_file:=config/nav2_params.yaml` showed that:
  1. It exposes only `/follow_waypoints` (`nav2_msgs/action/FollowWaypoints`) with no `/navigate_to_pose` action and no `/bt_navigator/get_state` lifecycle service (`BasicNavigator.waitUntilNav2Active()` and `goToPose()` were incompatible).
  2. Its `SingleThreadedExecutor` (`rclpy.spin(node)`) combined with `async def execute_callback` containing blocking `time.sleep(0.1)` starved cancellation callbacks (`cancel_goal_async()` response did not return within `2.0 s`, result did not settle within `3.0 s`, and waypoints 1 and 2 continued running after cancel).
- **Minimal fix applied:**
  - In [resources/mock_nav2_server.py](resources/mock_nav2_server.py): added `ReentrantCallbackGroup` (`callback_group=self._cb_group`) on `ActionServer` and `create_timer`, and switched `main()` to `MultiThreadedExecutor(num_threads=4)`.
  - In [src/navigation/nav2_commander_task.py](src/navigation/nav2_commander_task.py): replaced `waitUntilNav2Active()` + `goToPose()` with bounded `wait_for_follow_waypoints_server()` + `navigator.followWaypoints(waypoints)`, and replaced the unbounded `while not navigator.isTaskComplete(): pass` busy loop with `_cancel_with_bounded_wait(..., cancel_timeout_sec=3.0)` using `time.monotonic()` and `0.02 s` sleeps.
- **Verification:** Both unit timeout test (`test_12_bounded_cancellation_timeout_on_unresponsive_server`) and live subprocess tests against `resources/mock_nav2_server.py --ros-args -p params_file:=config/nav2_params.yaml` (`test_13_supplied_original_mock_subprocess_compatibility` including late server startup, `test_14_supplied_original_mock_pause_cancellation` verifying `GOAL CANCELED` and `0.000000 m` freeze) passed cleanly.

### 2. True Zero-Steering Deadband in `SteeringSpeedController` (Module B)
- **Original flaw:** `SteeringSpeedController.compute()` differentiated raw `error_norm` (`e - self._prev_error_norm`) even when `abs(e) <= deadband_norm`, leaking non-zero `angular.z` on sequential near-center jitter (`±0.02`) and risking derivative spikes when crossing the deadband boundary.
- **Fix applied:** In [src/perception/vision_control_node.py](src/perception/vision_control_node.py), inside `abs(e) <= db`, `self._prev_error_norm = 0.0`, `self._filtered_angular = 0.0`, and `compute()` returns `(float(cfg.max_linear_vel), 0.0)` verbatim. Outside `deadband_norm`, derivative is computed on the deadband-adjusted error `e_db` (`(e_db - self._prev_error_norm) / dt`), avoiding boundary discontinuity.
- **Verification:** Extended `test_03_center_deadband_and_boundary_continuity` in [src/perception/test_module_b.py](src/perception/test_module_b.py) confirmed literal `angular.z == 0.0` across centered, ±in-deadband, 1-pixel sequential wobble, alternating near-center frames, and smooth boundary crossing.

### 3. Watchdog Safety Margin Tightening (Module B)
- **Adjustment:** Reduced default `watchdog_timeout_sec` from `0.4 s` (`0.05 s` polling, `~0.42 s` stop latency) to `0.25 s` (`0.02 s` timer period, `50 Hz`) in [src/perception/vision_control_node.py](src/perception/vision_control_node.py).
- **Verification:** Normal `30 Hz` and `10 Hz` playback remains uninterrupted with zero startup trips, and `test_10_camera_watchdog_timeout_under_0_5s` measured `~0.27 s` stop latency (`< 0.35 s`, strictly `< 0.5 s`).

### 4. Exact Physical Ackermann Footprint & Turning-Radius Reporting (Module C)
- **Fix applied:** Changed `footprint_padding: 0.01` to `footprint_padding: 0.0` in both `local_costmap` and `global_costmap` in [config/nav2_params.yaml](config/nav2_params.yaml) and set `DEFAULT_FOOTPRINT_PADDING = 0.0` in [src/navigation/mock_nav2_server.py](src/navigation/mock_nav2_server.py).
- **Verification:** Live Nav2 `local_costmap/planner_server` run in `test_real_footprint_and_smac_hybrid_planning` verified runtime `/local_costmap/published_footprint` vertices at exact `[(0.4, 0.3), (0.4, -0.3), (-0.4, -0.3), (-0.4, 0.3)]` (`0.8 m × 0.6 m`).
- **Turning radius clarification:** Separated configured parameter (`minimum_turning_radius: 1.2`), `SmacPlannerHybrid` `DUBIN` kinematic model, and empirical 3-point Menger curvature radius (`smooth_path: true`, `0.25 m` chord sampling; test asserts `>= 1.15 m` for discretization tolerance while printing both configured and empirically measured values).

### 5. Module A Baseline Terminal Stdout/Stderr Re-Verification
- Re-ran unmodified `mock_sensors.py` alongside `ros2 run robot_localization ekf_node --ros-args --params-file ekf_buggy.yaml` for `5 s` capturing stdout and stderr separately: `STDOUT = 0 bytes`, `STDERR = 71 bytes` (`[rclcpp]: signal_handler(SIGINT/SIGTERM)` only).
- Recorded literal conclusion: *"No EKF terminal warning was emitted during this run; the observed failures were captured through TF diagnostics and EKF debug output."*
