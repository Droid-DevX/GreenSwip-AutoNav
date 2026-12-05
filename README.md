# GreenSwip AutoNav

ROS 2 Humble autonomous mobility stack implementing EKF localization conditioning, vision-to-control safety supervision, and Ackermann-constrained Nav2 planning and waypoint execution for a **0.8 m × 0.6 m** ground vehicle (`1.2 m` minimum turning radius).

Developed for the **GreenSwip (Revati Technologies Pvt. Ltd.)** Robotics Software & AI technical assignment.

---

## 1. Project Overview

GreenSwip AutoNav breaks the mobile robot software stack into three independent, testable ROS 2 Humble subsystems:

- **Module A — Localization & TF Fusion:** Conditions unpopulated diagonal covariances from synthetic wheel odometry and IMU topics and fuses them at `30 Hz` via `robot_localization` (`ekf_node`) across a complete `odom -> base_footprint -> base_link -> imu_link` TF tree.
- **Module B — Perception-to-Control & Safety:** Tracks a green target centroid in BGR/HSV frames with true zero-steering deadband, deadband-adjusted PD + EMA steering damping, and curvature-coupled forward speed reduction on `/cmd_vel`, guarded by `/manual_override`, video EOF safety lock, and a `<0.5 s` monotonic stall watchdog (`0.25 s` timeout).
- **Module C — Nav2 Ackermann Planning & Waypoint Commander:** Configures real Nav2 Humble (`SmacPlannerHybrid` Dubin planner with `1.2 m` minimum turning radius, `RegulatedPurePursuitController` with in-place rotation disabled, and exact `0.8 m × 0.6 m` rectangular footprint with `footprint_padding: 0.0`) alongside a `BasicNavigator` (`followWaypoints`) three-waypoint mission with `/pause_nav` interrupt handler, compatible with **both** the supplied `resources/mock_nav2_server.py` and the extended `src/navigation/mock_nav2_server.py`.

## 2. Assignment Objectives & Starter File Compliance

1. **Diagnose and fix EKF localization failures** (`ekf_buggy.yaml`) without modifying the supplied `mock_sensors.py` source.
2. **Convert an OpenCV color-mask starter** (`Vision_control_starter.py`) into a damped controller with true center deadband, `/manual_override`, EOF stop, and `<0.5 s` camera-stall watchdog.
3. **Configure Nav2 for a non-holonomic Ackermann chassis** (`0.8 m × 0.6 m`, `R_min = 1.2 m`, unknown-space traversal disabled) and implement `BasicNavigator` 3-waypoint execution with immediate `/pause_nav` cancellation compatible with `mock_nav2_server.py`.

All supplied starter assets at the workspace root remain preserved for reference/traceability (`mock_sensors.py` and `sample_path.mp4` are used directly at runtime), mapped as follows:

| Original Starter | Role / Status | Completed Implementation | Primary Verification |
| --- | --- | --- | --- |
| `ekf_buggy.yaml` | Preserved buggy baseline | `config/ekf_corrected.yaml` + `src/localization/sensor_covariance_adapter.py` | `src/localization/test_module_a_localization.py` (`7/7 PASS`) |
| `mock_sensors.py` | Executed directly at runtime | Unmodified sensor source + `launch/module_a_localization.launch.py` | Live `ros2 launch` + Module A suite |
| `Vision_control_starter.py` | Preserved untouched starter stub | `src/perception/vision_control_node.py` | `src/perception/test_module_b.py` (`9/9 OK`) |
| `nav2_commander_task.py` | Preserved untouched starter stub | `src/navigation/nav2_commander_task.py` (`FollowWaypoints`) | `src/navigation/test_module_c.py` (`12/12 OK`) |
| `nav2_params_snippet.yaml` | Preserved untouched starter snippet | `config/nav2_params.yaml` (`0.8×0.6 m`, `padding: 0.0`, `1.2 m` Dubin) | Live Nav2 Humble servers + `test_module_c.py` |
| `resources/mock_nav2_server.py` | Late-arriving supplied mock (5-line `MultiThreadedExecutor` + `ReentrantCallbackGroup` cancel-unblocking fix documented in `DEBUG_LOG.md`) | Compatible directly via `FollowWaypoints`, plus extended `src/navigation/mock_nav2_server.py` for launch/RViz | Live subprocess tests `test_13` & `test_14` + `module_c_navigation.launch.py` |

## 3. System Architecture

The three modules run independently on ROS 2 Humble rather than inside a single closed-loop physics simulator:

```text
Module A:
  mock_sensors.py ──(/wheel/odom, /imu/data, TF base_footprint->base_link)
        └──► sensor_covariance_adapter.py ──(/wheel/odom/conditioned, /imu/data/conditioned)
        └──► ekf_filter_node (config/ekf_corrected.yaml) ──► /odometry/filtered + TF (odom->base_footprint)
  static_transform_publisher ──► TF (base_link->imu_link)

Module B:
  sample_path.mp4 ──► vision_control_node.py ◄── /manual_override (std_msgs/msg/Bool)
                            │
                            └──► /cmd_vel (geometry_msgs/msg/Twist)

Module C (Three Compatible Verification Modes):
  [1] Real Nav2 Planner Demo (launch/module_c_nav2_planner_demo.launch.py):
        map_server (config/test_map.yaml) + planner_server (SmacPlannerHybrid)
        + controller_server (RegulatedPurePursuitController) + lifecycle_manager + RViz2
  [2] Supplied Official Mock + Commander:
        resources/mock_nav2_server.py --ros-args -p params_file:=config/nav2_params.yaml
        ◄──► src/navigation/nav2_commander_task.py (BasicNavigator.followWaypoints + /pause_nav)
  [3] Extended Mock Mission Launch (launch/module_c_navigation.launch.py):
        src/navigation/mock_nav2_server.py + nav2_commander_task.py (+ optional use_rviz:=true)
```

## 4. Repository Directory Structure

```text
.
├── .gitignore
├── DEBUG_LOG.md                              # Mandatory AI debugging log, baseline evidence & audit trail
├── README.md                                 # Project overview, architecture, usage, and verification
├── ROS2_EXECUTION_AND_VALIDATION_GUIDE.md    # Extended ROS 2 Autonomy Stack execution & validation manual
├── requirements.txt                          # Python runtime/test dependencies
├── ekf_buggy.yaml                            # [Supplied, unmodified] Baseline buggy EKF configuration
├── mock_sensors.py                           # [Supplied, unmodified] Synthetic 20 Hz odom + IMU publisher
├── nav2_commander_task.py                    # [Supplied, unmodified] Original commander starter stub
├── nav2_params_snippet.yaml                  # [Supplied, unmodified] Original Nav2 parameter starter snippet
├── sample_path.mp4                           # [Supplied, unmodified] Test video (640x480, 30 FPS, 15.0 s)
├── Vision_control_starter.py                 # [Supplied, unmodified] Original vision starter script
├── config/
│   ├── ekf_corrected.yaml                    # Corrected 30 Hz EKF config (world_frame: odom)
│   ├── nav2_module_c.rviz                    # RViz2 profile (/map, costmaps, footprint, /plan, pose, markers)
│   ├── nav2_params.yaml                      # Full Nav2 Humble Ackermann & costmap configuration
│   ├── test_map.pgm                          # Static 400x400 occupancy map (free / occupied / unknown)
│   └── test_map.yaml                         # Map metadata consumed by nav2_map_server
├── resources/
│   └── mock_nav2_server.py                   # Supplied FollowWaypoints mock server (minimal executor fix)
├── launch/
│   ├── module_a_localization.launch.py       # Module A stack (sensors + adapter + static TF + EKF)
│   ├── module_b_perception.launch.py         # Module B vision_control_node + sample_path.mp4
│   ├── module_c_nav2_planner_demo.launch.py  # Real Nav2 servers + static TFs + RViz2
│   └── module_c_navigation.launch.py         # Extended mock Nav2 server + 3-waypoint commander (+ use_rviz)
├── src/
│   ├── localization/
│   │   ├── sensor_covariance_adapter.py      # Populates missing diagonal covariances non-destructively
│   │   └── test_module_a_localization.py     # Module A automated validation suite (7 checks)
│   ├── perception/
│   │   ├── vision_control_node.py            # HSV tracker, true-deadband PD, /manual_override, 0.25 s watchdog
│   │   └── test_module_b.py                  # Module B unit + ROS 2 integration test suite (9 tests)
│   └── navigation/
│       ├── mock_nav2_server.py               # Extended mock (FollowWaypoints, NavigateToPose, lifecycle, pose/footprint)
│       ├── nav2_commander_task.py            # BasicNavigator FollowWaypoints mission + bounded cancel + /pause_nav
│       └── test_module_c.py                  # Module C config + real Nav2 + supplied/extended mock tests (12 tests)
├── evidence/                                 # Curated test logs, validation outputs, and corrected TF diagram
└── logs/                                     # Baseline diagnostic logs and pre-fix TF diagram
```

## 5. Ubuntu & ROS 2 Humble Prerequisites

Tested on **Ubuntu 22.04.5 LTS**, **ROS 2 Humble**, and **Python 3.10.12**.

Required ROS 2 Humble packages:
- `rclpy`, `robot_localization`, `nav2_bringup`, `nav2_simple_commander`, `nav2_planner`, `nav2_controller`, `nav2_map_server`, `nav2_lifecycle_manager`, `nav2_smac_planner`, `nav2_regulated_pure_pursuit_controller`, `rviz2`, `tf2_ros`, `tf2_tools`.

## 6. Python Dependencies

See [`requirements.txt`](requirements.txt):
- `numpy<2`
- `opencv-python>=4.5.4`
- `PyYAML>=6.0`

> **NumPy ABI Note:** ROS 2 Humble compiled Python bindings (such as `cv_bridge`) target NumPy 1.x and raise `AttributeError: _ARRAY_API not found` under NumPy 2.x. `src/perception/vision_control_node.py` uses OpenCV (`cv2`) directly without `cv_bridge`; pinning `numpy<2` keeps clean environments compatible.

## 7. Installation & Setup

```bash
git clone https://github.com/Droid-DevX/GreenSwip-AutoNav.git
cd GreenSwip-AutoNav

sudo apt update && sudo apt install -y \
  ros-humble-robot-localization \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-simple-commander \
  ros-humble-rviz2 \
  ros-humble-tf2-ros \
  ros-humble-tf2-tools

python3 -m pip install -r requirements.txt
```

Source ROS 2 Humble from the repository root in **every** terminal before running any launch or test command:

```bash
source /opt/ros/humble/setup.bash
```

*(Run Modules A, B, and C one at a time so nodes, TF trees, and RViz2 windows do not conflict.)*

---

## 8. Module A — Localization Execution & Verification

`launch/module_a_localization.launch.py` starts `mock_sensors.py`, `src/localization/sensor_covariance_adapter.py`, `tf2_ros/static_transform_publisher` (`base_link -> imu_link`), and `robot_localization/ekf_node` (`config/ekf_corrected.yaml`).

1. **Terminal 1 — Launch Module A:**
   ```bash
   ros2 launch launch/module_a_localization.launch.py
   ```
2. **Terminal 2 — Open RViz2 with `Fixed Frame = odom`:**
   ```bash
   rviz2 -f odom
   ```
   Add **TF** and **By topic → `/odometry/filtered` → Odometry** (`Keep: 100`).
3. **Terminal 3 — Verify topics, EKF rate, TF tree, and diagnostics:**
   ```bash
   ros2 topic hz /odometry/filtered
   ros2 topic echo /diagnostics --once
   ros2 run tf2_ros tf2_echo odom base_footprint
   ros2 run tf2_ros tf2_echo base_footprint imu_link
   ```

- **Baseline Note (`ekf_buggy.yaml`):** Re-running `mock_sensors.py` + `ekf_node --ros-args --params-file ekf_buggy.yaml` with separate stdout/stderr capture confirmed: *"No EKF terminal warning was emitted during this run; the observed failures were captured through TF diagnostics and EKF debug output"* (`logs/baseline_diagnostics.log`, `logs/baseline_diagnostics_topic.log`, `logs/baseline_ekf_debug_excerpt.log`).
- **Expected corrected output:** `/odometry/filtered` at `~30.0 Hz`, complete TF chain `odom -> base_footprint -> base_link -> imu_link` (`[0.000, 0.000, 0.150]`), `0` sensor timeouts, and `OK` status on `/diagnostics`.
- **Shutdown:** Close RViz2, stop Terminal 3 (`Ctrl+C`), then stop Terminal 1 (`Ctrl+C`).

---

## 9. Module B — Perception-to-Control Execution & Verification

`launch/module_b_perception.launch.py` runs `src/perception/vision_control_node.py` using `sample_path.mp4` (`640×480`, `30 FPS`, `450` frames, `15.0 s`) and publishes `/cmd_vel` (`geometry_msgs/msg/Twist`).

> **GUI & Timing Note:** `vision_control_node.py` has no OpenCV `cv2.imshow` window or annotated debug image topic. Because `sample_path.mp4` ends in `15.0 s` at `30 Hz`, always start the typed `/cmd_vel` listener **before** launching the node.

1. **Terminal 1 — Start `/cmd_vel` listener FIRST:**
   ```bash
   ros2 topic echo /cmd_vel geometry_msgs/msg/Twist
   ```
2. **Optional Terminal 4 — View `sample_path.mp4` visually:**
   ```bash
   ffplay -autoexit sample_path.mp4
   ```
3. **Terminal 2 — Launch Module B (standard 15 s playback):**
   ```bash
   ros2 launch launch/module_b_perception.launch.py
   ```
   **Slow-playback demo mode (45 s window to observe deadband, sharp-turn slowdown, and `/manual_override` clearly without editing source):**
   ```bash
   python3 -B src/perception/vision_control_node.py --ros-args -p frame_rate_hz:=10.0
   ```

### Recommended Demonstration Video Sequence (`sample_path.mp4`)

Inspection of all `450` frames of `sample_path.mp4` under `SteeringSpeedController` confirms it already contains every required regime (no synthetic replacement video needed):

| Video Timestamp (`30 Hz` / `10 Hz` slow) | Frame Range | Behavior on `/cmd_vel` |
| --- | --- | --- |
| `0.00–3.63 s` (`0–10.9 s`) | `0..109` | Left curve tracking (`linear.x` reduces to `0.165 m/s`, `angular.z` up to `+0.630 rad/s`) |
| `3.73–7.67 s` (`11.2–23.0 s`) | `112..230` | **Straight deadband:** literal `angular.z: 0.0`, `linear.x: 0.500 m/s` |
| `7.70–11.23 s` (`23.1–33.7 s`) | `231..337` | **Sharp right turn:** `linear.x` drops to `0.075 m/s`, `angular.z` clamps at `-0.800 rad/s` *(trigger `/manual_override` `true` → immediate `(0.0, 0.0)`, then `false` → resumes tracking)* |
| `11.43–13.97 s` (`34.3–41.9 s`) | `343..419` | Left curve recovery (`linear.x` `~0.110 m/s`, `angular.z` up to `+0.734 rad/s`) |
| `14.07–15.00 s` (`42.2–45.0 s`) | `422..449` + EOF | Near-center deadband (`angular.z: 0.0`) followed by **EOF safety stop** `(0.0, 0.0)` |

---

## 10. Manual Override, Video EOF & Watchdog Testing

While Module B is still playing (use Terminal 3):

1. **Engage override (`True`):**
   ```bash
   ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
   ```
   Logs `Manual override ENGAGED: published immediate zero Twist.`; `/cmd_vel` immediately drops to `linear.x: 0.0`, `angular.z: 0.0` and stays zero.
2. **Release override (`False`):**
   ```bash
   ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
   ```
   Logs `Manual override RELEASED...` and resumes autonomous tracking until EOF.
3. **Video EOF stop:** At EOF, `vision_control_node.py` logs `Video stream reached EOF; publishing zero Twist.` and holds `(0.0, 0.0)`.
4. **Camera-stall watchdog (`0.25 s` timeout, `0.02 s` timer period):** After stopping Terminal 1 and Terminal 2 (`Ctrl+C`) so no live `/cmd_vel` publisher remains active, run:
   ```bash
   python3 -B src/perception/test_module_b.py -k test_10_camera_watchdog_timeout_under_0_5s
   ```
   Measures stall stop latency `~0.27 s` (`< 0.35 s` target margin, strictly `< 0.5 s`).

---

## 11. Module C — Real Nav2 Planner & Controller Demonstration

Uses **`launch/module_c_nav2_planner_demo.launch.py`** (`map_server` with `config/test_map.yaml`, `planner_server`, `controller_server`, `lifecycle_manager`, static `map -> odom -> base_footprint` TFs, and RViz2).

1. **Terminal 1 — Launch real Nav2 servers + RViz2:**
   ```bash
   ros2 launch launch/module_c_nav2_planner_demo.launch.py
   ```
   Wait for `[lifecycle_manager_navigation]: Managed nodes are active`.
2. **Terminal 2 — Inspect exact rectangular footprint & test `SmacPlannerHybrid`:**
   - **Check runtime footprint (`0.8 m × 0.6 m`, `footprint_padding: 0.0` → `(±0.4, ±0.3)`):**
     ```bash
     ros2 topic echo /local_costmap/published_footprint --once
     ```
   - **Plan feasible obstacle-avoiding Dubin path (`(1.0, 2.0) -> (8.0, 2.0)`):**
     ```bash
     ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{use_start: true, start: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}, goal: {header: {frame_id: map}, pose: {position: {x: 8.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}}"
     ```
   - **Verify unknown-space traversal disabled (`allow_unknown: false`, target `(15.0, 15.0)`):**
     ```bash
     ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{use_start: true, start: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}, goal: {header: {frame_id: map}, pose: {position: {x: 15.0, y: 15.0, z: 0.0}, orientation: {w: 1.0}}}}"
     ```
   *(Configured planner `minimum_turning_radius` is `1.2 m` (`DUBIN`); empirical Menger curvature radius on the `smooth_path: true` output measured `1.200 m` at `0.25 m` chord sampling in `test_module_c.py`.)*
3. **Shutdown:** Close RViz2 and `Ctrl+C` Terminal 1 before running the waypoint mock mission.

---

## 12. Module C — Waypoint Commander Demonstration

The completed commander in `src/navigation/nav2_commander_task.py` uses `BasicNavigator.followWaypoints(waypoints)` (`/follow_waypoints`), waits cleanly for server availability (without depending on `bt_navigator/get_state`), dispatches 3 map-frame waypoints `(2.5, 0.0)`, `(5.0, 2.0)`, `(2.0, 4.0)`, and applies a bounded `3.0 s` monotonic cancellation timeout.

- **Option A — Against Supplied Mock (`resources/mock_nav2_server.py`):**
  - **Terminal 1:**
    ```bash
    python3 -B resources/mock_nav2_server.py --ros-args -p params_file:=config/nav2_params.yaml
    ```
  - **Terminal 2:**
    ```bash
    python3 -B src/navigation/nav2_commander_task.py
    ```
  - **Optional RViz2 (Terminal 3):** `rviz2 -d config/nav2_module_c.rviz`

- **Option B — Extended Launch with Integrated RViz2 Profile (`launch/module_c_navigation.launch.py`):**
  ```bash
  ros2 launch launch/module_c_navigation.launch.py use_rviz:=true
  ```
  Displays `/simulated_nav_pose`, exact `0.8 m × 0.6 m` `/local_costmap/published_footprint`, and labeled `WP 1`–`WP 3` markers (`mission_waypoints` / `mission_waypoint_labels`). Neither mock simulates closed-loop Ackermann dynamics.

## 13. Pause Navigation Demonstration (`/pause_nav`)

1. Start Option A (Terminal 1 + Terminal 2) or Option B (`ros2 launch launch/module_c_navigation.launch.py use_rviz:=true`).
2. Once `Following 3 goals....` / waypoint 1 motion begins, run in a separate terminal:
   ```bash
   ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
   ```
- **Expected output:** Commander cancels `/follow_waypoints` cleanly (`TaskResult.CANCELED`, `waypoints_completed=1/3`), simulated pose & footprint freeze immediately (`0.000000 m` post-cancel drift), waypoints 2 and 3 never complete, and the process exits cleanly within the bounded `3.0 s` cancellation window.

---

## 14. Automated Tests

Ensure no live Module A/B/C processes are active, source ROS 2 Humble, and run from the repository root:

```bash
python3 -B src/localization/test_module_a_localization.py --self-contained
python3 -B src/perception/test_module_b.py
python3 -B src/navigation/test_module_c.py
```

| Suite | Scope Covered |
| --- | --- |
| Module A (`src/localization/test_module_a_localization.py`) | 7 checks: topic discovery & types, positive covariances, `30 Hz` `/odometry/filtered` continuity, TF chain, EKF diagnostics (`7/7 PASS`) |
| Module B (`src/perception/test_module_b.py`) | 9 tests: green target detection, centroid, true zero-steering deadband (`0.0`, ±err, 1-px wobble, sequential near-center, boundary continuity), L/R steering, clamp, turn slowdown, `/manual_override`, `0.25 s` watchdog (`~0.27 s` latency), EOF stop (`9/9 OK`) |
| Module C (`src/navigation/test_module_c.py`) | 12 tests: `nav2_params.yaml` (`padding == 0.0`), live Nav2 exact `0.8×0.6 m` footprint & `SmacPlannerHybrid` planning (`DUBIN`, `allow_unknown: false`, empirical curvature), `FollowWaypoints` mission & freeze (`MockNav2Server`), bounded cancel timeout on unresponsive server (`test_12`), live subprocess compatibility & pause freeze on supplied `resources/mock_nav2_server.py` (`test_13`, `test_14`) (`12/12 OK`) |

## 15. Expected Outputs Summary

- **Module A:** `/odometry/filtered` at `~30.0 Hz`, complete `odom -> base_footprint -> base_link -> imu_link` TF chain, `OK` EKF diagnostics.
- **Module B:** True `angular.z == 0.0` inside deadband, speed slowdown on sharp turns (`0.075–0.50 m/s`), immediate `(0.0, 0.0)` on `/manual_override=True` and EOF, `<0.35 s` (`~0.27 s`) stall watchdog stop.
- **Module C:** Real Nav2 publishes exact `(±0.4, ±0.3)` (`0.8 m × 0.6 m`) footprint and plans obstacle-avoiding Dubin `/plan` (`99` poses) while rejecting `(15.0, 15.0)` unknown space; both supplied and custom mock servers complete 3 waypoints or freeze cleanly on `/pause_nav=True` without hanging.

## 16. Known Limitations

- **No physical robot or Gazebo dynamics:** Module A uses synthetic `mock_sensors.py`, Module B processes `sample_path.mp4`, and both `resources/mock_nav2_server.py` (exponential approach interpolation) and `src/navigation/mock_nav2_server.py` (linear waypoint interpolation) approximate motion without closed-loop Ackermann dynamics under `RegulatedPurePursuitController`.
- **No mid-mission resume on `/pause_nav`:** `PauseInterruptMonitor` latches cancellation and exits the mission cleanly so unvisited waypoints cannot run unintentionally.
- **No OpenCV GUI / debug image topic inside Module B:** View `sample_path.mp4` with `ffplay` alongside `/cmd_vel` if visual correlation is needed.
- **Module A runs in `odom` world frame:** `map -> odom` static TF is provided only inside `module_c_nav2_planner_demo.launch.py` (no AMCL or SLAM node is included).
- **Root starter stubs vs. structured `src/` implementations:** Root stubs (`Vision_control_starter.py`, `nav2_commander_task.py`, `nav2_params_snippet.yaml`) remain untouched per original-file preservation; completed solutions reside under `src/` and `config/` (mapped in Section 2).

## Verification Evidence

- Baseline localization diagnostics & pre-fix TF diagram: [`logs/`](logs/)
- Curated test outputs & corrected TF diagram: [`evidence/`](evidence/)
- Detailed debugging log & AI audit trail: [`DEBUG_LOG.md`](DEBUG_LOG.md)
- Extended execution & validation manual: [`ROS2_EXECUTION_AND_VALIDATION_GUIDE.md`](ROS2_EXECUTION_AND_VALIDATION_GUIDE.md)
