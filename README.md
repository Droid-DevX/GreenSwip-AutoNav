# GreenSwip AutoNav

ROS 2 Humble autonomous mobility stack implementing EKF localization conditioning, vision-to-control safety supervision, and Ackermann-constrained Nav2 planning and waypoint execution for a **0.8 m × 0.6 m** ground vehicle (`1.2 m` minimum turning radius).

Developed for the **GreenSwip (Revati Technologies Pvt. Ltd.)** Robotics Software & AI technical assignment.

---

## 1. Project Overview

GreenSwip AutoNav breaks the mobile robot software stack into three independent, testable ROS 2 Humble subsystems:

- **Module A — Localization & TF Fusion:** Conditions unpopulated diagonal covariances from synthetic wheel odometry and IMU topics and fuses them at `30 Hz` via `robot_localization` (`ekf_node`) across a complete `odom -> base_footprint -> base_link -> imu_link` TF tree.
- **Module B — Perception-to-Control & Safety:** Tracks a green target centroid in BGR/HSV frames with deadbanded PD + EMA steering damping and curvature-coupled forward speed reduction on `/cmd_vel`, guarded by `/manual_override`, video EOF safety lock, and a `<0.5 s` monotonic stall watchdog.
- **Module C — Nav2 Ackermann Planning & Waypoint Commander:** Configures real Nav2 Humble (`SmacPlannerHybrid` Dubin planner with `1.2 m` minimum turning radius, `RegulatedPurePursuitController` with in-place rotation disabled, and padded `0.8 m × 0.6 m` rectangular footprint) alongside a `BasicNavigator` three-waypoint mission, `/pause_nav` interrupt handler, and RViz2-enabled mock action server.

## 2. Assignment Objectives

1. **Diagnose and fix EKF localization failures** (`ekf_buggy.yaml`) without modifying the supplied `mock_sensors.py` source.
2. **Convert an OpenCV color-mask starter** (`Vision_control_starter.py`) into a damped controller with `/manual_override`, EOF stop, and `<0.5 s` camera-stall watchdog.
3. **Configure Nav2 for a non-holonomic Ackermann chassis** (`0.8 m × 0.6 m`, `R_min = 1.2 m`, unknown-space traversal disabled) and implement sequential `BasicNavigator` waypoint execution with immediate `/pause_nav` cancellation.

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

Module C (Two Separate Launch Modes):
  [1] Real Nav2 Planner Demo (launch/module_c_nav2_planner_demo.launch.py):
        map_server (config/test_map.yaml) + planner_server (SmacPlannerHybrid)
        + controller_server (RegulatedPurePursuitController) + lifecycle_manager + RViz2
  [2] 3-Waypoint Commander Demo (launch/module_c_navigation.launch.py):
        nav2_commander_task.py (BasicNavigator + /pause_nav + /nav2_visual_markers)
        ◄──► mock_nav2_server.py (/navigate_to_pose, /simulated_nav_pose, /local_costmap/published_footprint)
```

## 4. Repository Structure

```text
.
├── .gitignore
├── ROS2_EXECUTION_AND_VALIDATION_GUIDE.md    # ROS 2 Autonomy Stack execution & validation manual
├── README.md                                 # Project overview, architecture, usage, and verification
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
│   └── mock_nav2_server.py                   # [Supplied, unmodified] Late-arriving FollowWaypoints starter
├── launch/
│   ├── module_a_localization.launch.py       # Module A stack (sensors + adapter + static TF + EKF)
│   ├── module_b_perception.launch.py         # Module B vision_control_node + sample_path.mp4
│   ├── module_c_nav2_planner_demo.launch.py  # Real Nav2 servers + static TFs + RViz2
│   └── module_c_navigation.launch.py         # Mock Nav2 server + 3-waypoint commander (+ optional use_rviz)
├── src/
│   ├── localization/
│   │   ├── sensor_covariance_adapter.py      # Populates missing diagonal covariances non-destructively
│   │   └── test_module_a_localization.py     # Module A automated validation suite (7 checks)
│   ├── perception/
│   │   ├── vision_control_node.py            # HSV tracker, damped controller, /manual_override, watchdog
│   │   └── test_module_b.py                  # Module B unit + ROS 2 integration test suite (9 tests)
│   └── navigation/
│       ├── mock_nav2_server.py               # Mock NavigateToPose/FollowWaypoints + simulated pose/footprint
│       ├── nav2_commander_task.py            # BasicNavigator 3-waypoint mission + /pause_nav + markers
│       └── test_module_c.py                  # Module C config + real Nav2 + mock mission test suite (9 tests)
├── evidence/                                 # Curated test logs, validation outputs, and corrected TF diagram
└── logs/                                     # Baseline diagnostic logs and pre-fix TF diagram
```

## 5. Ubuntu & ROS 2 Humble Prerequisites

Tested on **Ubuntu 22.04.5 LTS**, **ROS 2 Humble**, and **Python 3.10.12**.

Required ROS 2 Humble packages:
- `rclpy`
- `robot_localization`
- `nav2_bringup`
- `nav2_simple_commander`
- `nav2_planner`
- `nav2_controller`
- `nav2_map_server`
- `nav2_lifecycle_manager`
- `nav2_smac_planner`
- `nav2_regulated_pure_pursuit_controller`
- `rviz2`
- `tf2_ros`
- `tf2_tools`

## 6. Python Dependencies

See [`requirements.txt`](requirements.txt):
- `numpy<2`
- `opencv-python>=4.5.4`
- `PyYAML>=6.0`

> **NumPy ABI Note:** ROS 2 Humble compiled Python bindings (such as `cv_bridge`) target NumPy 1.x and fail with `AttributeError: _ARRAY_API not found` if NumPy 2.x is installed globally. `src/perception/vision_control_node.py` uses OpenCV (`cv2`) directly without `cv_bridge`; pinning `numpy<2` prevents ABI conflicts on clean environments.

## 7. Installation & Setup

```bash
git clone <your-repo-url> greenswip-autonav
cd greenswip-autonav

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
   In RViz2, add **TF** and **By topic → `/odometry/filtered` → Odometry** (`Keep: 100`).

3. **Terminal 3 — Verify topics, EKF rate, TF tree, and diagnostics:**
   ```bash
   ros2 topic hz /odometry/filtered
   ros2 topic echo /diagnostics --once
   ros2 run tf2_ros tf2_echo odom base_footprint
   ros2 run tf2_ros tf2_echo base_footprint imu_link
   ```

- **Expected outputs:**
  - Raw topics (`/wheel/odom`, `/imu/data`) and conditioned topics (`/wheel/odom/conditioned`, `/imu/data/conditioned`) run at `20 Hz` with positive diagonal covariances.
  - `/odometry/filtered` publishes at `~30.0 Hz` (`odom -> base_footprint`).
  - `base_footprint -> base_link` (`z = 0.150 m`, from `mock_sensors.py`) and `base_link -> imu_link` (`identity`) resolve continuously (`base_footprint -> imu_link = [0.000, 0.000, 0.150]`).
  - `/diagnostics` reports `ekf_filter_node: Filter diagnostic updater` at `OK` (`"The robot_localization state estimation node appears to be functioning properly."`).
- **Shutdown:** Close RViz2, stop Terminal 3 (`Ctrl+C`), then stop Terminal 1 (`Ctrl+C`).

---

## 9. Module B — Perception-to-Control Execution & Verification

`launch/module_b_perception.launch.py` runs `src/perception/vision_control_node.py` using `sample_path.mp4` (`640×480`, `30 FPS`, `15.0 s`) and publishes `/cmd_vel` (`geometry_msgs/msg/Twist`).

> **GUI & Listener Timing Note:** `vision_control_node.py` does **not** open an OpenCV display window or publish an annotated debug image topic. Because `sample_path.mp4` finishes in `15.0 s` at `30 Hz`, always start the typed `/cmd_vel` listener **before** starting the perception node.

1. **Terminal 1 — Start `/cmd_vel` listener FIRST (include message type so it waits before the publisher starts):**
   ```bash
   ros2 topic echo /cmd_vel geometry_msgs/msg/Twist
   ```

2. **Optional Terminal 4 — View `sample_path.mp4` alongside `/cmd_vel` output:**
   ```bash
   ffplay -autoexit sample_path.mp4
   ```

3. **Terminal 2 — Launch Module B (standard 15 s playback):**
   ```bash
   ros2 launch launch/module_b_perception.launch.py
   ```
   **Reliable slow-playback option (45 s window to inspect non-zero tracking and test overrides comfortably without editing source):**
   ```bash
   python3 -B src/perception/vision_control_node.py --ros-args -p frame_rate_hz:=10.0
   ```

## 10. Manual Override, Video EOF & Watchdog Testing

While Module B is still playing (use Terminal 3):

1. **Engage manual override (`True`):**
   ```bash
   ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
   ```
   - Terminal 2 logs `Manual override ENGAGED: published immediate zero Twist.` and Terminal 1 immediately outputs `linear.x: 0.0`, `angular.z: 0.0`.
2. **Release manual override (`False`):**
   ```bash
   ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
   ```
   - Terminal 2 logs `Manual override RELEASED...` and Terminal 1 resumes autonomous tracking `Twist` commands if `sample_path.mp4` has not finished.
3. **Video EOF safety stop:** When `sample_path.mp4` ends, `vision_control_node.py` sets `_stream_ended = True`, logs `Video stream reached EOF; publishing zero Twist.`, and keeps `/cmd_vel` at `(0.0, 0.0)`.
4. **Camera-stall watchdog (`<0.5 s`):** On live streams where frames stall without file EOF (`CAP_PROP_FRAME_COUNT == 0`), `_watchdog_callback` checks monotonic elapsed time every `0.05 s` and trips at `watchdog_timeout_sec = 0.4 s`, halting `/cmd_vel`. After stopping Terminal 1 and Terminal 2 (`Ctrl+C`), verify the isolated watchdog test:
   ```bash
   python3 -B src/perception/test_module_b.py -k test_10_camera_watchdog_timeout_under_0_5s
   ```
   *(Ensure no previous `vision_control_node` instance is still running on the same `ROS_DOMAIN_ID`, otherwise its post-EOF `Twist(0.0, 0.0)` messages pollute `/cmd_vel` during the test.)*

---

## 11. Module C — Real Nav2 Planner & Controller Demonstration

Uses **`launch/module_c_nav2_planner_demo.launch.py`** (`map_server` with `config/test_map.yaml`, `planner_server`, `controller_server`, `lifecycle_manager`, static `map -> odom -> base_footprint` TFs, and RViz2). This launches real Nav2 planning/costmap servers without waypoint execution.

1. **Terminal 1 — Launch real Nav2 servers + RViz2:**
   ```bash
   ros2 launch launch/module_c_nav2_planner_demo.launch.py
   ```
   Wait for `[lifecycle_manager_navigation]: Managed nodes are active`.

2. **Terminal 2 — Inspect rectangular footprint and run `SmacPlannerHybrid` planning:**
   - **Check padded footprint (`0.8 m × 0.6 m` + `0.01 m` padding = `(±0.41, ±0.31)`):**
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

3. **Shutdown:** Close RViz2 and press `Ctrl+C` in Terminal 1 before starting the mock waypoint mission.

---

## 12. Module C — Waypoint Commander & RViz2 Demonstration

Uses **`launch/module_c_navigation.launch.py`**, which starts `src/navigation/mock_nav2_server.py` and `src/navigation/nav2_commander_task.py` (3 sequential `goToPose()` goals in `map`: `(2.5, 0.0)`, `(5.0, 2.0)`, `(2.0, 4.0)`). This mock server performs linear waypoint interpolation for action-server and RViz2 verification—it does **not** simulate closed-loop Ackermann dynamics.

- **Full 3-waypoint run with RViz2 (`config/nav2_module_c.rviz`):**
  ```bash
  ros2 launch launch/module_c_navigation.launch.py use_rviz:=true
  ```
  - **Expected output:** RViz2 displays the simulated pose arrow (`/simulated_nav_pose`), `0.82 m × 0.62 m` padded rectangular footprint (`/local_costmap/published_footprint`), and markers `WP 1`, `WP 2`, `WP 3` (`/nav2_visual_markers`) transitioning cyan → amber → green; commander exits with `Mission finished: result=TaskResult.SUCCEEDED, waypoints_dispatched=3/3`. Close RViz2 and `Ctrl+C` Terminal 1 when done.

## 13. Pause Navigation Demonstration (`/pause_nav`)

Run as a fresh launch after stopping any previous Module C nodes:

1. **Terminal 2 — Monitor simulated pose numerically (start first):**
   ```bash
   ros2 topic echo /simulated_nav_pose geometry_msgs/msg/PoseStamped
   ```
2. **Terminal 1 — Launch Module C mock mission with RViz2:**
   ```bash
   ros2 launch launch/module_c_navigation.launch.py use_rviz:=true
   ```
3. **Terminal 3 — Publish `/pause_nav=True` immediately once Terminal 1 logs `Dispatching waypoint 1/3`:**
   ```bash
   ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
   ```
- **Expected output:** Terminal 1 logs `Pause requested on /pause_nav=True! Cancelling active navigation task.`, `NavigateToPose goal canceled; simulated pose frozen.`, and `Mission finished: result=TaskResult.CANCELED, waypoints_dispatched=1/3` (waypoints 2 and 3 are never dispatched). Both RViz2 and Terminal 2 freeze immediately at the canceled pose and footprint, and `WP 1` turns red.
- **Shutdown:** Close RViz2 and press `Ctrl+C` in Terminals 2 and 1.

---

## 14. Automated Tests

Make sure no live Module A/B/C nodes are running, source ROS 2 Humble, and execute sequentially from the repository root (`-B` avoids generating `__pycache__` inside `src/`):

```bash
python3 -B src/localization/test_module_a_localization.py --self-contained
python3 -B src/perception/test_module_b.py
python3 -B src/navigation/test_module_c.py
```

| Suite | Scope Covered |
| --- | --- |
| Module A (`src/localization/test_module_a_localization.py`) | 7 checks: topic discovery & types, positive covariances, `/odometry/filtered` `30 Hz` continuity, TF chain, EKF diagnostics (`7/7 PASS`) |
| Module B (`src/perception/test_module_b.py`) | 9 tests: HSV green detection, centroid, deadband, steering sign/clamp, turn slowdown, `/manual_override`, `<0.5 s` stall watchdog, EOF stop (`9/9 OK`) |
| Module C (`src/navigation/test_module_c.py`) | 9 tests: `nav2_params.yaml` static checks, live Nav2 rectangular footprint & `SmacPlannerHybrid` (`R_min = 1.200 m`), 3-waypoint markers/pose/footprint, `/pause_nav` cancel & freeze (`9/9 OK`) |

## 15. Expected Outputs Summary

- **Module A:** `/odometry/filtered` at `~30.0 Hz`, complete TF chain `odom -> base_footprint -> base_link -> imu_link`, `OK` EKF diagnostics.
- **Module B:** Smooth autonomous `Twist` tracking (`linear.x` in `[0.05, 0.5] m/s`, `|angular.z| <= 0.8 rad/s`), immediate `(0.0, 0.0)` on `/manual_override=True` and EOF, `<0.5 s` watchdog timeout (`~0.42–0.44 s`).
- **Module C:** Real Nav2 planner returns curved Dubin `/plan` avoiding walls (`(8.0, 2.0)`) and rejects unknown space (`(15.0, 15.0)`); mock commander completes 3/3 waypoints or aborts cleanly at 1/3 with frozen pose/footprint on `/pause_nav=True`.

## 16. Known Limitations

- **No physical vehicle or dynamic physics simulator:** Module A uses synthetic `mock_sensors.py`, Module B processes pre-recorded `sample_path.mp4`, and Module C's `mock_nav2_server.py` linearly interpolates waypoint progress rather than executing closed-loop Ackermann driving under `RegulatedPurePursuitController`.
- **No mid-mission resume on `/pause_nav`:** `PauseInterruptMonitor` latches cancellation and aborts the remaining mission cleanly so unvisited waypoints cannot dispatch unintentionally.
- **No OpenCV GUI / debug image topic in Module B:** Inspect `sample_path.mp4` externally with `ffplay` if visual frame correlation is desired.
- **Module A operates in `odom` world frame:** `map -> odom` static TF is provided only inside `module_c_nav2_planner_demo.launch.py` (no AMCL or SLAM node is included).
- **Historical evidence logs vs. latest Module C updates:** Curated logs in [`evidence/`](evidence/) and [`logs/`](logs/) capture earlier verified test/baseline captures; `evidence/module_c_test_results.log` pre-dates the subsequent addition of RViz2 visualization topics (`/simulated_nav_pose`, `/nav2_visual_markers`) to Module C.

## Verification Evidence

- Baseline localization diagnostics & pre-fix TF diagram: [`logs/`](logs/)
- Curated test outputs & corrected TF diagram: [`evidence/`](evidence/)
- ROS 2 Autonomy Stack — Execution & Validation Manual: [`ROS2_EXECUTION_AND_VALIDATION_GUIDE.md`](ROS2_EXECUTION_AND_VALIDATION_GUIDE.md)
