# ROS 2 Autonomy Stack — Execution & Validation Manual

Verified copy-paste execution guide for **GreenSwip AutonomyStack** on **Ubuntu 22.04.5 LTS**, **ROS 2 Humble**, and **Python 3.10.12**. Every command, node name, topic, and parameter below was verified directly against the current workspace.

---

## 1. Initial Setup Commands

Open **3 terminals** (`Terminal 1`, `Terminal 2`, `Terminal 3`). Run these two lines in **every** terminal before running any module:

```bash
cd ~/Robotics/"GreenSwip AutonomyStack"
source /opt/ros/humble/setup.bash
```

Optional environment sanity check (in `Terminal 1`):

```bash
echo "ROS_DISTRO=$ROS_DISTRO" && python3 --version && ros2 node list
```

Expected: `ROS_DISTRO=humble`, `Python 3.10.12`, and empty `ros2 node list`.

### Dependency Status (Verified)
- **ROS 2 Humble packages installed under `/opt/ros/humble`:** `rclpy`, `robot_localization`, `nav2_bringup`, `nav2_simple_commander`, `nav2_planner`, `nav2_controller`, `nav2_map_server`, `nav2_lifecycle_manager`, `nav2_smac_planner`, `nav2_regulated_pure_pursuit_controller`, `rviz2`, `tf2_ros`, `tf2_tools`.
- **Python packages:** `cv2` (`4.13.0`), `numpy` (`2.2.6`), `PyYAML` (`6.0.3`).
- **NumPy 2.x / `cv_bridge` Note:** Importing `cv_bridge` currently fails with `AttributeError: _ARRAY_API not found` because user-site `numpy 2.2.6` shadows system `1.21.5`. None of the project nodes use `cv_bridge`, so **no Python environment change is required**. Only install `numpy<2` if you later add a node using `cv_bridge`.

---

## 2. Module A — Localization, TF Tree & EKF Fusion

`launch/module_a_localization.launch.py` starts all four processes together:
- `mock_sensors.py` (`mock_sensor_publisher`: `/wheel/odom`, `/imu/data` at 20 Hz, static TF `base_footprint -> base_link`)
- `src/localization/sensor_covariance_adapter.py` (`sensor_covariance_adapter`: `/wheel/odom/conditioned`, `/imu/data/conditioned` with positive diagonal covariances)
- `tf2_ros/static_transform_publisher` (`imu_link_static_tf_pub`: `base_link -> imu_link`)
- `robot_localization/ekf_node` (`ekf_filter_node` with `config/ekf_corrected.yaml` at 30 Hz)

### Terminal Order & Commands

1. **Terminal 1 — Launch Module A:**
   ```bash
   ros2 launch launch/module_a_localization.launch.py
   ```
2. **Terminal 2 — Verify topics, frequencies, TF & diagnostics (run one at a time, press `Ctrl+C` between commands):**
   ```bash
   ros2 topic hz /wheel/odom
   ros2 topic hz /imu/data
   ros2 topic hz /wheel/odom/conditioned
   ros2 topic hz /imu/data/conditioned
   ros2 topic hz /odometry/filtered
   ros2 topic echo /diagnostics --once
   ros2 run tf2_ros tf2_echo odom base_footprint
   ros2 run tf2_ros tf2_echo base_footprint imu_link
   ```
3. **Terminal 3 — Visualize TF tree & filtered odometry in RViz2:**
   ```bash
   rviz2
   ```
   In RViz2 GUI:
   - Set **Global Options → Fixed Frame** to `odom`.
   - Click **Add → TF**.
   - Click **Add → By topic → `/odometry/filtered` → Odometry** (set **Keep** to `100`).
4. **Optional TF PDF capture (Terminal 2, saves inside `/tmp` so repo stays clean):**
   ```bash
   (cd /tmp && ros2 run tf2_tools view_frames)
   ```

### Expected Output
- `/wheel/odom`, `/imu/data`, `/wheel/odom/conditioned`, `/imu/data/conditioned`: `~20.0 Hz`.
- `/odometry/filtered`: `~30.0 Hz` (`min: 0.033 s, max: 0.034 s`).
- `tf2_echo odom base_footprint`: yaw advances smoothly by `+0.200 rad/s` (`~11.46 deg/s`).
- `tf2_echo base_footprint imu_link`: `[0.000, 0.000, 0.150]` with identity rotation.
- `/diagnostics`: `level: "\0"`, `"The robot_localization state estimation node appears to be functioning properly."`.
- **Safe Stop:** Close RViz2, then press `Ctrl+C` in Terminal 1.

---

## 3. Module B — Perception-to-Control & Safety

`launch/module_b_perception.launch.py` launches `src/perception/vision_control_node.py` (`vision_control_node`), reading `sample_path.mp4` (`640x480`, `30.0 FPS`, `450` frames, `15.00 s`).
- Publishes: `/cmd_vel` (`geometry_msgs/msg/Twist`)
- Subscribes: `/manual_override` (`std_msgs/msg/Bool`)

### Important Timing Rule for Live Inspection
Because `sample_path.mp4` is **15.0 seconds** long at 30 Hz, **start `ros2 topic echo /cmd_vel` in Terminal 2 FIRST** (so DDS discovery completes before frame `#0` starts), OR use the built-in `frame_rate_hz` parameter override (`python3 src/perception/vision_control_node.py --ros-args -p frame_rate_hz:=10.0` → **45.0 seconds** playback without modifying code!).

### Terminal Order & Commands (Standard 15 s Launch)

1. **Terminal 2 (Start listener FIRST):**
   ```bash
   ros2 topic echo /cmd_vel geometry_msgs/msg/Twist
   ```
2. **Terminal 1 (Start `vision_control_node`):**
   ```bash
   ros2 launch launch/module_b_perception.launch.py
   ```
   *(Alternative 45-second slow playback without modifying source: `python3 src/perception/vision_control_node.py --ros-args -p frame_rate_hz:=10.0`)*
3. **Terminal 3 — Engage Manual Override (`True`):**
   ```bash
   ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
   ```
4. **Terminal 3 — Release Manual Override (`False`):**
   ```bash
   ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
   ```
5. **Observe Video EOF Safety Stop:**
   Let the video finish (~15 s at default 30 Hz). Watch Terminal 1 and Terminal 2.
6. **Verify 0.5-Second Stall Watchdog (Terminal 1, after stopping launch):**
   ```bash
   python3 -B src/perception/test_module_b.py
   ```

### Expected Output
- **Tracking & True Deadband:** Terminal 2 shows non-zero `linear.x` (`0.05`–`0.5` m/s, dropping on sharper turns) and damped `angular.z` (`-0.8` to `+0.8` rad/s), and exact `angular.z: 0.0` when the green target sits inside the center deadband (`3.73–7.67 s` at 30 Hz).
- **Manual Override ON:** Terminal 1 logs `[WARN] [vision_control_node]: Manual override ENGAGED: published immediate zero Twist.`; Terminal 2 immediately prints `linear.x: 0.0, angular.z: 0.0` continuously.
- **Manual Override OFF:** Terminal 1 logs `[INFO] [vision_control_node]: Manual override RELEASED...`; Terminal 2 resumes autonomous tracking if the video has not reached EOF.
- **Video EOF:** Terminal 1 logs `[INFO] [vision_control_node]: Video stream reached EOF; publishing zero Twist.`; Terminal 2 stays at `0.0, 0.0` permanently.
- **Watchdog Test:** `test_10_camera_watchdog_timeout_under_0_5s` uses `watchdog_timeout_sec = 0.25 s` (`0.02 s` timer period), printing `[MEASURED] Watchdog stop latency after last valid frame: ~0.27 s` (`< 0.35 s`, strictly `< 0.5 s`), `Ran 9 tests ... OK`.
- **Safe Stop:** Press `Ctrl+C` in Terminal 2 and Terminal 1.

---

## 4. Module C — Nav2 Configuration, Planning & Commander

Module C supports **both** the supplied mock server (`resources/mock_nav2_server.py`) and the extended `launch/` demos (do not run them simultaneously):

1. **`launch/module_c_nav2_planner_demo.launch.py` (Real Nav2 Humble Servers + RViz2):**
   Runs real `map_server` (`config/test_map.yaml`), `planner_server` (`SmacPlannerHybrid`, `DUBIN`, configured `minimum_turning_radius = 1.2 m`, `allow_unknown: false`), `controller_server` (`RegulatedPurePursuitController`, `use_rotate_to_heading: false`), `lifecycle_manager`, static `map->odom->base_footprint` TFs, and `rviz2 -d config/nav2_module_c.rviz`.
2. **Supplied Mock + Commander (`resources/mock_nav2_server.py` + `src/navigation/nav2_commander_task.py`):**
   Runs `FollowWaypoints` (`follow_waypoints`) with `BasicNavigator.followWaypoints(waypoints)`, publishes `/simulated_nav_pose`, `/local_costmap/published_footprint` (`0.8 m × 0.6 m`), and `/nav2_visual_markers`, and responds to `/pause_nav=True`.
3. **`launch/module_c_navigation.launch.py` (Extended Mock Server + Commander + Optional RViz2):**
   Runs `src/navigation/mock_nav2_server.py` (supports `FollowWaypoints`, `NavigateToPose`, lifecycle `GetState`, linear pose interpolation; **not** closed-loop Ackermann control) and `src/navigation/nav2_commander_task.py`. Pass `use_rviz:=true` to visualize the moving exact `0.8 m × 0.6 m` footprint, simulated pose arrow, and `"WP 1"`–`"WP 3"` status markers in RViz2.

### Part C1 — Real Nav2 Planner, Footprint & RViz2

1. **Terminal 1 (Starts Nav2 servers + RViz2):**
   ```bash
   ros2 launch launch/module_c_nav2_planner_demo.launch.py
   ```
   Wait until Terminal 1 prints `[lifecycle_manager_navigation]: Managed nodes are active`.
2. **Terminal 2 — Inspect exact rectangular footprint:**
   ```bash
   ros2 topic echo /local_costmap/published_footprint --once
   ```
3. **Terminal 2 — Compute a `SmacPlannerHybrid` obstacle-avoiding path (displays orange `/plan` in RViz2):**
   ```bash
   ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{use_start: true, start: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}, goal: {header: {frame_id: map}, pose: {position: {x: 8.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}}"
   ```
4. **Terminal 2 — Verify unknown-space rejection (`allow_unknown: false`, target `(15.0, 15.0)` inside gray unknown zone):**
   ```bash
   ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{use_start: true, start: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}, goal: {header: {frame_id: map}, pose: {position: {x: 15.0, y: 15.0, z: 0.0}, orientation: {w: 1.0}}}}"
   ```
- **Expected Output:** Footprint shows exact 4 corners `(±0.4, ±0.3)` (`0.8 m × 0.6 m`, `footprint_padding: 0.0`); `(8.0, 2.0)` goal succeeds (`status: 4`, curved `/plan` in RViz2); `(15.0, 15.0)` unknown-space goal aborts with empty path (`0` poses).
- **Safe Stop:** Close RViz2 and press `Ctrl+C` in Terminal 1.

### Part C2 — 3-Waypoint Mission (`FollowWaypoints`), RViz2 Visualization & `/pause_nav` Cancellation

1. **Against Supplied Mock (`resources/mock_nav2_server.py`):**
   - **Terminal 1:** `python3 -B resources/mock_nav2_server.py --ros-args -p params_file:=config/nav2_params.yaml`
   - **Terminal 2:** `python3 -B src/navigation/nav2_commander_task.py`
   - **Optional Terminal 3:** `rviz2 -d config/nav2_module_c.rviz`
2. **Full 3-Waypoint Run with Extended Launch + RViz2 (Terminal 1):**
   ```bash
   ros2 launch launch/module_c_navigation.launch.py use_rviz:=true
   ```
   Wait ~9–11 s for `Mission finished: result=TaskResult.SUCCEEDED, waypoints_completed=3/3`. In RViz2 (`config/nav2_module_c.rviz`), observe all three labeled markers (`WP 1`, `WP 2`, `WP 3` transitioning cyan → amber → green), the red pose arrow on `/simulated_nav_pose`, and the exact `0.8 m × 0.6 m` rectangular footprint polygon (`(±0.4, ±0.3)`) moving along the waypoint sequence. Omit `use_rviz:=true` (defaults to `false`) for headless execution. Close RViz2 and press `Ctrl+C` in Terminal 1.
3. **Mid-Mission `/pause_nav` Cancellation (Terminal 1 + Terminal 2):**
   - **Terminal 1:**
     ```bash
     ros2 launch launch/module_c_navigation.launch.py use_rviz:=true
     ```
   - **Terminal 2 (run once `Following 3 goals....` prints in Terminal 1):**
     ```bash
     ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
     ```
   - **Expected Output:** Terminal 1 logs `[WARN] [basic_navigator]: Pause requested on /pause_nav=True! Cancelling active navigation task.`, `FollowWaypoints canceled during waypoint index 0.`, and `Mission finished: result=TaskResult.CANCELED, waypoints_completed=1/3` (waypoints 2 and 3 are never reached; cancellation is bounded at `3.0 s`). In RViz2, the simulated pose and rectangular footprint freeze immediately at the canceled position and `WP 1` turns red.
   - **Resume behavior:** Mid-mission resume is **not** implemented (`PauseInterruptMonitor` latches pause and exits the mission cleanly so subsequent waypoints cannot leak); close RViz2, press `Ctrl+C` in Terminal 1, and relaunch to run a fresh mission.

---

## 5. Automated Test Suites & Requirement Mapping

Run sequentially from the repository root with `source /opt/ros/humble/setup.bash`:

```bash
python3 -B src/localization/test_module_a_localization.py --self-contained
python3 -B src/perception/test_module_b.py
python3 -B src/navigation/test_module_c.py
```

| Requirement | Verified By |
| --- | --- |
| EKF topics, types, positive covariances, 30 Hz output, TF tree, diagnostics | `src/localization/test_module_a_localization.py` (`7/7 PASS`) |
| HSV green detection, centroid, true zero deadband, boundary continuity, L/R sign, angular clamp, turn slowdown | `src/perception/test_module_b.py` (`test_01`–`test_06`) |
| `/manual_override` immediate zero Twist, persistence, release | `src/perception/test_module_b.py` (`test_07_08_09`) |
| `<0.5 s` camera-stall watchdog (`~0.27 s` measured) & video EOF stop | `src/perception/test_module_b.py` (`test_10`, `test_11_12`) |
| `SmacPlannerHybrid` (`DUBIN`), RPP (`use_rotate_to_heading: false`), `1.2 m` radius, `allow_unknown: false`, exact `0.8×0.6 m` footprint | `src/navigation/test_module_c.py` (`test_01`–`test_06` + `test_real_footprint_and_smac_hybrid_planning`) |
| 3-waypoint `FollowWaypoints` mission, RViz2 pose/footprint/markers, `/pause_nav` freeze, bounded cancel timeout, supplied mock compatibility | `src/navigation/test_module_c.py` (`test_07`–`test_14`) |

---

## 6. Common Errors & Solutions

| Error | Cause | Solution |
| --- | --- | --- |
| `xmlrpc.client.Fault: <class 'RuntimeError'>:!rclpy.ok()` | Stale `ros2` CLI daemon after an interrupted command | `ros2 daemon stop && ros2 daemon start` |
| `Publisher already registered` / duplicate node warning | Previous launch still running in background | `Ctrl+C` all terminals; verify `ros2 node list` is empty |
| `ros2 topic echo /cmd_vel` prints nothing | `sample_path.mp4` finished (15 s) before `echo` subscribed | Start `ros2 topic echo /cmd_vel` **before** launching Module B, or use `frame_rate_hz:=10.0` |
| `AttributeError: _ARRAY_API not found` (if testing `cv_bridge`) | User-site `numpy 2.2.6` vs ROS Humble NumPy 1.x binary | Expected; project nodes do not use `cv_bridge` |

---

## 7. Known Limitations & Simulated vs. Real Behavior

1. **No physical robot or Gazebo dynamics:** Module A uses `mock_sensors.py`, Module B uses pre-recorded `sample_path.mp4`, and `src/navigation/mock_nav2_server.py` linearly interpolates waypoint progress rather than executing closed-loop Ackermann control under `RegulatedPurePursuitController`.
2. **Module B has no OpenCV GUI window or debug image topic:** `vision_control_node.py` outputs `/cmd_vel` only (can be paired visually with `ffplay sample_path.mp4` if desired).
3. **Simulated vs. real RViz2 visualization during mock 3-waypoint run:** `launch/module_c_nav2_planner_demo.launch.py` displays the real Nav2 costmap exact `0.8 m × 0.6 m` footprint (`(±0.4, ±0.3)`) and `SmacPlannerHybrid` `/plan` in RViz2 (with static `base_footprint`), whereas both `resources/mock_nav2_server.py` and `src/navigation/mock_nav2_server.py` visualize simulated pose interpolation on `/simulated_nav_pose`, `/local_costmap/published_footprint` (`0.8 m × 0.6 m`), and `/nav2_visual_markers` rather than closed-loop Ackermann dynamics.
4. **RPP `regulated_linear_scaling_min_radius`:** Regulates forward speed on curved paths rather than acting as a hard steering-angle limiter; minimum turning radius (`1.2 m`) is enforced globally by `SmacPlannerHybrid` (`DUBIN`).
