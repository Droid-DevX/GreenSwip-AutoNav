#!/usr/bin/env python3
"""Unit and ROS 2 integration test suite for GreenSwip AutoNav Module C."""

import math
import os
import signal
import subprocess
import sys
import threading
import time
import unittest
from typing import List

from geometry_msgs.msg import PolygonStamped, PoseStamped
from nav2_msgs.action import ComputePathToPose, FollowWaypoints
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray
import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from mock_nav2_server import MockNav2Server  # noqa: E402
from nav2_commander_task import (  # noqa: E402
    PauseInterruptMonitor,
    build_default_waypoints,
    execute_waypoint_mission,
)


NAV2_PARAMS_PATH = os.path.join(REPO_ROOT, 'config', 'nav2_params.yaml')
TEST_MAP_PATH = os.path.join(REPO_ROOT, 'config', 'test_map.yaml')


def load_nav2_params() -> dict:
    with open(NAV2_PARAMS_PATH, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def min_turning_radius_of_path(poses: List[PoseStamped], step_m: float = 0.25) -> float:
    """Estimate minimum Menger curvature radius along sampled path points."""
    if len(poses) < 3:
        return float('inf')
    pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
    sampled = [pts[0]]
    for pt in pts[1:]:
        if math.hypot(pt[0] - sampled[-1][0], pt[1] - sampled[-1][1]) >= step_m:
            sampled.append(pt)
    min_r = float('inf')
    for i in range(1, len(sampled) - 1):
        x1, y1 = sampled[i - 1]
        x2, y2 = sampled[i]
        x3, y3 = sampled[i + 1]
        a = math.hypot(x2 - x1, y2 - y1)
        b = math.hypot(x3 - x2, y3 - y2)
        c = math.hypot(x3 - x1, y3 - y1)
        area2 = abs((x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1))
        if area2 > 1e-6:
            r = (a * b * c) / (2.0 * area2)
            min_r = min(min_r, r)
    return min_r


class TestNav2ConfigUnit(unittest.TestCase):
    """Static validation of config/nav2_params.yaml (tests 1-6)."""

    def setUp(self) -> None:
        self.cfg = load_nav2_params()

    def test_01_configuration_parsing(self) -> None:
        self.assertIsInstance(self.cfg, dict)
        for section in ('controller_server', 'planner_server', 'local_costmap', 'global_costmap'):
            self.assertIn(section, self.cfg)

    def test_02_correct_planner_plugin(self) -> None:
        grid_based = self.cfg['planner_server']['ros__parameters']['GridBased']
        self.assertEqual(grid_based['plugin'], 'nav2_smac_planner/SmacPlannerHybrid')
        self.assertEqual(grid_based['motion_model_for_search'], 'DUBIN')

    def test_03_correct_controller_plugin(self) -> None:
        follow_path = self.cfg['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(
            follow_path['plugin'],
            'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        )
        self.assertFalse(follow_path['use_rotate_to_heading'])

    def test_04_correct_rectangular_footprint(self) -> None:
        expected = [[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]
        for cmap in ('local_costmap', 'global_costmap'):
            params = self.cfg[cmap][cmap]['ros__parameters']
            self.assertNotIn('robot_radius', params)
            parsed = yaml.safe_load(params['footprint'])
            self.assertEqual(parsed, expected)
            self.assertAlmostEqual(float(params['footprint_padding']), 0.0, places=4)

    def test_05_correct_turning_radius(self) -> None:
        planner_r = self.cfg['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']
        rpp_r = self.cfg['controller_server']['ros__parameters']['FollowPath']['regulated_linear_scaling_min_radius']
        self.assertAlmostEqual(planner_r, 1.2, places=4)
        self.assertAlmostEqual(rpp_r, 1.2, places=4)

    def test_06_unknown_space_traversal_disabled(self) -> None:
        grid_based = self.cfg['planner_server']['ros__parameters']['GridBased']
        global_params = self.cfg['global_costmap']['global_costmap']['ros__parameters']
        self.assertFalse(grid_based['allow_unknown'])
        self.assertTrue(global_params['track_unknown_space'])


class TestNav2RealPlannerAndFootprint(unittest.TestCase):
    """Live Nav2 Humble server verification: plugin activation, footprint, Smac path & unknown rejection."""

    @classmethod
    def setUpClass(cls) -> None:
        if not rclpy.ok():
            rclpy.init()
        cls.procs: List[subprocess.Popen] = []
        cmds = [
            ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
             '--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
             '--frame-id', 'map', '--child-frame-id', 'odom'],
            ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
             '--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
             '--frame-id', 'odom', '--child-frame-id', 'base_footprint'],
            ['ros2', 'run', 'nav2_map_server', 'map_server',
             '--ros-args', '--params-file', NAV2_PARAMS_PATH, '-p', f'yaml_filename:={TEST_MAP_PATH}'],
            ['ros2', 'run', 'nav2_planner', 'planner_server',
             '--ros-args', '--params-file', NAV2_PARAMS_PATH],
            ['ros2', 'run', 'nav2_controller', 'controller_server',
             '--ros-args', '--params-file', NAV2_PARAMS_PATH],
            ['ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager',
             '--ros-args', '-p', 'autostart:=true',
             '-p', 'node_names:=["map_server", "planner_server", "controller_server"]'],
        ]
        for cmd in cmds:
            cls.procs.append(
                subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)
            )

    @classmethod
    def tearDownClass(cls) -> None:
        for proc in reversed(cls.procs):
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=3)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass

    def test_real_footprint_and_smac_hybrid_planning(self) -> None:
        probe = Node('nav2_real_probe')
        footprints: List[PolygonStamped] = []
        probe.create_subscription(PolygonStamped, '/local_costmap/published_footprint', footprints.append, 10)
        client = ActionClient(probe, ComputePathToPose, 'compute_path_to_pose')
        try:
            self.assertTrue(client.wait_for_server(timeout_sec=12.0), 'planner_server action not ready')
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline and not footprints:
                rclpy.spin_once(probe, timeout_sec=0.1)
            self.assertGreater(len(footprints), 0, 'Did not receive /local_costmap/published_footprint')
            pts = [(round(p.x, 3), round(p.y, 3)) for p in footprints[-1].polygon.points]
            self.assertEqual(len(pts), 4)
            # Exact physical Ackermann footprint: 0.8 m x 0.6 m (footprint_padding: 0.0 -> +/-0.4, +/-0.3)
            self.assertEqual(pts, [(0.4, 0.3), (0.4, -0.3), (-0.4, -0.3), (-0.4, 0.3)])

            # Plan around obstacle at x=[4.5,5.0], y=[0.0,4.0]
            goal = ComputePathToPose.Goal()
            goal.use_start = True
            goal.start.header.frame_id = 'map'
            goal.start.pose.position.x = 1.0
            goal.start.pose.position.y = 2.0
            goal.start.pose.orientation.w = 1.0
            goal.goal.header.frame_id = 'map'
            goal.goal.pose.position.x = 8.0
            goal.goal.pose.position.y = 2.0
            goal.goal.pose.orientation.w = 1.0

            fut = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(probe, fut, timeout_sec=5.0)
            gh = fut.result()
            self.assertIsNotNone(gh)
            self.assertTrue(gh.accepted)
            rfut = gh.get_result_async()
            rclpy.spin_until_future_complete(probe, rfut, timeout_sec=10.0)
            res = rfut.result()
            poses = res.result.path.poses
            self.assertGreater(len(poses), 20, 'Expected multi-pose curved path around obstacle')
            min_r = min_turning_radius_of_path(poses)
            print(
                f'[MEASURED] Real SmacPlannerHybrid path: {len(poses)} poses, '
                f'configured_min_radius=1.200 m, empirical_min_radius={min_r:.3f} m (step=0.25 m)'
            )
            self.assertGreaterEqual(min_r, 1.15, f'Empirical path curvature {min_r:.3f} m fell below tolerance')

            # Plan into trinary unknown zone x=[12,18], y=[12,18] -> must fail (allow_unknown=false)
            goal.goal.pose.position.x = 15.0
            goal.goal.pose.position.y = 15.0
            fut_unk = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(probe, fut_unk, timeout_sec=5.0)
            gh_unk = fut_unk.result()
            self.assertTrue(gh_unk.accepted)
            rfut_unk = gh_unk.get_result_async()
            rclpy.spin_until_future_complete(probe, rfut_unk, timeout_sec=10.0)
            res_unk = rfut_unk.result()
            self.assertEqual(len(res_unk.result.path.poses), 0, 'Planner should not traverse unknown space')
            self.assertNotEqual(res_unk.status, 4, 'Unknown-space goal unexpectedly succeeded')
        finally:
            client.destroy()
            probe.destroy_node()


class TestCommanderAndMockServerIntegration(unittest.TestCase):
    """Integration tests for 3-waypoint mission, /pause_nav cancellation, and shutdown (tests 7-11)."""

    @classmethod
    def setUpClass(cls) -> None:
        if not rclpy.ok():
            rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    def _start_mock_server(self, min_wp_dur: float = 0.4):
        server = MockNav2Server(nominal_speed_mps=4.0, feedback_rate_hz=20.0, min_waypoint_duration_sec=min_wp_dur)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(server)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        return server, executor, thread

    @staticmethod
    def _stop_mock_server(server, executor, thread) -> None:
        executor.shutdown()
        thread.join(timeout=2.0)
        server.destroy_node()

    @staticmethod
    def _polygon_edge_lengths(poly: PolygonStamped) -> List[float]:
        pts = poly.polygon.points
        return [
            math.hypot(pts[(i + 1) % len(pts)].x - pts[i].x, pts[(i + 1) % len(pts)].y - pts[i].y)
            for i in range(len(pts))
        ]

    @staticmethod
    def _attach_vis_observer(executor: MultiThreadedExecutor):
        """Attach a subscriber node capturing pose, footprint, and marker messages."""
        obs_node = Node('vis_test_observer')
        lock = threading.Lock()
        captured = {'poses': [], 'footprints': [], 'markers': []}
        vis_qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        obs_node.create_subscription(
            PoseStamped,
            '/simulated_nav_pose',
            lambda msg: _append_locked(lock, captured['poses'], msg),
            vis_qos,
        )
        obs_node.create_subscription(
            PolygonStamped,
            '/local_costmap/published_footprint',
            lambda msg: _append_locked(lock, captured['footprints'], msg),
            vis_qos,
        )
        obs_node.create_subscription(
            MarkerArray,
            '/nav2_visual_markers',
            lambda msg: _append_locked(lock, captured['markers'], msg),
            vis_qos,
        )
        executor.add_node(obs_node)
        return obs_node, lock, captured

    def test_07_three_waypoint_mission_execution(self) -> None:
        server, executor, thread = self._start_mock_server(min_wp_dur=0.4)
        obs_node, lock, captured = self._attach_vis_observer(executor)
        navigator = BasicNavigator()
        try:
            waypoints = build_default_waypoints(navigator)
            self.assertEqual(len(waypoints), 3)
            for wp in waypoints:
                self.assertEqual(wp.header.frame_id, 'map')

            monitor = PauseInterruptMonitor(navigator)
            result, dispatched = execute_waypoint_mission(navigator, waypoints, pause_monitor=monitor)
            self.assertEqual(result, TaskResult.SUCCEEDED)
            self.assertEqual(dispatched, 3)
            self.assertEqual(len(server.received_follow_waypoints_goals), 1)
            self.assertEqual(server.executed_follow_waypoints_count, 3)
            self.assertEqual(server.canceled_goals_count, 0)

            time.sleep(0.15)
            with lock:
                poses = list(captured['poses'])
                footprints = list(captured['footprints'])
                marker_arrays = list(captured['markers'])

            self.assertGreaterEqual(len(poses), 5, 'Expected continuous simulated pose updates')
            self.assertEqual(poses[0].header.frame_id, 'map')
            self.assertAlmostEqual(poses[-1].pose.position.x, waypoints[-1].pose.position.x, delta=0.15)
            self.assertAlmostEqual(poses[-1].pose.position.y, waypoints[-1].pose.position.y, delta=0.15)

            self.assertGreaterEqual(len(footprints), 5, 'Expected exact rectangular footprint polygons')
            for poly in footprints:
                self.assertEqual(poly.header.frame_id, 'map')
                self.assertEqual(len(poly.polygon.points), 4)
                edges = sorted(self._polygon_edge_lengths(poly))
                # Exact 0.80 x 0.60 m vehicle footprint (padding=0.0)
                self.assertAlmostEqual(edges[0], 0.60, delta=1e-3)
                self.assertAlmostEqual(edges[1], 0.60, delta=1e-3)
                self.assertAlmostEqual(edges[2], 0.80, delta=1e-3)
                self.assertAlmostEqual(edges[3], 0.80, delta=1e-3)

            self.assertGreaterEqual(len(marker_arrays), 2, 'Expected initial and updated waypoint markers')
            last_ma = marker_arrays[-1]
            spheres = {m.id: m for m in last_ma.markers if m.ns == 'mission_waypoints'}
            labels = {m.id: m for m in last_ma.markers if m.ns == 'mission_waypoint_labels'}
            self.assertEqual(set(spheres.keys()), {1, 2, 3})
            self.assertEqual({m.text for m in labels.values()}, {'WP 1', 'WP 2', 'WP 3'})
            for sphere in spheres.values():
                self.assertEqual(sphere.header.frame_id, 'map')
                self.assertEqual(sphere.type, Marker.SPHERE)
                self.assertGreater(sphere.color.g, 0.7)
        finally:
            navigator.destroy_node()
            executor.remove_node(obs_node)
            obs_node.destroy_node()
            self._stop_mock_server(server, executor, thread)

    def test_08_09_10_11_pause_cancellation_no_subsequent_dispatch_and_clean_shutdown(self) -> None:
        server, executor, thread = self._start_mock_server(min_wp_dur=1.5)
        obs_node, lock, captured = self._attach_vis_observer(executor)
        navigator = BasicNavigator()
        pub_node = Node('pause_test_publisher')
        pause_pub = pub_node.create_publisher(Bool, '/pause_nav', 10)
        try:
            waypoints = build_default_waypoints(navigator)
            monitor = PauseInterruptMonitor(navigator)

            # Wait for /pause_nav subscription match
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and pause_pub.get_subscription_count() < 1:
                rclpy.spin_once(pub_node, timeout_sec=0.05)
            self.assertGreaterEqual(pause_pub.get_subscription_count(), 1)

            # Trigger /pause_nav=True shortly after FollowWaypoints begins waypoint 1
            def trigger_pause():
                deadline_goal = time.monotonic() + 3.0
                while time.monotonic() < deadline_goal and len(server.received_follow_waypoints_goals) < 1:
                    time.sleep(0.02)
                time.sleep(0.35)
                pause_pub.publish(Bool(data=True))

            trig_thread = threading.Thread(target=trigger_pause, daemon=True)
            trig_thread.start()

            result, dispatched = execute_waypoint_mission(navigator, waypoints, pause_monitor=monitor)
            trig_thread.join(timeout=2.0)

            self.assertEqual(result, TaskResult.CANCELED)
            self.assertEqual(dispatched, 1, 'Waypoints 2 and 3 must not execute after /pause_nav=True')
            self.assertEqual(len(server.received_follow_waypoints_goals), 1)
            self.assertEqual(server.executed_follow_waypoints_count, 0)
            self.assertEqual(server.canceled_goals_count, 1)

            with lock:
                cancel_pose_idx = len(captured['poses']) - 1
                cancel_fp_idx = len(captured['footprints']) - 1
                frozen_pose = captured['poses'][cancel_pose_idx]
                frozen_fp = captured['footprints'][cancel_fp_idx]

            # Observe for 0.5 s after cancellation to confirm pose & footprint remain frozen.
            time.sleep(0.5)
            with lock:
                post_poses = captured['poses'][cancel_pose_idx:]
                post_footprints = captured['footprints'][cancel_fp_idx:]
                marker_arrays = list(captured['markers'])

            self.assertGreaterEqual(len(post_poses), 2, 'Frozen pose should continue publishing safely')
            for p in post_poses:
                self.assertAlmostEqual(p.pose.position.x, frozen_pose.pose.position.x, delta=1e-6)
                self.assertAlmostEqual(p.pose.position.y, frozen_pose.pose.position.y, delta=1e-6)
            for fp in post_footprints:
                for p_a, p_b in zip(fp.polygon.points, frozen_fp.polygon.points):
                    self.assertAlmostEqual(p_a.x, p_b.x, delta=1e-6)
                    self.assertAlmostEqual(p_a.y, p_b.y, delta=1e-6)

            self.assertGreaterEqual(len(marker_arrays), 1)
            spheres = {m.id: m for m in marker_arrays[-1].markers if m.ns == 'mission_waypoints'}
            self.assertEqual(set(spheres.keys()), {1, 2, 3})
            self.assertGreater(spheres[1].color.r, 0.7)
            self.assertLess(spheres[1].color.g, 0.3)
        finally:
            pub_node.destroy_node()
            navigator.destroy_node()
            executor.remove_node(obs_node)
            obs_node.destroy_node()
            self._stop_mock_server(server, executor, thread)

    def test_12_bounded_cancellation_timeout_on_unresponsive_server(self) -> None:
        class HangingCancelServer(Node):
            def __init__(self) -> None:
                super().__init__('hanging_cancel_server')
                self._cb = ReentrantCallbackGroup()
                self.goal_accepted = False
                self.stop_event = threading.Event()
                self._srv = ActionServer(
                    self,
                    FollowWaypoints,
                    'follow_waypoints',
                    execute_callback=self._exec_cb,
                    goal_callback=lambda _g: GoalResponse.ACCEPT,
                    cancel_callback=lambda _gh: CancelResponse.REJECT,
                    callback_group=self._cb,
                )

            def _exec_cb(self, gh):
                self.goal_accepted = True
                self.stop_event.wait(timeout=2.0)
                if rclpy.ok() and not self.stop_event.is_set():
                    gh.succeed()
                else:
                    try:
                        gh.abort()
                    except Exception:
                        pass
                return FollowWaypoints.Result()

        hang_srv = HangingCancelServer()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(hang_srv)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        navigator = BasicNavigator()
        pub_node = Node('timeout_pause_pub')
        pause_pub = pub_node.create_publisher(Bool, '/pause_nav', 10)
        try:
            waypoints = build_default_waypoints(navigator)
            monitor = PauseInterruptMonitor(navigator)
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and pause_pub.get_subscription_count() < 1:
                rclpy.spin_once(pub_node, timeout_sec=0.05)

            def trigger():
                wait_g = time.monotonic() + 2.0
                while time.monotonic() < wait_g and not hang_srv.goal_accepted:
                    time.sleep(0.02)
                time.sleep(0.1)
                pause_pub.publish(Bool(data=True))

            trig = threading.Thread(target=trigger, daemon=True)
            trig.start()
            t0 = time.monotonic()
            result, dispatched = execute_waypoint_mission(
                navigator, waypoints, pause_monitor=monitor, cancel_timeout_sec=0.4
            )
            elapsed = time.monotonic() - t0
            trig.join(timeout=2.0)

            self.assertEqual(result, TaskResult.CANCELED)
            self.assertEqual(dispatched, 1)
            self.assertLess(elapsed, 1.3, f'Cancellation wait exceeded bounded timeout ({elapsed:.2f}s)')
        finally:
            hang_srv.stop_event.set()
            executor.shutdown()
            thread.join(timeout=3.0)
            hang_srv._srv.destroy()
            pub_node.destroy_node()
            navigator.destroy_node()
            hang_srv.destroy_node()
            time.sleep(0.2)

    def test_13_supplied_original_mock_subprocess_compatibility(self) -> None:
        srv_script = os.path.join(REPO_ROOT, 'resources', 'mock_nav2_server.py')
        cmd_script = os.path.join(REPO_ROOT, 'src', 'navigation', 'nav2_commander_task.py')
        sub_env = dict(os.environ, ROS_DOMAIN_ID='193')
        # Start commander BEFORE server to prove late-server tolerance in clean ROS domain
        cmd_p = subprocess.Popen(
            ['python3', '-B', cmd_script],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=sub_env,
            preexec_fn=os.setsid,
        )
        time.sleep(1.0)
        srv_p = subprocess.Popen(
            ['python3', '-B', srv_script, '--ros-args', '-p', f'params_file:={NAV2_PARAMS_PATH}'],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=sub_env,
            preexec_fn=os.setsid,
        )
        fp_probe = subprocess.Popen(
            ['ros2', 'topic', 'echo', '/local_costmap/published_footprint', 'geometry_msgs/msg/PolygonStamped', '--once'],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=sub_env,
            preexec_fn=os.setsid,
        )
        try:
            cmd_out, _ = cmd_p.communicate(timeout=20.0)
            self.assertEqual(cmd_p.returncode, 0, f'Commander failed against supplied mock:\n{cmd_out}')
            self.assertIn('TaskResult.SUCCEEDED', cmd_out)
            fp_out, _ = fp_probe.communicate(timeout=5.0)
            self.assertIn('points:', fp_out, f'Expected footprint message from supplied mock:\n{fp_out}')
            pts_yaml = yaml.safe_load(fp_out.split('---')[0])
            pts = pts_yaml['polygon']['points']
            edges = sorted([
                math.hypot(pts[(i + 1) % 4]['x'] - pts[i]['x'], pts[(i + 1) % 4]['y'] - pts[i]['y'])
                for i in range(4)
            ])
            self.assertAlmostEqual(edges[0], 0.60, delta=1e-3)
            self.assertAlmostEqual(edges[2], 0.80, delta=1e-3)
        finally:
            for p in (fp_probe, cmd_p, srv_p):
                if p.poll() is None:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                    try:
                        p.wait(timeout=4.0)
                    except Exception:
                        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                if p.stdout is not None:
                    p.stdout.close()

    def test_14_supplied_original_mock_pause_cancellation(self) -> None:
        srv_script = os.path.join(REPO_ROOT, 'resources', 'mock_nav2_server.py')
        cmd_script = os.path.join(REPO_ROOT, 'src', 'navigation', 'nav2_commander_task.py')
        sub_env = dict(os.environ, ROS_DOMAIN_ID='194')
        srv_p = subprocess.Popen(
            ['python3', '-B', srv_script, '--ros-args', '-p', f'params_file:={NAV2_PARAMS_PATH}'],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=sub_env,
            preexec_fn=os.setsid,
        )
        cmd_p = subprocess.Popen(
            ['python3', '-B', cmd_script],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=sub_env,
            preexec_fn=os.setsid,
        )
        probe_code = (
            'import time, rclpy; from rclpy.node import Node; '
            'from geometry_msgs.msg import PoseStamped; from std_msgs.msg import Bool; '
            'rclpy.init(); n=Node("p14"); poses=[]; n.create_subscription(PoseStamped,"/simulated_nav_pose",poses.append,10); '
            'pub=n.create_publisher(Bool,"/pause_nav",10); '
            't0=time.monotonic(); sent=False\n'
            'while time.monotonic()-t0<8.0:\n'
            '  rclpy.spin_once(n, timeout_sec=0.05)\n'
            '  if not sent and len(poses)>=3 and pub.get_subscription_count()>=1: pub.publish(Bool(data=True)); sent=True; tf=time.monotonic()\n'
            '  if sent and time.monotonic()-tf>=0.6: break\n'
            'assert sent and len(poses)>=3; fx,fy=poses[-1].pose.position.x, poses[-1].pose.position.y\n'
            't1=time.monotonic()\n'
            'while time.monotonic()-t1<0.5:\n'
            '  rclpy.spin_once(n, timeout_sec=0.05)\n'
            'dx=abs(poses[-1].pose.position.x-fx); dy=abs(poses[-1].pose.position.y-fy)\n'
            'print(f"FREEZE_DELTA={dx:.6f},{dy:.6f}")\n'
            'assert dx<1e-6 and dy<1e-6\n'
            'n.destroy_node(); rclpy.shutdown()'
        )
        probe_p = subprocess.Popen(
            ['python3', '-B', '-c', probe_code],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=sub_env,
            preexec_fn=os.setsid,
        )
        try:
            probe_out, _ = probe_p.communicate(timeout=12.0)
            self.assertEqual(probe_p.returncode, 0, f'Pause/freeze probe failed:\n{probe_out}')
            self.assertIn('FREEZE_DELTA=0.000000,0.000000', probe_out)
            cmd_out, _ = cmd_p.communicate(timeout=5.0)
            self.assertEqual(cmd_p.returncode, 0, f'Commander cancel failed:\n{cmd_out}')
            self.assertIn('TaskResult.CANCELED', cmd_out)

            os.killpg(os.getpgid(srv_p.pid), signal.SIGINT)
            srv_out, _ = srv_p.communicate(timeout=4.0)
            self.assertIn('GOAL CANCELED', srv_out)
            self.assertNotIn('Reached waypoint 2', srv_out)
            self.assertNotIn('Reached waypoint 3', srv_out)
        finally:
            for p in (probe_p, cmd_p, srv_p):
                if p.poll() is None:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                    try:
                        p.wait(timeout=4.0)
                    except Exception:
                        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                if p.stdout is not None:
                    p.stdout.close()


def _append_locked(lock: threading.Lock, target: List, msg) -> None:
    with lock:
        target.append(msg)


if __name__ == '__main__':
    unittest.main(verbosity=2)
