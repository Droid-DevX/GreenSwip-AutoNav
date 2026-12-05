#!/usr/bin/env python3
"""Nav2 Simple Commander three-waypoint mission with /pause_nav interrupt (Module C)."""

import math
import threading
import time
from typing import List, Optional, Tuple

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray


def make_waypoint(navigator: BasicNavigator, x: float, y: float, yaw_rad: float, frame_id: str = 'map') -> PoseStamped:
    """Construct a PoseStamped waypoint in the specified frame."""
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
    pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
    return pose


def build_default_waypoints(navigator: BasicNavigator) -> List[PoseStamped]:
    """Define three sequential Ackermann-friendly waypoints in the map frame."""
    return [
        make_waypoint(navigator, 2.5, 0.0, 0.0, frame_id='map'),
        make_waypoint(navigator, 5.0, 2.0, math.pi / 2.0, frame_id='map'),
        make_waypoint(navigator, 2.0, 4.0, math.pi, frame_id='map'),
    ]


class PauseInterruptMonitor:
    """Thread-safe /pause_nav subscriber attached to a BasicNavigator node."""

    def __init__(self, navigator: BasicNavigator) -> None:
        self._navigator = navigator
        self._lock = threading.Lock()
        self._pause_requested = False
        self._cancel_future = None
        self.sub = navigator.create_subscription(
            Bool,
            '/pause_nav',
            self._pause_callback,
            10,
        )

    @property
    def pause_requested(self) -> bool:
        with self._lock:
            return self._pause_requested

    def _pause_callback(self, msg: Bool) -> None:
        if not msg.data:
            return
        with self._lock:
            already_paused = self._pause_requested
            self._pause_requested = True
            gh = self._navigator.goal_handle
            if gh is not None and self._cancel_future is None:
                self._cancel_future = gh.cancel_goal_async()
        if not already_paused:
            self._navigator.warn('Pause requested on /pause_nav=True! Cancelling active navigation task.')

    def finalize_cancellation_if_needed(self, timeout_sec: float = 2.0) -> bool:
        """Complete cancellation cleanly outside the subscription callback with bounded wait."""
        with self._lock:
            fut = self._cancel_future
            self._cancel_future = None
        if fut is not None:
            rclpy.spin_until_future_complete(self._navigator, fut, timeout_sec=max(0.05, float(timeout_sec)))
            return bool(fut.done())
        if self._navigator.goal_handle is not None and self._navigator.result_future is not None:
            cancel_fut = self._navigator.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(
                self._navigator, cancel_fut, timeout_sec=max(0.05, float(timeout_sec))
            )
            return bool(cancel_fut.done())
        return True


_WAYPOINT_STATUS_COLORS = {
    'pending': (0.15, 0.55, 0.95, 0.90),
    'active': (0.95, 0.70, 0.10, 0.95),
    'succeeded': (0.15, 0.85, 0.30, 0.95),
    'canceled': (0.95, 0.20, 0.20, 0.95),
    'failed': (0.85, 0.10, 0.55, 0.95),
}


def _build_waypoint_markers(
    waypoints: List[PoseStamped],
    statuses: List[str],
    stamp,
) -> MarkerArray:
    """Build deterministic MarkerArray (spheres + WP labels) without duplicates."""
    marker_array = MarkerArray()
    for idx, (wp, status) in enumerate(zip(waypoints, statuses), start=1):
        frame_id = wp.header.frame_id or 'map'
        r, g, b, a = _WAYPOINT_STATUS_COLORS.get(status, _WAYPOINT_STATUS_COLORS['pending'])

        sphere = Marker()
        sphere.header.frame_id = frame_id
        sphere.header.stamp = stamp
        sphere.ns = 'mission_waypoints'
        sphere.id = idx
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose = wp.pose
        sphere.scale.x = 0.28
        sphere.scale.y = 0.28
        sphere.scale.z = 0.28
        sphere.color.r = r
        sphere.color.g = g
        sphere.color.b = b
        sphere.color.a = a
        marker_array.markers.append(sphere)

        label = Marker()
        label.header.frame_id = frame_id
        label.header.stamp = stamp
        label.ns = 'mission_waypoint_labels'
        label.id = 10 + idx
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose = wp.pose
        label.pose.position.z += 0.45
        label.scale.z = 0.32
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0
        label.text = f'WP {idx}'
        marker_array.markers.append(label)

    return marker_array


def _publish_waypoint_markers(
    marker_pub,
    navigator: BasicNavigator,
    waypoints: List[PoseStamped],
    statuses: List[str],
) -> None:
    """Publish waypoint status markers if a publisher is configured."""
    if marker_pub is None:
        return
    stamp = navigator.get_clock().now().to_msg()
    marker_pub.publish(_build_waypoint_markers(waypoints, statuses, stamp))


def wait_for_follow_waypoints_server(
    navigator: BasicNavigator,
    timeout_sec: float = 15.0,
    pause_monitor: Optional[PauseInterruptMonitor] = None,
) -> bool:
    """Wait bounded time for the /follow_waypoints action server without requiring lifecycle services."""
    client = getattr(navigator, 'follow_waypoints_client', None)
    if client is None:
        return True

    deadline = time.monotonic() + max(0.2, float(timeout_sec))
    last_log = 0.0
    while time.monotonic() < deadline:
        rclpy.spin_once(navigator, timeout_sec=0.01)
        if pause_monitor is not None and pause_monitor.pause_requested:
            return False
        if client.wait_for_server(timeout_sec=0.25):
            return True
        now = time.monotonic()
        if (now - last_log) >= 2.0:
            navigator.info("Waiting for '/follow_waypoints' action server...")
            last_log = now
    return bool(client.server_is_ready())


def _cancel_with_bounded_wait(
    navigator: BasicNavigator,
    pause_monitor: PauseInterruptMonitor,
    cancel_timeout_sec: float,
) -> Tuple[bool, TaskResult]:
    """Send/finalize cancellation and wait up to cancel_timeout_sec using monotonic clock."""
    t_start = time.monotonic()
    budget = max(0.1, float(cancel_timeout_sec))
    pause_monitor.finalize_cancellation_if_needed(timeout_sec=min(budget * 0.5, 1.5))

    deadline = t_start + budget
    while time.monotonic() < deadline:
        if navigator.isTaskComplete():
            return True, navigator.getResult()
        time.sleep(0.02)

    navigator.error(
        f'Cancellation timed out after {cancel_timeout_sec:.2f}s; aborting safely without further dispatch.'
    )
    return False, TaskResult.CANCELED


def execute_waypoint_mission(
    navigator: BasicNavigator,
    waypoints: List[PoseStamped],
    pause_monitor: Optional[PauseInterruptMonitor] = None,
    feedback_log_period_sec: float = 0.5,
    server_wait_timeout_sec: float = 15.0,
    cancel_timeout_sec: float = 3.0,
) -> Tuple[TaskResult, int]:
    """Execute waypoints via FollowWaypoints (BasicNavigator.followWaypoints), aborting on /pause_nav=True.

    Returns (final TaskResult, number of waypoints reached/started before exit).
    """
    if pause_monitor is None:
        pause_monitor = PauseInterruptMonitor(navigator)

    marker_pub = None
    if hasattr(navigator, 'create_publisher'):
        vis_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        marker_pub = navigator.create_publisher(MarkerArray, '/nav2_visual_markers', vis_qos)

    total = len(waypoints)
    if total == 0:
        return TaskResult.SUCCEEDED, 0

    statuses = ['pending'] * total
    _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
    last_marker_pub = time.monotonic()

    rclpy.spin_once(navigator, timeout_sec=0.01)
    if pause_monitor.pause_requested:
        statuses[0] = 'canceled'
        _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
        navigator.warn('Navigation paused before mission dispatch; aborting waypoint sequence.')
        return TaskResult.CANCELED, 0

    if not wait_for_follow_waypoints_server(
        navigator, timeout_sec=server_wait_timeout_sec, pause_monitor=pause_monitor
    ):
        if pause_monitor.pause_requested:
            statuses[0] = 'canceled'
            _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
            navigator.warn('Navigation paused while waiting for /follow_waypoints; aborting.')
            return TaskResult.CANCELED, 0
        navigator.error(f"'/follow_waypoints' action server unavailable after {server_wait_timeout_sec:.1f}s.")
        return TaskResult.FAILED, 0

    now_msg = navigator.get_clock().now().to_msg()
    for wp in waypoints:
        wp.header.stamp = now_msg

    active_idx = 0
    statuses[active_idx] = 'active'
    _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
    last_marker_pub = time.monotonic()

    coords = ', '.join(f'({wp.pose.position.x:.2f}, {wp.pose.position.y:.2f})' for wp in waypoints)
    navigator.info(f'Dispatching {total}-waypoint FollowWaypoints mission in "{waypoints[0].header.frame_id}": {coords}')
    accepted = navigator.followWaypoints(waypoints)
    if not accepted:
        statuses[active_idx] = 'failed'
        _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
        navigator.error('FollowWaypoints goal was rejected.')
        return TaskResult.FAILED, 0

    last_fb_log = 0.0
    while not navigator.isTaskComplete():
        rclpy.spin_once(navigator, timeout_sec=0.01)
        if pause_monitor.pause_requested:
            settled, res = _cancel_with_bounded_wait(navigator, pause_monitor, cancel_timeout_sec)
            statuses[active_idx] = 'canceled'
            _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
            if settled:
                navigator.warn(
                    f'FollowWaypoints canceled cleanly ({res}) at waypoint {active_idx + 1}/{total}; '
                    f'no subsequent waypoints will be dispatched.'
                )
            return TaskResult.CANCELED, active_idx + 1

        fb = navigator.getFeedback()
        now = time.monotonic()
        if fb is not None:
            fb_idx = getattr(fb, 'current_waypoint', None)
            if isinstance(fb_idx, int) and 0 <= fb_idx < total and fb_idx != active_idx:
                for i in range(fb_idx):
                    statuses[i] = 'succeeded'
                active_idx = fb_idx
                statuses[active_idx] = 'active'
                _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
                last_marker_pub = now
            if (now - last_fb_log) >= feedback_log_period_sec and fb_idx is not None:
                navigator.info(f'FollowWaypoints feedback: active waypoint {fb_idx + 1}/{total}')
                last_fb_log = now

        if (now - last_marker_pub) >= 1.0:
            _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
            last_marker_pub = now

    result = navigator.getResult()
    if pause_monitor.pause_requested or result == TaskResult.CANCELED:
        statuses[active_idx] = 'canceled'
        _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
        navigator.warn(
            f'FollowWaypoints ended with cancellation ({result}); halting remaining waypoints.'
        )
        return TaskResult.CANCELED, active_idx + 1
    if result == TaskResult.SUCCEEDED:
        statuses = ['succeeded'] * total
        _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
        navigator.info(f'All {total} waypoints completed successfully.')
        return TaskResult.SUCCEEDED, total

    statuses[active_idx] = 'failed'
    _publish_waypoint_markers(marker_pub, navigator, waypoints, statuses)
    navigator.error(f'FollowWaypoints failed with result: {result}')
    return result, active_idx + 1


def main() -> int:
    rclpy.init()
    navigator = BasicNavigator()
    pause_monitor = PauseInterruptMonitor(navigator)

    try:
        navigator.info("Waiting for '/follow_waypoints' action server...")
        waypoints = build_default_waypoints(navigator)
        result, dispatched = execute_waypoint_mission(navigator, waypoints, pause_monitor=pause_monitor)
        navigator.info(f'Mission finished: result={result}, waypoints_completed={dispatched}/{len(waypoints)}')
        return 0 if result in (TaskResult.SUCCEEDED, TaskResult.CANCELED) else 1
    except KeyboardInterrupt:
        navigator.warn('Interrupted by user; canceling active task if any.')
        _cancel_with_bounded_wait(navigator, pause_monitor, cancel_timeout_sec=1.5)
        return 130
    finally:
        navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
