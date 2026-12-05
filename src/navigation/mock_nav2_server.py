#!/usr/bin/env python3
"""Minimal Nav2-compatible mock action and lifecycle server for GreenSwip AutoNav (Module C).

Provides:
- Action servers: /navigate_to_pose (NavigateToPose) and /follow_waypoints (FollowWaypoints)
- Lifecycle GetState services: /bt_navigator/get_state and /amcl/get_state (ACTIVE)
- Topic relay: /initialpose -> /amcl_pose (for BasicNavigator compatibility)
- RViz2 visualization (simulated waypoint interpolation, NOT closed-loop Ackermann dynamics):
  - /simulated_nav_pose (geometry_msgs/PoseStamped in 'map')
  - /local_costmap/published_footprint (geometry_msgs/PolygonStamped in 'map')
  - /nav2_visual_markers (visualization_msgs/MarkerArray for FollowWaypoints goals)
"""

import ast
import math
import threading
import time
from typing import List, Sequence, Tuple

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowWaypoints, NavigateToPose
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


DEFAULT_FOOTPRINT_STR = '[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]'
DEFAULT_FOOTPRINT_PADDING = 0.0


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw in radians from quaternion (x, y, z, w)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Return quaternion (x, y, z, w) for planar yaw in radians."""
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def parse_and_pad_footprint(footprint_str: str, padding: float) -> List[Tuple[float, float]]:
    """Parse rectangular footprint corners and apply symmetric Nav2-style padding."""
    raw_pts = ast.literal_eval(str(footprint_str))
    padded: List[Tuple[float, float]] = []
    for px, py in raw_pts:
        fx = float(px)
        fy = float(py)
        if padding != 0.0:
            fx += math.copysign(padding, fx) if fx != 0.0 else 0.0
            fy += math.copysign(padding, fy) if fy != 0.0 else 0.0
        padded.append((fx, fy))
    return padded


class MockNav2Server(Node):
    """Mock Nav2 server supporting waypoint execution, feedback, visualization, and cancellation."""

    def __init__(
        self,
        nominal_speed_mps: float = 1.0,
        feedback_rate_hz: float = 10.0,
        min_waypoint_duration_sec: float = 1.5,
    ) -> None:
        super().__init__('mock_nav2_server')
        self.declare_parameter('nominal_speed_mps', nominal_speed_mps)
        self.declare_parameter('feedback_rate_hz', feedback_rate_hz)
        self.declare_parameter('min_waypoint_duration_sec', min_waypoint_duration_sec)
        self.declare_parameter('footprint', DEFAULT_FOOTPRINT_STR)
        self.declare_parameter('footprint_padding', DEFAULT_FOOTPRINT_PADDING)

        self._speed = max(0.1, float(self.get_parameter('nominal_speed_mps').value))
        self._feedback_dt = 1.0 / max(1.0, float(self.get_parameter('feedback_rate_hz').value))
        self._min_duration = max(0.2, float(self.get_parameter('min_waypoint_duration_sec').value))
        footprint_str = str(self.get_parameter('footprint').value)
        padding = float(self.get_parameter('footprint_padding').value)
        self._footprint_corners: List[Tuple[float, float]] = parse_and_pad_footprint(footprint_str, padding)

        self._cb_group = ReentrantCallbackGroup()
        self._pose_lock = threading.Lock()
        self._current_x = 0.0
        self._current_y = 0.0
        self._current_yaw = 0.0
        self._current_q = (0.0, 0.0, 0.0, 1.0)
        self.received_nav_to_pose_goals: List[PoseStamped] = []
        self.received_follow_waypoints_goals: List[List[PoseStamped]] = []
        self.executed_follow_waypoints_count: int = 0
        self.canceled_goals_count: int = 0

        # Lifecycle GetState services expected by BasicNavigator.waitUntilNav2Active()
        self._bt_state_srv = self.create_service(
            GetState,
            'bt_navigator/get_state',
            self._get_active_state_cb,
            callback_group=self._cb_group,
        )
        self._amcl_state_srv = self.create_service(
            GetState,
            'amcl/get_state',
            self._get_active_state_cb,
            callback_group=self._cb_group,
        )

        amcl_qos = QoSProfile(
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        vis_qos = QoSProfile(
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._amcl_pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'amcl_pose', amcl_qos)
        self._pose_pub = self.create_publisher(PoseStamped, '/simulated_nav_pose', vis_qos)
        self._footprint_pub = self.create_publisher(PolygonStamped, '/local_costmap/published_footprint', vis_qos)
        self._marker_pub = self.create_publisher(MarkerArray, '/nav2_visual_markers', vis_qos)

        self._init_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            'initialpose',
            self._initial_pose_cb,
            10,
            callback_group=self._cb_group,
        )

        self._nav_to_pose_server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self._execute_nav_to_pose,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )
        self._follow_waypoints_server = ActionServer(
            self,
            FollowWaypoints,
            'follow_waypoints',
            execute_callback=self._execute_follow_waypoints,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )

        # Periodic 10 Hz visualization timer publishes current (or frozen) simulated pose & footprint.
        self._vis_timer = self.create_timer(0.1, self._publish_visualization, callback_group=self._cb_group)

        self.get_logger().info(
            'MockNav2Server ready (navigate_to_pose, follow_waypoints, bt_navigator/get_state, RViz2 visualization).'
        )

    @staticmethod
    def _get_active_state_cb(_request, response):
        response.current_state = State(id=State.PRIMARY_STATE_ACTIVE, label='active')
        return response

    def _initial_pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._pose_lock:
            self._current_x = msg.pose.pose.position.x
            self._current_y = msg.pose.pose.position.y
            self._current_yaw = yaw
            self._current_q = (q.x, q.y, q.z, q.w)
        self._amcl_pose_pub.publish(msg)

    @staticmethod
    def _goal_cb(_goal_request) -> GoalResponse:
        return GoalResponse.ACCEPT

    @staticmethod
    def _cancel_cb(_goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _publish_visualization(self) -> None:
        """Publish simulated robot PoseStamped and rotated 0.8x0.6 m rectangular footprint in map."""
        with self._pose_lock:
            rx = self._current_x
            ry = self._current_y
            yaw = self._current_yaw
            qx, qy, qz, qw = self._current_q

        stamp = self.get_clock().now().to_msg()

        pose_msg = PoseStamped()
        pose_msg.header.frame_id = 'map'
        pose_msg.header.stamp = stamp
        pose_msg.pose.position.x = rx
        pose_msg.pose.position.y = ry
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self._pose_pub.publish(pose_msg)

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        poly = PolygonStamped()
        poly.header.frame_id = 'map'
        poly.header.stamp = stamp
        for cx, cy in self._footprint_corners:
            pt = Point32()
            pt.x = float(rx + cx * cos_y - cy * sin_y)
            pt.y = float(ry + cx * sin_y + cy * cos_y)
            pt.z = 0.0
            poly.polygon.points.append(pt)
        self._footprint_pub.publish(poly)

    def _publish_follow_waypoints_markers(self, poses: Sequence[PoseStamped]) -> None:
        """Publish MarkerArray for FollowWaypoints targets if FollowWaypoints action is called directly."""
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for idx, ps in enumerate(poses, start=1):
            sphere = Marker()
            sphere.header.frame_id = ps.header.frame_id or 'map'
            sphere.header.stamp = stamp
            sphere.ns = 'follow_waypoints_targets'
            sphere.id = idx
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose = ps.pose
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.25
            sphere.color.r = 0.1
            sphere.color.g = 0.85
            sphere.color.b = 0.95
            sphere.color.a = 0.9
            markers.markers.append(sphere)
        self._marker_pub.publish(markers)

    def _simulate_leg(
        self,
        target: PoseStamped,
        on_step,
        is_canceled,
    ) -> bool:
        """Interpolate pose linearly toward target; freezes immediately if canceled."""
        with self._pose_lock:
            start_x, start_y = self._current_x, self._current_y

        tx = target.pose.position.x
        ty = target.pose.position.y
        dx = tx - start_x
        dy = ty - start_y
        total_dist = math.hypot(dx, dy)
        tq = target.pose.orientation
        target_yaw = yaw_from_quaternion(tq.x, tq.y, tq.z, tq.w)
        leg_yaw = math.atan2(dy, dx) if total_dist > 1e-3 else target_yaw
        duration = max(self._min_duration, total_dist / self._speed)
        steps = max(2, int(math.ceil(duration / self._feedback_dt)))
        t_start = time.monotonic()

        for step in range(1, steps + 1):
            if is_canceled():
                return False

            frac = step / float(steps)
            cur_x = start_x + frac * dx
            cur_y = start_y + frac * dy
            cur_yaw = target_yaw if step == steps else leg_yaw
            qx, qy, qz, qw = quaternion_from_yaw(cur_yaw)
            dist_rem = max(0.0, total_dist * (1.0 - frac))
            elapsed = time.monotonic() - t_start
            eta = max(0.0, duration * (1.0 - frac))

            cur_pose = PoseStamped()
            cur_pose.header.frame_id = target.header.frame_id or 'map'
            cur_pose.header.stamp = self.get_clock().now().to_msg()
            cur_pose.pose.position.x = cur_x
            cur_pose.pose.position.y = cur_y
            cur_pose.pose.orientation.x = qx
            cur_pose.pose.orientation.y = qy
            cur_pose.pose.orientation.z = qz
            cur_pose.pose.orientation.w = qw

            with self._pose_lock:
                # Re-check cancellation right before committing state so pose freezes immediately.
                if is_canceled():
                    return False
                self._current_x = cur_x
                self._current_y = cur_y
                self._current_yaw = cur_yaw
                self._current_q = (qx, qy, qz, qw)

            self._publish_visualization()
            on_step(cur_pose, dist_rem, elapsed, eta)
            time.sleep(self._feedback_dt)

        return not is_canceled()

    def _mark_canceled(self, goal_handle, reason: str) -> None:
        """Increment cancellation counter, transition goal handle, freeze visualization, and log."""
        with self._pose_lock:
            self.canceled_goals_count += 1
        goal_handle.canceled()
        self._publish_visualization()
        self.get_logger().warn(reason)

    def _execute_nav_to_pose(self, goal_handle) -> NavigateToPose.Result:
        target: PoseStamped = goal_handle.request.pose
        with self._pose_lock:
            self.received_nav_to_pose_goals.append(target)
        self.get_logger().info(
            f'Accepted NavigateToPose goal #{len(self.received_nav_to_pose_goals)}: '
            f'({target.pose.position.x:.2f}, {target.pose.position.y:.2f}) in frame "{target.header.frame_id}"'
        )

        feedback_msg = NavigateToPose.Feedback()

        def publish_fb(cur_pose: PoseStamped, dist_rem: float, elapsed: float, eta: float) -> None:
            feedback_msg.current_pose = cur_pose
            feedback_msg.distance_remaining = float(dist_rem)
            feedback_msg.navigation_time = Duration(sec=int(elapsed), nanosec=int((elapsed % 1.0) * 1e9))
            feedback_msg.estimated_time_remaining = Duration(sec=int(eta), nanosec=int((eta % 1.0) * 1e9))
            feedback_msg.number_of_recoveries = 0
            goal_handle.publish_feedback(feedback_msg)

        completed = self._simulate_leg(target, publish_fb, lambda: goal_handle.is_cancel_requested)
        result = NavigateToPose.Result()
        if not completed:
            self._mark_canceled(goal_handle, 'NavigateToPose goal canceled; simulated pose frozen.')
            return result

        goal_handle.succeed()
        self.get_logger().info(
            f'NavigateToPose goal succeeded at ({target.pose.position.x:.2f}, {target.pose.position.y:.2f}).'
        )
        return result

    def _execute_follow_waypoints(self, goal_handle) -> FollowWaypoints.Result:
        poses: List[PoseStamped] = list(goal_handle.request.poses)
        with self._pose_lock:
            self.received_follow_waypoints_goals.append(poses)
        self.get_logger().info(f'Accepted FollowWaypoints goal with {len(poses)} waypoints.')
        self._publish_follow_waypoints_markers(poses)
        feedback_msg = FollowWaypoints.Feedback()
        result = FollowWaypoints.Result()

        for idx, wp in enumerate(poses):
            if goal_handle.is_cancel_requested:
                result.missed_waypoints = list(range(idx, len(poses)))
                self._mark_canceled(goal_handle, f'FollowWaypoints canceled at waypoint index {idx}.')
                return result

            def publish_wp_fb(_cur_pose, _dist_rem, _elapsed, _eta, wp_idx=idx) -> None:
                feedback_msg.current_waypoint = wp_idx
                goal_handle.publish_feedback(feedback_msg)

            ok = self._simulate_leg(wp, publish_wp_fb, lambda: goal_handle.is_cancel_requested)
            if not ok:
                result.missed_waypoints = list(range(idx, len(poses)))
                self._mark_canceled(goal_handle, f'FollowWaypoints canceled during waypoint index {idx}.')
                return result
            with self._pose_lock:
                self.executed_follow_waypoints_count += 1

        result.missed_waypoints = []
        goal_handle.succeed()
        self.get_logger().info('FollowWaypoints goal succeeded for all waypoints.')
        return result


def main() -> None:
    rclpy.init()
    node = MockNav2Server()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
