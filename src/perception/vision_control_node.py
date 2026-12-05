#!/usr/bin/env python3
"""Perception-to-control ROS 2 node for GreenSwip AutoNav (Module B).

Tracks a green target from a video/camera stream using OpenCV, computes
deadbanded and damped steering commands with adaptive forward speed
modulation, and enforces safety via /manual_override and a <0.5 s watchdog.
"""

from dataclasses import dataclass
import os
import threading
import time
from typing import Optional, Tuple

import cv2
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


@dataclass
class TargetDetection:
    """Result of green target detection on a single BGR frame."""

    valid: bool
    cx: Optional[int]
    cy: Optional[int]
    area: float
    error_px: float
    error_norm: float


@dataclass
class ControlConfig:
    """Tunable parameters for steering damping and adaptive speed modulation."""

    max_linear_vel: float = 0.5
    min_linear_vel: float = 0.05
    max_angular_vel: float = 0.8
    deadband_norm: float = 0.04
    kp_angular: float = 1.2
    kd_angular: float = 0.15
    smoothing_alpha: float = 0.35
    turn_speed_gain: float = 0.85


def clamp(value: float, low: float, high: float) -> float:
    """Clamp value symmetrically or asymmetrically to [low, high]."""
    return max(low, min(high, value))


def detect_green_target(
    frame: np.ndarray,
    hsv_lower: Tuple[int, int, int] = (35, 60, 60),
    hsv_upper: Tuple[int, int, int] = (85, 255, 255),
    morph_kernel_size: int = 5,
    min_contour_area: float = 500.0,
) -> TargetDetection:
    """Detect the largest green contour in a BGR image and compute center error.

    Applies BGR->HSV conversion, color thresholding, morphological opening and
    closing to remove speckle noise and bridge small gaps, and selects the
    largest external contour exceeding `min_contour_area`.
    """
    if frame is None or frame.size == 0:
        return TargetDetection(False, None, None, 0.0, 0.0, 0.0)

    h, w = frame.shape[:2]
    if w <= 0 or h <= 0:
        return TargetDetection(False, None, None, 0.0, 0.0, 0.0)

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lower = np.array(hsv_lower, dtype=np.uint8)
    upper = np.array(hsv_upper, dtype=np.uint8)
    mask = cv2.inRange(hsv, lower, upper)

    k = max(1, int(morph_kernel_size))
    if k % 2 == 0:
        k += 1
    if k > 1:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return TargetDetection(False, None, None, 0.0, 0.0, 0.0)

    largest = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(largest))
    if area < min_contour_area:
        return TargetDetection(False, None, None, area, 0.0, 0.0)

    moments = cv2.moments(largest)
    if moments['m00'] <= 0.0:
        return TargetDetection(False, None, None, area, 0.0, 0.0)

    cx = int(round(moments['m10'] / moments['m00']))
    cy = int(round(moments['m01'] / moments['m00']))
    half_w = w / 2.0
    error_px = float(cx) - half_w
    error_norm = clamp(error_px / half_w, -1.0, 1.0)
    return TargetDetection(True, cx, cy, area, error_px, error_norm)


class SteeringSpeedController:
    """Deadbanded PD + low-pass steering controller with turn-based speed reduction."""

    def __init__(self, config: ControlConfig) -> None:
        self.config = config
        self._prev_error_norm: Optional[float] = None
        self._filtered_angular: float = 0.0

    def reset(self) -> None:
        """Clear derivative and low-pass filter memory."""
        self._prev_error_norm = None
        self._filtered_angular = 0.0

    def compute(self, error_norm: float, dt: float) -> Tuple[float, float]:
        """Compute clamped (linear_x, angular_z) from normalized lateral error.

        Image convention: error_norm > 0 means target is to the right of image
        center, requiring a clockwise turn (negative angular.z in REP-103).
        """
        cfg = self.config
        e = clamp(float(error_norm), -1.0, 1.0)
        db = clamp(cfg.deadband_norm, 0.0, 0.99)

        if abs(e) <= db:
            e_db = 0.0
        else:
            sign = 1.0 if e > 0.0 else -1.0
            e_db = sign * ((abs(e) - db) / (1.0 - db))

        if self._prev_error_norm is None or dt <= 1e-4:
            de_dt = 0.0
        else:
            de_dt = (e - self._prev_error_norm) / dt
        self._prev_error_norm = e

        raw_angular = -(cfg.kp_angular * e_db + cfg.kd_angular * de_dt)
        alpha = clamp(cfg.smoothing_alpha, 0.01, 1.0)
        self._filtered_angular = alpha * raw_angular + (1.0 - alpha) * self._filtered_angular

        if abs(e) <= db and abs(self._filtered_angular) < 1e-3:
            self._filtered_angular = 0.0

        angular_z = clamp(self._filtered_angular, -cfg.max_angular_vel, cfg.max_angular_vel)
        # Keep internal filter state aligned with saturated output to avoid windup.
        self._filtered_angular = angular_z

        turn_ratio = abs(angular_z) / cfg.max_angular_vel if cfg.max_angular_vel > 0.0 else 0.0
        raw_linear = cfg.max_linear_vel * (1.0 - cfg.turn_speed_gain * turn_ratio)
        min_v = min(cfg.min_linear_vel, cfg.max_linear_vel)
        linear_x = clamp(raw_linear, min_v, cfg.max_linear_vel)
        return linear_x, angular_z


class VisionControlNode(Node):
    """ROS 2 node converting green-path tracking to safe /cmd_vel Twist commands."""

    def __init__(self, cap_override=None, video_path_override: Optional[str] = None) -> None:
        super().__init__('vision_control_node')

        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('min_linear_vel', 0.05)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('deadband_norm', 0.04)
        self.declare_parameter('kp_angular', 1.2)
        self.declare_parameter('kd_angular', 0.15)
        self.declare_parameter('smoothing_alpha', 0.35)
        self.declare_parameter('turn_speed_gain', 0.85)
        self.declare_parameter('hsv_lower', [35, 60, 60])
        self.declare_parameter('hsv_upper', [85, 255, 255])
        self.declare_parameter('morph_kernel_size', 5)
        self.declare_parameter('min_contour_area', 500.0)
        self.declare_parameter('frame_rate_hz', 30.0)
        self.declare_parameter('watchdog_timeout_sec', 0.4)
        self.declare_parameter('watchdog_timer_period_sec', 0.05)

        video_path = video_path_override if video_path_override is not None else str(self.get_parameter('video_path').value)
        self._hsv_lower = tuple(int(v) for v in self.get_parameter('hsv_lower').value)
        self._hsv_upper = tuple(int(v) for v in self.get_parameter('hsv_upper').value)
        self._morph_kernel_size = int(self.get_parameter('morph_kernel_size').value)
        self._min_contour_area = float(self.get_parameter('min_contour_area').value)
        frame_rate_hz = max(1.0, float(self.get_parameter('frame_rate_hz').value))
        self._watchdog_timeout_sec = max(0.05, float(self.get_parameter('watchdog_timeout_sec').value))
        watchdog_period = max(0.01, float(self.get_parameter('watchdog_timer_period_sec').value))

        self._ctrl_cfg = ControlConfig(
            max_linear_vel=max(0.0, float(self.get_parameter('max_linear_vel').value)),
            min_linear_vel=max(0.0, float(self.get_parameter('min_linear_vel').value)),
            max_angular_vel=max(0.01, float(self.get_parameter('max_angular_vel').value)),
            deadband_norm=float(self.get_parameter('deadband_norm').value),
            kp_angular=float(self.get_parameter('kp_angular').value),
            kd_angular=float(self.get_parameter('kd_angular').value),
            smoothing_alpha=float(self.get_parameter('smoothing_alpha').value),
            turn_speed_gain=float(self.get_parameter('turn_speed_gain').value),
        )
        self._controller = SteeringSpeedController(self._ctrl_cfg)

        self._frame_cb_group = MutuallyExclusiveCallbackGroup()
        self._override_cb_group = MutuallyExclusiveCallbackGroup()
        self._watchdog_cb_group = MutuallyExclusiveCallbackGroup()

        cmd_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', cmd_qos)
        self.override_sub = self.create_subscription(
            Bool,
            '/manual_override',
            self._manual_override_callback,
            cmd_qos,
            callback_group=self._override_cb_group,
        )

        self._state_lock = threading.Lock()
        self._manual_override: bool = False
        self._startup_time: float = time.monotonic()
        self._last_valid_frame_time: Optional[float] = None
        self._prev_frame_time: Optional[float] = None
        self._stream_ended: bool = False
        self._watchdog_tripped: bool = False
        self._last_cmd: Tuple[float, float] = (0.0, 0.0)

        resolved_path = self._resolve_video_path(video_path)
        if cap_override is not None:
            self.cap = cap_override
        else:
            self.cap = cv2.VideoCapture(resolved_path)

        if not self.cap.isOpened():
            self.get_logger().error(f'Failed to open video source: {resolved_path}')
            self._stream_ended = True

        self.timer = self.create_timer(
            1.0 / frame_rate_hz,
            self.process_frame,
            callback_group=self._frame_cb_group,
        )
        self.watchdog_timer = self.create_timer(
            watchdog_period,
            self._watchdog_callback,
            callback_group=self._watchdog_cb_group,
        )

    @staticmethod
    def _resolve_video_path(video_path: str) -> str:
        """Resolve relative video_path against cwd or workspace root if needed."""
        if os.path.isabs(video_path) or os.path.exists(video_path):
            return video_path
        workspace_root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
        candidate = os.path.join(workspace_root, video_path)
        return candidate if os.path.exists(candidate) else video_path

    def _publish_twist_locked(self, linear_x: float, angular_z: float) -> None:
        """Publish Twist while holding self._state_lock."""
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        self._last_cmd = (cmd.linear.x, cmd.angular.z)
        self.cmd_pub.publish(cmd)

    def _manual_override_callback(self, msg: Bool) -> None:
        """Handle /manual_override updates atomically with immediate zero-stop."""
        override_active = bool(msg.data)
        with self._state_lock:
            self._manual_override = override_active
            self._controller.reset()
            if override_active:
                self._publish_twist_locked(0.0, 0.0)
                self.get_logger().warn('Manual override ENGAGED: published immediate zero Twist.')
            else:
                self.get_logger().info('Manual override RELEASED: autonomous control allowed when valid input is present.')

    def process_frame(self) -> None:
        """Read next frame, detect target, and publish safe Twist command."""
        with self._state_lock:
            if self._stream_ended:
                self._publish_twist_locked(0.0, 0.0)
                return

        if not self.cap.isOpened():
            with self._state_lock:
                self._stream_ended = True
                self._controller.reset()
                self._publish_twist_locked(0.0, 0.0)
            return

        ret, frame = self.cap.read()
        now = time.monotonic()

        if not ret or frame is None or frame.size == 0:
            total_frames = float(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))
            pos_frames = float(self.cap.get(cv2.CAP_PROP_POS_FRAMES))
            is_file_eof = total_frames > 0.0 and pos_frames >= total_frames
            with self._state_lock:
                self._controller.reset()
                if is_file_eof:
                    if not self._stream_ended:
                        self._stream_ended = True
                        self.get_logger().info('Video stream reached EOF; publishing zero Twist.')
                    self._publish_twist_locked(0.0, 0.0)
                # For live/non-EOF frame stalls, leave _last_valid_frame_time stale
                # so the separate watchdog enforces a stop within <0.5 s.
            return

        detection = detect_green_target(
            frame,
            hsv_lower=self._hsv_lower,
            hsv_upper=self._hsv_upper,
            morph_kernel_size=self._morph_kernel_size,
            min_contour_area=self._min_contour_area,
        )

        with self._state_lock:
            self._last_valid_frame_time = now
            self._watchdog_tripped = False

            if self._manual_override:
                self._controller.reset()
                self._prev_frame_time = now
                self._publish_twist_locked(0.0, 0.0)
                return

            if not detection.valid:
                self._controller.reset()
                self._prev_frame_time = now
                self._publish_twist_locked(0.0, 0.0)
                return

            dt = (now - self._prev_frame_time) if self._prev_frame_time is not None else (1.0 / 30.0)
            self._prev_frame_time = now
            linear_x, angular_z = self._controller.compute(detection.error_norm, dt)
            self._publish_twist_locked(linear_x, angular_z)

    def _watchdog_callback(self) -> None:
        """Enforce <0.5 s stop when frames stall, at EOF, or under manual override."""
        now = time.monotonic()
        with self._state_lock:
            if self._manual_override:
                self._publish_twist_locked(0.0, 0.0)
                return

            if self._stream_ended:
                self._publish_twist_locked(0.0, 0.0)
                return

            ref_time = self._last_valid_frame_time if self._last_valid_frame_time is not None else self._startup_time
            timed_out = (now - ref_time) >= self._watchdog_timeout_sec
            if timed_out:
                if not self._watchdog_tripped:
                    self._watchdog_tripped = True
                    self._controller.reset()
                    self.get_logger().warn(
                        f'Camera watchdog timeout (>= {self._watchdog_timeout_sec:.2f}s without valid frame): publishing zero Twist.'
                    )
                self._publish_twist_locked(0.0, 0.0)

    def destroy_node(self) -> bool:
        """Publish final zero Twist and release video capture cleanly."""
        try:
            with self._state_lock:
                self._controller.reset()
                if rclpy.ok():
                    self._publish_twist_locked(0.0, 0.0)
        except Exception:
            pass
        if getattr(self, 'cap', None) is not None:
            try:
                self.cap.release()
            except Exception:
                pass
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = VisionControlNode()
    executor = MultiThreadedExecutor(num_threads=3)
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
