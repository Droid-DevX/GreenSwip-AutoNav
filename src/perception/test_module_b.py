#!/usr/bin/env python3
"""Unit and ROS 2 integration tests for GreenSwip AutoNav Module B."""

import os
import sys
import tempfile
import threading
import time
import unittest
from typing import List, Optional, Tuple

import cv2
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from vision_control_node import (  # noqa: E402
    ControlConfig,
    SteeringSpeedController,
    VisionControlNode,
    detect_green_target,
)


def make_synthetic_frame(
    width: int = 640,
    height: int = 480,
    target_cx: Optional[int] = 320,
    target_cy: int = 240,
    radius: int = 35,
    add_noise_speckle: bool = False,
) -> np.ndarray:
    """Create a synthetic BGR test image with an optional green circular target."""
    frame = np.zeros((height, width, 3), dtype=np.uint8)
    if target_cx is not None:
        # BGR (0, 220, 0) maps cleanly to HSV H=60, S=255, V=220 (inside [35,60,60]-[85,255,255]).
        cv2.circle(frame, (int(target_cx), int(target_cy)), int(radius), (0, 220, 0), -1)
    if add_noise_speckle:
        # Small 4x4 green blob (area ~16 px << min_contour_area=500) that should be rejected.
        cv2.rectangle(frame, (10, 10), (14, 14), (0, 220, 0), -1)
    return frame


class FakeStreamCapture:
    """Thread-safe mock cv2.VideoCapture for deterministic stall & tracking tests."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._opened = True
        self._supplying = True
        self._frame = make_synthetic_frame(target_cx=500)
        self.last_valid_frame_time: Optional[float] = None

    def isOpened(self) -> bool:  # noqa: N802 (OpenCV API parity)
        with self._lock:
            return self._opened

    def set_frame(self, frame: np.ndarray) -> None:
        with self._lock:
            self._frame = frame
            self._supplying = True

    def stop_frames(self) -> None:
        with self._lock:
            self._supplying = False

    def resume_frames(self, frame: Optional[np.ndarray] = None) -> None:
        with self._lock:
            if frame is not None:
                self._frame = frame
            self._supplying = True

    def read(self):
        with self._lock:
            if not self._opened or not self._supplying:
                return False, None
            self.last_valid_frame_time = time.monotonic()
            return True, self._frame.copy()

    def get(self, prop_id: int) -> float:
        # Live-camera semantics: frame count = 0 (not a finite file EOF).
        if prop_id in (cv2.CAP_PROP_FRAME_COUNT, cv2.CAP_PROP_POS_FRAMES):
            return 0.0
        return 0.0

    def release(self) -> None:
        with self._lock:
            self._opened = False


class HarnessClientNode(Node):
    """Helper ROS 2 node to record /cmd_vel and publish /manual_override."""

    def __init__(self) -> None:
        super().__init__('module_b_test_harness')
        qos = QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._lock = threading.Lock()
        self.cmd_history: List[Tuple[float, float, float]] = []
        self.sub = self.create_subscription(Twist, '/cmd_vel', self._on_cmd, qos)
        self.override_pub = self.create_publisher(Bool, '/manual_override', qos)

    def _on_cmd(self, msg: Twist) -> None:
        with self._lock:
            self.cmd_history.append((time.monotonic(), msg.linear.x, msg.angular.z))

    def snapshot(self) -> List[Tuple[float, float, float]]:
        with self._lock:
            return list(self.cmd_history)

    def clear_history(self) -> None:
        with self._lock:
            self.cmd_history.clear()

    def publish_override(self, active: bool) -> None:
        msg = Bool()
        msg.data = bool(active)
        self.override_pub.publish(msg)


def wait_until(predicate, timeout_sec: float = 3.0, poll_sec: float = 0.01) -> bool:
    """Poll predicate until True or timeout_sec elapses."""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(poll_sec)
    return predicate()


class TestPerceptionAndControlUnit(unittest.TestCase):
    """Unit tests for detection, centroid, deadband, steering, saturation, and speed."""

    def test_01_green_target_detection_and_noise_rejection(self) -> None:
        frame_valid = make_synthetic_frame(target_cx=320, radius=35, add_noise_speckle=True)
        det = detect_green_target(frame_valid)
        self.assertTrue(det.valid)
        self.assertGreater(det.area, 3000.0)

        frame_noise_only = make_synthetic_frame(target_cx=None, add_noise_speckle=True)
        det_noise = detect_green_target(frame_noise_only)
        self.assertFalse(det_noise.valid)

        frame_empty = make_synthetic_frame(target_cx=None, add_noise_speckle=False)
        det_empty = detect_green_target(frame_empty)
        self.assertFalse(det_empty.valid)

    def test_02_centroid_calculation(self) -> None:
        for expected_cx in (120, 320, 520):
            frame = make_synthetic_frame(width=640, height=480, target_cx=expected_cx, target_cy=240, radius=30)
            det = detect_green_target(frame)
            self.assertTrue(det.valid)
            self.assertIsNotNone(det.cx)
            self.assertAlmostEqual(det.cx, expected_cx, delta=2)
            expected_err_px = expected_cx - 320.0
            self.assertAlmostEqual(det.error_px, expected_err_px, delta=2.0)
            self.assertAlmostEqual(det.error_norm, expected_err_px / 320.0, delta=0.01)

    def test_03_center_deadband_and_boundary_continuity(self) -> None:
        cfg = ControlConfig(deadband_norm=0.04, kp_angular=1.2, kd_angular=0.15, smoothing_alpha=0.35, max_linear_vel=0.5, max_angular_vel=0.8)

        # 1-3. Centered, small positive, small negative in-deadband inputs -> exact 0.0 angular.z
        ctrl = SteeringSpeedController(cfg)
        for small_err in (0.0, 0.02, -0.02, 0.04, -0.04):
            ctrl.reset()
            v, w = ctrl.compute(small_err, dt=1.0 / 30.0)
            self.assertEqual(w, 0.0)
            self.assertAlmostEqual(v, cfg.max_linear_vel, places=6)

        # 4. One-pixel centroid wobble around 640px center (cx = 319, 320, 321, 320) sequentially without reset
        ctrl_wobble = SteeringSpeedController(cfg)
        for cx in (319, 320, 321, 320, 319, 321):
            det = detect_green_target(make_synthetic_frame(width=640, height=480, target_cx=cx, radius=30))
            self.assertTrue(det.valid)
            self.assertLessEqual(abs(det.error_norm), cfg.deadband_norm)
            v, w = ctrl_wobble.compute(det.error_norm, dt=1.0 / 30.0)
            self.assertEqual(w, 0.0, f'Expected exact 0.0 angular.z for 1-px wobble cx={cx}, got {w}')
            self.assertAlmostEqual(v, cfg.max_linear_vel, places=6)

        # 5. Repeated near-center alternating errors across deadband -> exact 0.0 angular.z (no D leakage)
        ctrl_seq = SteeringSpeedController(cfg)
        for seq_err in (0.03, -0.03, 0.038, -0.039, 0.01, -0.02, 0.0):
            v, w = ctrl_seq.compute(seq_err, dt=1.0 / 30.0)
            self.assertEqual(w, 0.0, f'Expected exact 0.0 angular.z inside deadband for e={seq_err}, got {w}')
            self.assertAlmostEqual(v, cfg.max_linear_vel, places=6)

        # 6. Inside -> outside deadband transition uses deadband-adjusted error without jump from -0.03
        ctrl_boundary = SteeringSpeedController(cfg)
        ctrl_boundary.compute(-0.035, dt=1.0 / 30.0)  # inside deadband (prev adjusted error must stay 0.0)
        ctrl_ref = SteeringSpeedController(cfg)
        ctrl_ref.compute(0.0, dt=1.0 / 30.0)
        v_step, w_step = ctrl_boundary.compute(0.06, dt=1.0 / 30.0)
        v_ref, w_ref = ctrl_ref.compute(0.06, dt=1.0 / 30.0)
        self.assertLess(w_step, 0.0)
        self.assertAlmostEqual(w_step, w_ref, places=9)
        self.assertAlmostEqual(v_step, v_ref, places=9)

    def test_04_left_right_steering_response(self) -> None:
        cfg = ControlConfig(deadband_norm=0.04, max_angular_vel=0.8)
        # Target left of center (error_norm < 0) -> positive angular.z (turn left / CCW)
        ctrl_left = SteeringSpeedController(cfg)
        _, w_left = ctrl_left.compute(-0.5, dt=1.0 / 30.0)
        self.assertGreater(w_left, 0.0)

        # Target right of center (error_norm > 0) -> negative angular.z (turn right / CW)
        ctrl_right = SteeringSpeedController(cfg)
        _, w_right = ctrl_right.compute(0.5, dt=1.0 / 30.0)
        self.assertLess(w_right, 0.0)

    def test_05_angular_velocity_saturation(self) -> None:
        cfg = ControlConfig(max_angular_vel=0.8, kp_angular=3.0, kd_angular=0.5, smoothing_alpha=1.0)
        ctrl = SteeringSpeedController(cfg)
        for _ in range(5):
            _, w_pos = ctrl.compute(-1.0, dt=1.0 / 30.0)
            self.assertLessEqual(abs(w_pos), cfg.max_angular_vel + 1e-9)
        ctrl.reset()
        for _ in range(5):
            _, w_neg = ctrl.compute(1.0, dt=1.0 / 30.0)
            self.assertLessEqual(abs(w_neg), cfg.max_angular_vel + 1e-9)

    def test_06_speed_reduction_during_sharp_turns(self) -> None:
        cfg = ControlConfig(
            max_linear_vel=0.5,
            min_linear_vel=0.05,
            max_angular_vel=0.8,
            kp_angular=1.5,
            smoothing_alpha=1.0,
            turn_speed_gain=0.85,
        )
        ctrl = SteeringSpeedController(cfg)
        v_straight, w_straight = ctrl.compute(0.0, dt=1.0 / 30.0)
        ctrl.reset()
        v_sharp, w_sharp = ctrl.compute(1.0, dt=1.0 / 30.0)
        self.assertAlmostEqual(w_straight, 0.0, places=6)
        self.assertGreater(abs(w_sharp), 0.5)
        self.assertLess(v_sharp, v_straight * 0.5)
        self.assertGreaterEqual(v_sharp, cfg.min_linear_vel)
        self.assertLessEqual(v_straight, cfg.max_linear_vel)


class TestVisionControlROSIntegration(unittest.TestCase):
    """ROS 2 integration tests for override, watchdog (<0.5s), and video EOF."""

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    def _start_system(self, cap_override=None, video_path: Optional[str] = None):
        if video_path is not None:
            node = VisionControlNode(video_path_override=video_path)
        else:
            node = VisionControlNode(cap_override=cap_override)

        harness = HarnessClientNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.add_node(harness)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        return node, harness, executor, spin_thread

    @staticmethod
    def _stop_system(node, harness, executor, spin_thread) -> None:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        harness.destroy_node()
        node.destroy_node()

    def test_07_08_09_manual_override_stop_persistence_and_release(self) -> None:
        fake_cap = FakeStreamCapture()
        fake_cap.set_frame(make_synthetic_frame(target_cx=520))
        node, harness, executor, thread = self._start_system(cap_override=fake_cap)
        try:
            # Confirm autonomous non-zero motion first
            self.assertTrue(
                wait_until(
                    lambda: any(v > 0.0 and w < 0.0 for _, v, w in harness.snapshot()),
                    timeout_sec=3.0,
                ),
                'Expected autonomous non-zero Twist before manual override',
            )

            # Ensure DDS matched /manual_override subscription before testing override
            self.assertTrue(
                wait_until(lambda: harness.override_pub.get_subscription_count() >= 1, timeout_sec=2.0),
                '/manual_override subscriber did not match in time',
            )

            # 7. Engage manual override -> immediate zero Twist
            harness.clear_history()
            harness.publish_override(True)
            self.assertTrue(
                wait_until(
                    lambda: any(v == 0.0 and w == 0.0 for _, v, w in harness.snapshot()),
                    timeout_sec=1.0,
                ),
                'Expected immediate zero Twist on /manual_override=True',
            )

            # 8. Persistence: keep override True across multiple frame cycles (~0.5s)
            time.sleep(0.2)
            harness.clear_history()
            time.sleep(0.5)
            msgs_during_override = harness.snapshot()
            self.assertGreater(len(msgs_during_override), 0)
            for _, v, w in msgs_during_override:
                self.assertEqual(v, 0.0)
                self.assertEqual(w, 0.0)

            # 9a. Release override without valid camera input -> must stay stopped
            fake_cap.stop_frames()
            harness.clear_history()
            harness.publish_override(False)
            time.sleep(0.3)
            msgs_no_cam = harness.snapshot()
            for _, v, w in msgs_no_cam:
                self.assertEqual(v, 0.0)
                self.assertEqual(w, 0.0)

            # 9b. Resume valid camera input -> resumes autonomous tracking
            fake_cap.resume_frames(make_synthetic_frame(target_cx=520))
            harness.clear_history()
            self.assertTrue(
                wait_until(
                    lambda: any(v > 0.0 and w < 0.0 for _, v, w in harness.snapshot()),
                    timeout_sec=2.0,
                ),
                'Expected autonomous Twist to resume when override=False and valid frames arrive',
            )
        finally:
            self._stop_system(node, harness, executor, thread)

    def test_10_camera_watchdog_timeout_under_0_5s(self) -> None:
        fake_cap = FakeStreamCapture()
        fake_cap.set_frame(make_synthetic_frame(target_cx=120))
        node, harness, executor, thread = self._start_system(cap_override=fake_cap)
        try:
            self.assertTrue(
                wait_until(
                    lambda: any(v > 0.0 and w > 0.0 for _, v, w in harness.snapshot()),
                    timeout_sec=3.0,
                ),
                'Expected autonomous non-zero Twist prior to watchdog stall',
            )
            # Confirm no spurious startup watchdog trip occurred during normal streaming.
            self.assertFalse(node._watchdog_tripped, 'Watchdog should not trip during normal startup/streaming')
            self.assertFalse(any(v == 0.0 and w == 0.0 for _, v, w in harness.snapshot()),
                             'Unexpected zero Twist before camera stall')

            # Stall camera stream and record exact timestamp of last valid frame
            fake_cap.stop_frames()
            t_stall = fake_cap.last_valid_frame_time or time.monotonic()
            harness.clear_history()

            stopped = wait_until(
                lambda: any(v == 0.0 and w == 0.0 for _, v, w in harness.snapshot()),
                timeout_sec=1.5,
                poll_sec=0.005,
            )
            self.assertTrue(stopped, 'Watchdog did not publish zero Twist after frame stall')
            zero_times = [t for t, v, w in harness.snapshot() if v == 0.0 and w == 0.0]
            latency = zero_times[0] - t_stall
            print(f'[MEASURED] Watchdog stop latency after last valid frame: {latency:.4f} s')
            self.assertLess(latency, 0.35, f'Watchdog latency {latency:.4f}s exceeded 0.35s target safety margin')
            self.assertLess(latency, 0.5, f'Watchdog latency {latency:.4f}s exceeded 0.5s limit')
            self.assertGreater(latency, 0.18, 'Watchdog tripped unexpectedly early before timeout')
        finally:
            self._stop_system(node, harness, executor, thread)

    def test_11_12_video_eof_stop_and_no_autonomous_after_completion(self) -> None:
        # Build a short deterministic 15-frame green-target MP4 (~0.5s at 30 Hz)
        with tempfile.TemporaryDirectory() as tmpdir:
            video_path = os.path.join(tmpdir, 'short_green.mp4')
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            writer = cv2.VideoWriter(video_path, fourcc, 30.0, (640, 480))
            self.assertTrue(writer.isOpened())
            frame = make_synthetic_frame(target_cx=500)
            for _ in range(15):
                writer.write(frame)
            writer.release()

            node, harness, executor, thread = self._start_system(video_path=video_path)
            try:
                # 11. Verify autonomous commands appear, then EOF produces zero Twist
                self.assertTrue(
                    wait_until(
                        lambda: any(v > 0.0 for _, v, _ in harness.snapshot()),
                        timeout_sec=2.0,
                    ),
                    'Expected non-zero Twist while short test video plays',
                )
                self.assertTrue(
                    wait_until(
                        lambda: len(harness.snapshot()) >= 16 and harness.snapshot()[-1][1:] == (0.0, 0.0),
                        timeout_sec=3.0,
                    ),
                    'Expected zero Twist once short test video reaches EOF',
                )

                # 12. No autonomous commands after video completion (~0.8s post-EOF window)
                harness.clear_history()
                time.sleep(0.8)
                post_eof = harness.snapshot()
                self.assertGreater(len(post_eof), 5, 'Expected continuous safe zero heartbeats after EOF')
                for _, v, w in post_eof:
                    self.assertEqual(v, 0.0)
                    self.assertEqual(w, 0.0)
            finally:
                self._stop_system(node, harness, executor, thread)


if __name__ == '__main__':
    unittest.main(verbosity=2)
