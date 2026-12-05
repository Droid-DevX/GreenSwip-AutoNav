#!/usr/bin/env python3
"""Automated validation suite for GreenSwip AutoNav Module A (Localization & TF).

Verifies topic discovery, message types, sensor reception, filtered odometry
continuity/smoothness, TF2 tree resolution, and EKF diagnostics without relying
on fragile fixed-sleep assumptions.
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformException, TransformListener


EXPECTED_TOPICS: Dict[str, str] = {
    '/wheel/odom': 'nav_msgs/msg/Odometry',
    '/imu/data': 'sensor_msgs/msg/Imu',
    '/wheel/odom/conditioned': 'nav_msgs/msg/Odometry',
    '/imu/data/conditioned': 'sensor_msgs/msg/Imu',
    '/odometry/filtered': 'nav_msgs/msg/Odometry',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/diagnostics': 'diagnostic_msgs/msg/DiagnosticArray',
}

REQUIRED_TFS: List[Tuple[str, str]] = [
    ('odom', 'base_footprint'),
    ('base_footprint', 'base_link'),
    ('base_link', 'imu_link'),
    ('base_footprint', 'imu_link'),
]


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion (x, y, z, w) to planar yaw in radians."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class ModuleAValidator(Node):
    """ROS 2 node that collects topic, message, TF, and diagnostic evidence."""

    def __init__(self) -> None:
        super().__init__('module_a_validator')
        self.wheel_odom_msgs: List[Odometry] = []
        self.imu_msgs: List[Imu] = []
        self.cond_odom_msgs: List[Odometry] = []
        self.cond_imu_msgs: List[Imu] = []
        self.filtered_msgs: List[Odometry] = []
        self.diag_msgs: List[DiagnosticArray] = []

        sensor_qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        reliable_qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(Odometry, '/wheel/odom', self.wheel_odom_msgs.append, sensor_qos)
        self.create_subscription(Imu, '/imu/data', self.imu_msgs.append, sensor_qos)
        self.create_subscription(Odometry, '/wheel/odom/conditioned', self.cond_odom_msgs.append, reliable_qos)
        self.create_subscription(Imu, '/imu/data/conditioned', self.cond_imu_msgs.append, reliable_qos)
        self.create_subscription(Odometry, '/odometry/filtered', self.filtered_msgs.append, reliable_qos)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.diag_msgs.append, reliable_qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def spin_until(self, predicate, timeout_sec: float) -> bool:
        """Spin until predicate() is True or timeout_sec elapses."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return predicate()


def run_validation(startup_timeout: float, sustain_window: float) -> int:
    """Execute Module A checks and print PASS/FAIL/NOT VERIFIED summary."""
    results: List[Tuple[str, str, str]] = []
    node = ModuleAValidator()

    try:
        # 1 & 2. Topic existence and message types
        discovered: Dict[str, List[str]] = {}

        def all_topics_present() -> bool:
            nonlocal discovered
            discovered = dict(node.get_topic_names_and_types())
            return all(topic in discovered for topic in EXPECTED_TOPICS)

        topics_ok = node.spin_until(all_topics_present, startup_timeout)
        missing_topics = [t for t in EXPECTED_TOPICS if t not in discovered]
        if topics_ok:
            results.append(('Required topics exist', 'PASS', f'All {len(EXPECTED_TOPICS)} topics discovered'))
        else:
            results.append(('Required topics exist', 'FAIL', f'Missing topics: {missing_topics}'))

        type_mismatches = []
        not_discovered = []
        for topic, expected_type in EXPECTED_TOPICS.items():
            if topic not in discovered:
                not_discovered.append(topic)
            elif expected_type not in discovered[topic]:
                type_mismatches.append(f'{topic}: got {discovered[topic]}, expected {expected_type}')

        if not_discovered and not type_mismatches:
            results.append(('Expected message types are correct', 'NOT VERIFIED', f'Topics missing: {not_discovered}'))
        elif type_mismatches:
            results.append(('Expected message types are correct', 'FAIL', '; '.join(type_mismatches)))
        else:
            results.append(('Expected message types are correct', 'PASS', 'All topic types match expected ROS 2 interfaces'))

        # 3. Wait for raw and covariance-conditioned sensor messages
        sensors_ok = node.spin_until(
            lambda: (
                len(node.wheel_odom_msgs) >= 5
                and len(node.imu_msgs) >= 5
                and len(node.cond_odom_msgs) >= 5
                and len(node.cond_imu_msgs) >= 5
            ),
            startup_timeout,
        )
        if sensors_ok:
            cond_o = node.cond_odom_msgs[-1]
            cond_i = node.cond_imu_msgs[-1]
            cov_ok = (
                all(cond_o.pose.covariance[idx] > 0.0 for idx in (0, 7, 14, 21, 28, 35))
                and all(cond_o.twist.covariance[idx] > 0.0 for idx in (0, 7, 14, 21, 28, 35))
                and all(cond_i.angular_velocity_covariance[idx] > 0.0 for idx in (0, 4, 8))
            )
            if cov_ok:
                results.append((
                    'Sensor messages and positive covariances received',
                    'PASS',
                    (
                        f'/wheel/odom={len(node.wheel_odom_msgs)}, /imu/data={len(node.imu_msgs)}, '
                        f'conditioned=(odom:{len(node.cond_odom_msgs)}, imu:{len(node.cond_imu_msgs)}, '
                        f'vx_var={cond_o.twist.covariance[0]:.3f})'
                    ),
                ))
            else:
                results.append((
                    'Sensor messages and positive covariances received',
                    'FAIL',
                    'Conditioned sensor messages still contain non-positive diagonal covariances',
                ))
        else:
            results.append((
                'Sensor messages and positive covariances received',
                'FAIL',
                (
                    f'Timeout waiting for sensors (raw={len(node.wheel_odom_msgs)}/{len(node.imu_msgs)}, '
                    f'cond={len(node.cond_odom_msgs)}/{len(node.cond_imu_msgs)})'
                ),
            ))

        filtered_init_ok = node.spin_until(lambda: len(node.filtered_msgs) >= 2, startup_timeout)
        if filtered_init_ok:
            sample = node.filtered_msgs[-1]
            frame_ok = (sample.header.frame_id == 'odom' and sample.child_frame_id == 'base_footprint')
            q = sample.pose.pose.orientation
            q_norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
            if frame_ok and abs(q_norm - 1.0) < 1e-3:
                results.append((
                    'Filtered odometry is received',
                    'PASS',
                    f'Received {len(node.filtered_msgs)} msgs (odom->base_footprint, |q|={q_norm:.6f})',
                ))
            else:
                results.append((
                    'Filtered odometry is received',
                    'FAIL',
                    f'Unexpected frames ({sample.header.frame_id}->{sample.child_frame_id}) or |q|={q_norm:.6f}',
                ))
        else:
            results.append(('Filtered odometry is received', 'FAIL', 'No /odometry/filtered messages received'))

        # 5. Required TF transforms
        tf_failures: List[str] = []
        tf_details: List[str] = []
        for target, source in REQUIRED_TFS:
            ok = node.spin_until(
                lambda t=target, s=source: node.tf_buffer.can_transform(t, s, rclpy.time.Time()),
                timeout_sec=5.0,
            )
            if not ok:
                tf_failures.append(f'{target}->{source}')
                continue
            try:
                tr = node.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
                t_xyz = tr.transform.translation
                tf_details.append(f'{target}->{source}=({t_xyz.x:.3f},{t_xyz.y:.3f},{t_xyz.z:.3f})')
            except TransformException as exc:
                tf_failures.append(f'{target}->{source}: {exc}')

        if not tf_failures:
            results.append(('Required TF transforms are available', 'PASS', '; '.join(tf_details)))
        else:
            results.append(('Required TF transforms are available', 'FAIL', f'Failed lookups: {tf_failures}'))

        # 6. Active & smooth filter output over sustain_window
        if not filtered_init_ok:
            results.append((
                f'Filter output remains active over {sustain_window:.1f}s interval',
                'NOT VERIFIED',
                'Skipped because initial /odometry/filtered was not received',
            ))
        else:
            start_idx = len(node.filtered_msgs)
            t_start = time.monotonic()
            node.spin_until(lambda: False, sustain_window)
            elapsed = time.monotonic() - t_start
            window_msgs = node.filtered_msgs[start_idx:]
            count = len(window_msgs)
            rate = count / elapsed if elapsed > 0 else 0.0

            if count < 2:
                results.append((
                    f'Filter output remains active over {sustain_window:.1f}s interval',
                    'FAIL',
                    f'Only {count} messages in {elapsed:.2f}s',
                ))
            else:
                max_pos_jump = 0.0
                max_yaw_jump = 0.0
                max_gap = 0.0
                non_finite = False
                yaws: List[float] = []
                for i, msg in enumerate(window_msgs):
                    p = msg.pose.pose.position
                    q = msg.pose.pose.orientation
                    if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
                        non_finite = True
                        break
                    yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
                    yaws.append(yaw)
                    if i > 0:
                        prev = window_msgs[i - 1]
                        dp = math.hypot(p.x - prev.pose.pose.position.x, p.y - prev.pose.pose.position.y)
                        dyaw = abs(normalize_angle(yaw - yaws[i - 1]))
                        dt = (
                            (msg.header.stamp.sec - prev.header.stamp.sec)
                            + (msg.header.stamp.nanosec - prev.header.stamp.nanosec) * 1e-9
                        )
                        max_pos_jump = max(max_pos_jump, dp)
                        max_yaw_jump = max(max_yaw_jump, dyaw)
                        max_gap = max(max_gap, dt)

                total_yaw_change = abs(normalize_angle(yaws[-1] - yaws[0])) if len(yaws) >= 2 else 0.0
                # Expected rate ~30 Hz, max step dt < 0.12 s, smooth motion, yaw rotating (~0.2 rad/s * window)
                if (
                    not non_finite
                    and rate >= 25.0
                    and max_gap < 0.12
                    and max_pos_jump < 0.15
                    and max_yaw_jump < 0.10
                    and total_yaw_change > 0.3
                ):
                    results.append((
                        f'Filter output remains active over {sustain_window:.1f}s interval',
                        'PASS',
                        (
                            f'{count} msgs in {elapsed:.2f}s ({rate:.2f} Hz), '
                            f'max_dt={max_gap:.4f}s, max_dp={max_pos_jump:.4f}m, '
                            f'max_dyaw={max_yaw_jump:.4f}rad, net_dyaw={total_yaw_change:.3f}rad'
                        ),
                    ))
                else:
                    results.append((
                        f'Filter output remains active over {sustain_window:.1f}s interval',
                        'FAIL',
                        (
                            f'non_finite={non_finite}, rate={rate:.2f}Hz, max_dt={max_gap:.4f}s, '
                            f'max_dp={max_pos_jump:.4f}m, max_dyaw={max_yaw_jump:.4f}rad, '
                            f'net_dyaw={total_yaw_change:.3f}rad'
                        ),
                    ))

        # 7. Diagnostics OK check
        ekf_diags = [
            st
            for arr in node.diag_msgs
            for st in arr.status
            if 'ekf_filter_node' in st.name
        ]
        if not ekf_diags:
            results.append(('EKF diagnostics report healthy status', 'NOT VERIFIED', 'No ekf_filter_node diagnostics captured'))
        else:
            latest_by_name = {st.name: st for st in ekf_diags}
            errors = [
                f'{name}: {st.message}'
                for name, st in latest_by_name.items()
                if st.level != DiagnosticStatus.OK
            ]
            if not errors:
                results.append((
                    'EKF diagnostics report healthy status',
                    'PASS',
                    f'{len(latest_by_name)} diagnostic channels at OK level',
                ))
            else:
                results.append(('EKF diagnostics report healthy status', 'FAIL', '; '.join(errors)))

    finally:
        node.destroy_node()

    print('\n=== Module A Automated Validation Results ===')
    failed = 0
    for idx, (name, status, detail) in enumerate(results, start=1):
        print(f'[{status}] Test {idx}: {name} -- {detail}')
        if status == 'FAIL':
            failed += 1
    print(f'Summary: {sum(1 for _, s, _ in results if s == "PASS")}/{len(results)} PASS, {failed} FAIL')
    return 0 if failed == 0 and all(s == 'PASS' for _, s, _ in results) else 1


def main() -> int:
    parser = argparse.ArgumentParser(description='Validate GreenSwip AutoNav Module A.')
    parser.add_argument(
        '--self-contained',
        action='store_true',
        help='Launch launch/module_a_localization.launch.py automatically for this test run.',
    )
    parser.add_argument('--startup-timeout', type=float, default=12.0, help='Max seconds for topic/sensor discovery.')
    parser.add_argument('--sustain-window', type=float, default=5.0, help='Seconds to verify continuous EKF output.')
    args = parser.parse_args()

    launch_proc: Optional[subprocess.Popen] = None
    if args.self_contained:
        repo_root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
        launch_file = os.path.join(repo_root, 'launch', 'module_a_localization.launch.py')
        launch_proc = subprocess.Popen(
            ['ros2', 'launch', launch_file],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )

    rclpy.init()
    try:
        return run_validation(args.startup_timeout, args.sustain_window)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        if launch_proc is not None:
            try:
                os.killpg(os.getpgid(launch_proc.pid), signal.SIGINT)
                launch_proc.wait(timeout=5)
            except Exception:
                try:
                    os.killpg(os.getpgid(launch_proc.pid), signal.SIGKILL)
                except Exception:
                    pass


if __name__ == '__main__':
    sys.exit(main())
