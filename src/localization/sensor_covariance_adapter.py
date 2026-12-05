#!/usr/bin/env python3
"""Non-destructive sensor covariance conditioning node for Module A.

Subscribes to /wheel/odom and /imu/data from untouched mock_sensors.py,
preserves all timestamps, frame IDs, and measurements verbatim, and populates
missing (<= 0.0) diagonal covariance entries on /wheel/odom/conditioned and
/imu/data/conditioned so robot_localization does not clamp variances to 1e-9.
"""

from typing import Sequence

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


DIAG_INDICES_6X6 = (0, 7, 14, 21, 28, 35)
DIAG_INDICES_3X3 = (0, 4, 8)


def fill_missing_diagonal(cov: Sequence[float], indices: Sequence[int], defaults: Sequence[float]) -> list:
    """Return a copy of covariance with non-positive diagonal entries filled."""
    out = [float(v) for v in cov]
    for idx, default_val in zip(indices, defaults):
        if out[idx] <= 0.0:
            out[idx] = float(default_val)
    return out


class SensorCovarianceAdapter(Node):
    """Republishes mock sensor messages with valid positive diagonal covariances."""

    def __init__(self) -> None:
        super().__init__('sensor_covariance_adapter')

        self.declare_parameter('pose_default_variances', [0.05, 0.05, 0.05, 0.05, 0.05, 0.02])
        self.declare_parameter('twist_default_variances', [0.02, 0.02, 0.05, 0.05, 0.05, 0.02])
        self.declare_parameter('imu_ori_default_variances', [0.05, 0.05, 0.05])
        self.declare_parameter('imu_gyro_default_variances', [0.01, 0.01, 0.01])
        self.declare_parameter('imu_accel_default_variances', [0.04, 0.04, 0.04])

        self._pose_defaults = [float(v) for v in self.get_parameter('pose_default_variances').value]
        self._twist_defaults = [float(v) for v in self.get_parameter('twist_default_variances').value]
        self._imu_ori_defaults = [float(v) for v in self.get_parameter('imu_ori_default_variances').value]
        self._imu_gyro_defaults = [float(v) for v in self.get_parameter('imu_gyro_default_variances').value]
        self._imu_accel_defaults = [float(v) for v in self.get_parameter('imu_accel_default_variances').value]

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._odom_pub = self.create_publisher(Odometry, '/wheel/odom/conditioned', qos)
        self._imu_pub = self.create_publisher(Imu, '/imu/data/conditioned', qos)

        self.create_subscription(Odometry, '/wheel/odom', self._odom_callback, qos)
        self.create_subscription(Imu, '/imu/data', self._imu_callback, qos)

    def _odom_callback(self, msg: Odometry) -> None:
        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose = msg.pose.pose
        out.pose.covariance = fill_missing_diagonal(msg.pose.covariance, DIAG_INDICES_6X6, self._pose_defaults)
        out.twist.twist = msg.twist.twist
        out.twist.covariance = fill_missing_diagonal(msg.twist.covariance, DIAG_INDICES_6X6, self._twist_defaults)
        self._odom_pub.publish(out)

    def _imu_callback(self, msg: Imu) -> None:
        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.orientation_covariance = fill_missing_diagonal(
            msg.orientation_covariance, DIAG_INDICES_3X3, self._imu_ori_defaults
        )
        out.angular_velocity = msg.angular_velocity
        out.angular_velocity_covariance = fill_missing_diagonal(
            msg.angular_velocity_covariance, DIAG_INDICES_3X3, self._imu_gyro_defaults
        )
        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = fill_missing_diagonal(
            msg.linear_acceleration_covariance, DIAG_INDICES_3X3, self._imu_accel_defaults
        )
        self._imu_pub.publish(out)


def main() -> None:
    rclpy.init()
    node = SensorCovarianceAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
