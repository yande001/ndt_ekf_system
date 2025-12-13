#!/usr/bin/env python3
"""
NDT Evaluation Node

Real-time evaluation of NDT localization against ground truth.

Computes and logs:
  - Position error (x, y, z, 2D, 3D)
  - Orientation error (roll, pitch, yaw)
  - Statistics (mean, RMS, max, success rate)
  - Comparison: scan-to-map vs scan-to-scan vs EKF

Subscribed Topics:
  - /ndt_pose_with_covariance: Scan-to-map NDT pose
  - /ground_truth/pose: Ground truth pose
  - /ndt_odom: Scan-to-scan odometry (optional)
  - /odometry/global: EKF fused estimate (optional)

Published Topics:
  - /ndt_evaluation/error: Real-time error metrics

Output:
  - ndt_evaluation.csv: Timestamped error log

Usage:
  ros2 run ndt_ekf_localization ndt_evaluation_node.py \
    --ros-args -p output_file:=ndt_evaluation.csv
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import numpy as np
from scipy.spatial.transform import Rotation
import csv
import math
from collections import deque


class NDTEvaluationNode(Node):
    def __init__(self):
        super().__init__('ndt_evaluation')

        # Declare parameters
        self.declare_parameter('output_file', 'ndt_evaluation.csv')
        self.declare_parameter('success_threshold_m', 1.0)  # Position error threshold
        self.declare_parameter('success_threshold_deg', 10.0)  # Orientation error threshold
        self.declare_parameter('publish_rate_hz', 1.0)
        self.declare_parameter('time_sync_tolerance_ms', 100.0)

        # Get parameters
        self.output_file = self.get_parameter('output_file').value
        self.success_threshold_m = self.get_parameter('success_threshold_m').value
        self.success_threshold_deg = self.get_parameter('success_threshold_deg').value
        self.publish_rate = self.get_parameter('publish_rate_hz').value
        self.time_sync_tolerance = self.get_parameter('time_sync_tolerance_ms').value * 1e-3

        # Subscribers
        self.ndt_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/ndt_pose_with_covariance',
            self.ndt_callback,
            10
        )

        self.gt_sub = self.create_subscription(
            PoseStamped,
            '/ground_truth/pose',
            self.gt_callback,
            10
        )

        self.scan_odom_sub = self.create_subscription(
            Odometry,
            '/ndt_odom',
            self.scan_odom_callback,
            10
        )

        self.ekf_sub = self.create_subscription(
            Odometry,
            '/odometry/global',
            self.ekf_callback,
            10
        )

        # Publishers
        self.error_pub = self.create_publisher(String, '/ndt_evaluation/error', 10)

        # State buffers (for time synchronization)
        self.gt_buffer = deque(maxlen=1000)
        self.ndt_buffer = deque(maxlen=100)
        self.scan_odom_buffer = deque(maxlen=100)
        self.ekf_buffer = deque(maxlen=100)

        # Statistics
        self.ndt_errors = []
        self.scan_errors = []
        self.ekf_errors = []
        self.evaluation_count = 0

        # CSV file
        self.csv_file = open(self.output_file, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'timestamp', 'source',
            'pos_x_error', 'pos_y_error', 'pos_z_error',
            'pos_2d_error', 'pos_3d_error',
            'roll_error_deg', 'pitch_error_deg', 'yaw_error_deg',
            'orient_error_deg',
            'gt_x', 'gt_y', 'gt_z',
            'est_x', 'est_y', 'est_z',
        ])

        # Timer for statistics publishing
        self.stats_timer = self.create_timer(1.0 / self.publish_rate, self.publish_statistics)

        self.get_logger().info('NDT Evaluation Node initialized')
        self.get_logger().info(f'  Output file: {self.output_file}')
        self.get_logger().info(f'  Success thresholds: {self.success_threshold_m}m, {self.success_threshold_deg}°')

    def gt_callback(self, msg):
        """Store ground truth poses"""
        self.gt_buffer.append(msg)

    def ndt_callback(self, msg):
        """Evaluate NDT scan-to-map pose"""
        self.ndt_buffer.append(msg)
        self.evaluate_pose(msg, 'ndt_scan_map', self.ndt_errors)

    def scan_odom_callback(self, msg):
        """Evaluate NDT scan-to-scan odometry"""
        self.scan_odom_buffer.append(msg)
        # Convert Odometry to PoseWithCovarianceStamped
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header = msg.header
        pose_msg.pose = msg.pose
        self.evaluate_pose(pose_msg, 'ndt_scan_scan', self.scan_errors)

    def ekf_callback(self, msg):
        """Evaluate EKF fused estimate"""
        self.ekf_buffer.append(msg)
        # Convert Odometry to PoseWithCovarianceStamped
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header = msg.header
        pose_msg.pose = msg.pose
        self.evaluate_pose(pose_msg, 'ekf_global', self.ekf_errors)

    def evaluate_pose(self, est_msg, source, error_list):
        """Evaluate estimated pose against ground truth"""
        # Find matching ground truth pose
        gt_msg = self.find_closest_gt(est_msg.header.stamp)
        if gt_msg is None:
            return

        # Extract positions
        gt_pos = np.array([gt_msg.pose.position.x,
                          gt_msg.pose.position.y,
                          gt_msg.pose.position.z])

        est_pos = np.array([est_msg.pose.pose.position.x,
                           est_msg.pose.pose.position.y,
                           est_msg.pose.pose.position.z])

        # Position errors
        pos_error = est_pos - gt_pos
        pos_2d_error = np.linalg.norm(pos_error[:2])
        pos_3d_error = np.linalg.norm(pos_error)

        # Extract orientations
        gt_quat = [gt_msg.pose.orientation.x,
                   gt_msg.pose.orientation.y,
                   gt_msg.pose.orientation.z,
                   gt_msg.pose.orientation.w]

        est_quat = [est_msg.pose.pose.orientation.x,
                    est_msg.pose.pose.orientation.y,
                    est_msg.pose.pose.orientation.z,
                    est_msg.pose.pose.orientation.w]

        # Orientation errors
        gt_euler = Rotation.from_quat(gt_quat).as_euler('xyz')
        est_euler = Rotation.from_quat(est_quat).as_euler('xyz')

        orient_error = self.normalize_angles(est_euler - gt_euler)
        orient_error_deg = np.degrees(orient_error)

        # Total orientation error (angular distance)
        gt_rot = Rotation.from_quat(gt_quat)
        est_rot = Rotation.from_quat(est_quat)
        rel_rot = est_rot * gt_rot.inv()
        total_orient_error_deg = np.degrees(rel_rot.magnitude())

        # Store error metrics
        error_metrics = {
            'pos_2d': pos_2d_error,
            'pos_3d': pos_3d_error,
            'orient': total_orient_error_deg
        }
        error_list.append(error_metrics)

        # Keep only recent errors (last 1000)
        if len(error_list) > 1000:
            error_list.pop(0)

        # Write to CSV
        timestamp = est_msg.header.stamp.sec + est_msg.header.stamp.nanosec * 1e-9
        self.csv_writer.writerow([
            f'{timestamp:.6f}',
            source,
            f'{pos_error[0]:.4f}',
            f'{pos_error[1]:.4f}',
            f'{pos_error[2]:.4f}',
            f'{pos_2d_error:.4f}',
            f'{pos_3d_error:.4f}',
            f'{orient_error_deg[0]:.2f}',
            f'{orient_error_deg[1]:.2f}',
            f'{orient_error_deg[2]:.2f}',
            f'{total_orient_error_deg:.2f}',
            f'{gt_pos[0]:.4f}',
            f'{gt_pos[1]:.4f}',
            f'{gt_pos[2]:.4f}',
            f'{est_pos[0]:.4f}',
            f'{est_pos[1]:.4f}',
            f'{est_pos[2]:.4f}',
        ])

        self.evaluation_count += 1

        # Periodic logging
        if self.evaluation_count % 50 == 0:
            self.get_logger().info(
                f'[{source}] Eval #{self.evaluation_count} | '
                f'Pos 2D: {pos_2d_error:.3f}m, 3D: {pos_3d_error:.3f}m | '
                f'Orient: {total_orient_error_deg:.2f}°'
            )

    def find_closest_gt(self, timestamp):
        """Find ground truth pose closest to timestamp"""
        if len(self.gt_buffer) == 0:
            return None

        target_sec = timestamp.sec + timestamp.nanosec * 1e-9

        # Find closest timestamp
        best_msg = None
        best_diff = float('inf')

        for gt_msg in self.gt_buffer:
            gt_sec = gt_msg.header.stamp.sec + gt_msg.header.stamp.nanosec * 1e-9
            diff = abs(gt_sec - target_sec)

            if diff < best_diff:
                best_diff = diff
                best_msg = gt_msg

        # Check if within tolerance
        if best_diff > self.time_sync_tolerance:
            return None

        return best_msg

    def normalize_angles(self, angles):
        """Normalize angles to [-pi, pi]"""
        return (angles + np.pi) % (2 * np.pi) - np.pi

    def compute_statistics(self, error_list):
        """Compute error statistics"""
        if len(error_list) == 0:
            return None

        pos_2d_errors = [e['pos_2d'] for e in error_list]
        pos_3d_errors = [e['pos_3d'] for e in error_list]
        orient_errors = [e['orient'] for e in error_list]

        # Success rate (within thresholds)
        success_count = sum(1 for e in error_list
                          if e['pos_2d'] < self.success_threshold_m
                          and e['orient'] < self.success_threshold_deg)
        success_rate = 100.0 * success_count / len(error_list)

        return {
            'count': len(error_list),
            'pos_2d_mean': np.mean(pos_2d_errors),
            'pos_2d_rms': np.sqrt(np.mean(np.square(pos_2d_errors))),
            'pos_2d_max': np.max(pos_2d_errors),
            'pos_3d_mean': np.mean(pos_3d_errors),
            'pos_3d_rms': np.sqrt(np.mean(np.square(pos_3d_errors))),
            'pos_3d_max': np.max(pos_3d_errors),
            'orient_mean': np.mean(orient_errors),
            'orient_rms': np.sqrt(np.mean(np.square(orient_errors))),
            'orient_max': np.max(orient_errors),
            'success_rate': success_rate
        }

    def publish_statistics(self):
        """Publish summary statistics"""
        if self.evaluation_count == 0:
            return

        msg_lines = [f'\n=== NDT Evaluation Statistics ({self.evaluation_count} samples) ===']

        # NDT scan-to-map stats
        if len(self.ndt_errors) > 0:
            stats = self.compute_statistics(self.ndt_errors)
            msg_lines.append('\nNDT Scan-to-Map:')
            msg_lines.append(f'  Position 2D: mean={stats["pos_2d_mean"]:.3f}m, '
                           f'RMS={stats["pos_2d_rms"]:.3f}m, max={stats["pos_2d_max"]:.3f}m')
            msg_lines.append(f'  Orientation: mean={stats["orient_mean"]:.2f}°, '
                           f'RMS={stats["orient_rms"]:.2f}°, max={stats["orient_max"]:.2f}°')
            msg_lines.append(f'  Success rate: {stats["success_rate"]:.1f}% '
                           f'(< {self.success_threshold_m}m, < {self.success_threshold_deg}°)')

        # NDT scan-to-scan stats
        if len(self.scan_errors) > 0:
            stats = self.compute_statistics(self.scan_errors)
            msg_lines.append('\nNDT Scan-to-Scan:')
            msg_lines.append(f'  Position 2D: mean={stats["pos_2d_mean"]:.3f}m, '
                           f'RMS={stats["pos_2d_rms"]:.3f}m, max={stats["pos_2d_max"]:.3f}m')
            msg_lines.append(f'  Orientation: mean={stats["orient_mean"]:.2f}°, '
                           f'RMS={stats["orient_rms"]:.2f}°, max={stats["orient_max"]:.2f}°')

        # EKF stats
        if len(self.ekf_errors) > 0:
            stats = self.compute_statistics(self.ekf_errors)
            msg_lines.append('\nEKF Global:')
            msg_lines.append(f'  Position 2D: mean={stats["pos_2d_mean"]:.3f}m, '
                           f'RMS={stats["pos_2d_rms"]:.3f}m, max={stats["pos_2d_max"]:.3f}m')
            msg_lines.append(f'  Orientation: mean={stats["orient_mean"]:.2f}°, '
                           f'RMS={stats["orient_rms"]:.2f}°, max={stats["orient_max"]:.2f}°')

        msg_text = '\n'.join(msg_lines)
        self.error_pub.publish(String(data=msg_text))

    def __del__(self):
        """Cleanup: close CSV file"""
        if hasattr(self, 'csv_file'):
            self.csv_file.close()
            self.get_logger().info(f'Evaluation data saved to: {self.output_file}')


def main(args=None):
    rclpy.init(args=args)
    node = NDTEvaluationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
