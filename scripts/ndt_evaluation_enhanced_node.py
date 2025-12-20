#!/usr/bin/env python3
"""
NDT Evaluation Enhanced Node

Enhanced version of NDT evaluation that includes computational metrics
from the NDT diagnostics topic.

Computes and logs:
  - Position error (x, y, z, 2D, 3D)
  - Orientation error (roll, pitch, yaw)
  - Computational metrics (fitness score, iterations, processing time)
  - Adaptive NDT usage statistics
  - Statistics (mean, RMS, max, success rate)

Subscribed Topics:
  - /ndt_pose_with_covariance: Scan-to-map NDT pose
  - /ground_truth/pose: Ground truth pose
  - /ndt_diagnostics: NDT computational metrics (JSON)
  - /odometry/global: EKF fused estimate (optional)

Published Topics:
  - /ndt_evaluation/error: Real-time error metrics

Output:
  - evaluation.csv: Timestamped error log with computational metrics

Usage:
  ros2 run ndt_ekf_localization ndt_evaluation_enhanced_node.py \
    --ros-args -p output_file:=evaluation.csv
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
import json
from collections import deque


class NDTEvaluationEnhancedNode(Node):
    def __init__(self):
        super().__init__('ndt_evaluation_enhanced')

        # Declare parameters
        self.declare_parameter('output_file', 'ndt_evaluation.csv')
        self.declare_parameter('success_threshold_m', 1.0)
        self.declare_parameter('success_threshold_deg', 10.0)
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

        self.ekf_sub = self.create_subscription(
            Odometry,
            '/odometry/global',
            self.ekf_callback,
            10
        )

        # NEW: Subscribe to NDT diagnostics
        self.diag_sub = self.create_subscription(
            String,
            '/ndt_diagnostics',
            self.diagnostics_callback,
            10
        )

        # Publishers
        self.error_pub = self.create_publisher(String, '/ndt_evaluation/error', 10)

        # State buffers (for time synchronization)
        self.gt_buffer = deque(maxlen=1000)
        self.ndt_buffer = deque(maxlen=100)
        self.ekf_buffer = deque(maxlen=100)
        self.diagnostics_buffer = deque(maxlen=1000)  # NEW: Diagnostic data buffer

        # Statistics
        self.ndt_errors = []
        self.ekf_errors = []
        self.evaluation_count = 0

        # CSV file with enhanced header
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
            'fitness_score', 'iterations', 'processing_time_ms',
            'adaptive_triggered', 'multi_scale_levels'  # NEW: Computational metrics
        ])

        # Timer for statistics publishing
        self.stats_timer = self.create_timer(1.0 / self.publish_rate, self.publish_statistics)

        self.get_logger().info('NDT Evaluation Enhanced Node initialized')
        self.get_logger().info(f'  Output file: {self.output_file}')
        self.get_logger().info(f'  Success thresholds: {self.success_threshold_m}m, {self.success_threshold_deg}°')
        self.get_logger().info('  Enhanced with computational metrics from /ndt_diagnostics')

    def gt_callback(self, msg):
        """Store ground truth poses"""
        self.gt_buffer.append(msg)

    def diagnostics_callback(self, msg):
        """Store NDT diagnostic data (JSON format)"""
        try:
            diag_data = json.loads(msg.data)
            self.diagnostics_buffer.append(diag_data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Failed to parse diagnostics: {msg.data}')

    def ndt_callback(self, msg):
        """Evaluate NDT scan-to-map pose"""
        self.ndt_buffer.append(msg)
        self.evaluate_pose(msg, 'ndt_scan_map', self.ndt_errors)

    def ekf_callback(self, msg):
        """Evaluate EKF fused estimate"""
        self.ekf_buffer.append(msg)
        # Convert Odometry to PoseWithCovarianceStamped
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header = msg.header
        pose_msg.pose = msg.pose
        self.evaluate_pose(pose_msg, 'ekf_filtered', self.ekf_errors)

    def find_matching_diagnostics(self, timestamp):
        """Find diagnostic data matching timestamp within tolerance"""
        if len(self.diagnostics_buffer) == 0:
            return None

        target_sec = timestamp.sec + timestamp.nanosec * 1e-9
        best_diag = None
        best_diff = float('inf')

        for diag in self.diagnostics_buffer:
            diff = abs(diag['timestamp'] - target_sec)
            if diff < best_diff and diff < self.time_sync_tolerance:
                best_diff = diff
                best_diag = diag

        return best_diag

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

        # NEW: Find matching diagnostics
        diag = self.find_matching_diagnostics(est_msg.header.stamp)

        # Write to CSV with enhanced columns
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
            # NEW: Computational metrics from diagnostics
            f'{diag["fitness_score"]:.4f}' if diag and 'fitness_score' in diag else '',
            f'{diag["iterations"]}' if diag and 'iterations' in diag else '',
            f'{diag["processing_time_ms"]:.2f}' if diag and 'processing_time_ms' in diag else '',
            f'{diag["adaptive_triggered"]}' if diag and 'adaptive_triggered' in diag else '',
            f'{diag["multi_scale_levels"]}' if diag and 'multi_scale_levels' in diag else '',
        ])

        self.evaluation_count += 1

        # Periodic logging with computational metrics
        if self.evaluation_count % 50 == 0:
            log_msg = (
                f'[{source}] Eval #{self.evaluation_count} | '
                f'Pos 2D: {pos_2d_error:.3f}m, 3D: {pos_3d_error:.3f}m | '
                f'Orient: {total_orient_error_deg:.2f}°'
            )
            if diag:
                log_msg += (
                    f' | Fitness: {diag.get("fitness_score", 0):.3f}, '
                    f'Iters: {diag.get("iterations", 0)}, '
                    f'Time: {diag.get("processing_time_ms", 0):.1f}ms'
                )
                if diag.get('adaptive_triggered', False):
                    log_msg += f' | ADAPTIVE({diag.get("multi_scale_levels", 0)} levels)'
            self.get_logger().info(log_msg)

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

        # EKF stats
        if len(self.ekf_errors) > 0:
            stats = self.compute_statistics(self.ekf_errors)
            msg_lines.append('\nEKF Filtered:')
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
    node = NDTEvaluationEnhancedNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
