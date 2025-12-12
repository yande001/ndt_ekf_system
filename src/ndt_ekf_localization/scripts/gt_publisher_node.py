#!/usr/bin/env python3
"""
Ground Truth Publisher Node for M2DGR Dataset.

Reads ground truth poses from ENU text file and publishes:
- nav_msgs/Path: Full trajectory
- geometry_msgs/PoseStamped: Current pose
- TF transform: map -> odom -> base_link

Synchronizes with rosbag playback using /clock topic.
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import ClockType
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from tf2_ros import TransformBroadcaster
import numpy as np
from pathlib import Path as FilePath


class GroundTruthPublisher(Node):
    def __init__(self):
        super().__init__('gt_publisher_node')

        # Declare parameters
        self.declare_parameter('gt_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('publish_rate', 100.0)  # Hz, matches GT frequency
        self.declare_parameter('publish_tf', True)
        # Note: use_sim_time is a global ROS parameter, don't declare it
        self.declare_parameter('publish_path_rate', 1.0)  # Hz for path republishing

        # Get parameters
        gt_file = self.get_parameter('gt_file').value
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value
        publish_rate = self.get_parameter('publish_rate').value
        path_rate = self.get_parameter('publish_path_rate').value

        if not gt_file:
            self.get_logger().error('gt_file parameter is required!')
            raise ValueError('gt_file parameter must be specified')

        # Load ground truth data
        self.get_logger().info(f'Loading ground truth from: {gt_file}')
        self.load_ground_truth(gt_file)

        # Publishers
        self.pose_pub = self.create_publisher(
            PoseStamped, '/ground_truth/pose', 10
        )
        self.path_pub = self.create_publisher(
            Path, '/ground_truth/path', 10
        )

        # TF broadcaster
        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)

        # Create full path message (publish periodically for late subscribers)
        self.path_msg = self.create_path_message()

        # Timer for pose publishing (synchronized with bag playback)
        self.current_index = 0
        timer_period = 1.0 / publish_rate
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # Timer for path republishing
        path_timer_period = 1.0 / path_rate
        self.path_timer = self.create_timer(path_timer_period, self.publish_path)

        self.get_logger().info(
            f'Ground truth publisher initialized with {len(self.timestamps)} poses'
        )
        self.get_logger().info(f'Publishing pose at {publish_rate} Hz')
        self.get_logger().info(f'Publishing path at {path_rate} Hz')

    def load_ground_truth(self, gt_file):
        """Load ground truth data from ENU text file."""
        try:
            # Skip header line if present (starts with "timestamp" text)
            with open(gt_file, 'r') as f:
                first_line = f.readline().strip()
                skip_rows = 1 if first_line.startswith('timestamp') else 0

            data = np.loadtxt(gt_file, skiprows=skip_rows)
        except Exception as e:
            self.get_logger().error(f'Failed to load ground truth file: {e}')
            raise

        if data.shape[1] != 8:
            raise ValueError(f'Expected 8 columns in GT file, got {data.shape[1]}')

        self.timestamps = data[:, 0]
        self.positions = data[:, 1:4]    # east, north, up
        self.quaternions = data[:, 4:8]  # qx, qy, qz, qw

        self.get_logger().info(f'Loaded {len(self.timestamps)} poses')
        self.get_logger().info(
            f'Time span: {self.timestamps[0]:.3f}s to {self.timestamps[-1]:.3f}s'
        )
        self.get_logger().info(
            f'Duration: {self.timestamps[-1] - self.timestamps[0]:.1f}s'
        )

    def create_path_message(self):
        """Create the complete ground truth trajectory as a Path message."""
        path_msg = Path()
        path_msg.header.frame_id = self.map_frame

        for i in range(len(self.timestamps)):
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = self.map_frame
            # Use ground truth timestamp
            pose_stamped.header.stamp = self.timestamp_to_msg(self.timestamps[i])

            pose_stamped.pose.position.x = self.positions[i, 0]
            pose_stamped.pose.position.y = self.positions[i, 1]
            pose_stamped.pose.position.z = self.positions[i, 2]

            pose_stamped.pose.orientation.x = self.quaternions[i, 0]
            pose_stamped.pose.orientation.y = self.quaternions[i, 1]
            pose_stamped.pose.orientation.z = self.quaternions[i, 2]
            pose_stamped.pose.orientation.w = self.quaternions[i, 3]

            path_msg.poses.append(pose_stamped)

        return path_msg

    def publish_path(self):
        """Periodically publish the full trajectory path."""
        # Update header timestamp to current time
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path_msg)

    def timer_callback(self):
        """Publish current ground truth pose based on sim time."""
        # Get current simulation time
        current_time = self.get_clock().now()
        current_sec = current_time.nanoseconds / 1e9

        # Find closest timestamp in ground truth
        idx = np.searchsorted(self.timestamps, current_sec)

        if idx >= len(self.timestamps):
            # Reached end of ground truth
            return

        # Clamp to valid range
        idx = min(idx, len(self.timestamps) - 1)
        self.current_index = idx

        # Create and publish PoseStamped
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = self.map_frame
        pose_msg.header.stamp = current_time.to_msg()

        pose_msg.pose.position.x = self.positions[idx, 0]
        pose_msg.pose.position.y = self.positions[idx, 1]
        pose_msg.pose.position.z = self.positions[idx, 2]

        pose_msg.pose.orientation.x = self.quaternions[idx, 0]
        pose_msg.pose.orientation.y = self.quaternions[idx, 1]
        pose_msg.pose.orientation.z = self.quaternions[idx, 2]
        pose_msg.pose.orientation.w = self.quaternions[idx, 3]

        self.pose_pub.publish(pose_msg)

        # Publish TF transform: map -> odom -> base_link
        if self.publish_tf:
            self.publish_transforms(current_time, idx)

    def publish_transforms(self, stamp, idx):
        """Publish TF transforms for visualization."""
        # Transform: odom -> base_link (ground truth pose)
        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame

        t.transform.translation.x = self.positions[idx, 0]
        t.transform.translation.y = self.positions[idx, 1]
        t.transform.translation.z = self.positions[idx, 2]

        t.transform.rotation.x = self.quaternions[idx, 0]
        t.transform.rotation.y = self.quaternions[idx, 1]
        t.transform.rotation.z = self.quaternions[idx, 2]
        t.transform.rotation.w = self.quaternions[idx, 3]

        self.tf_broadcaster.sendTransform(t)

        # Transform: map -> odom (identity for GT playback)
        t_map_odom = TransformStamped()
        t_map_odom.header.stamp = stamp.to_msg()
        t_map_odom.header.frame_id = self.map_frame
        t_map_odom.child_frame_id = self.odom_frame

        t_map_odom.transform.translation.x = 0.0
        t_map_odom.transform.translation.y = 0.0
        t_map_odom.transform.translation.z = 0.0

        t_map_odom.transform.rotation.x = 0.0
        t_map_odom.transform.rotation.y = 0.0
        t_map_odom.transform.rotation.z = 0.0
        t_map_odom.transform.rotation.w = 1.0

        self.tf_broadcaster.sendTransform(t_map_odom)

    def timestamp_to_msg(self, timestamp):
        """Convert float timestamp to ROS Time message."""
        sec = int(timestamp)
        nanosec = int((timestamp - sec) * 1e9)
        return Time(seconds=sec, nanoseconds=nanosec, clock_type=ClockType.ROS_TIME).to_msg()


def main(args=None):
    rclpy.init(args=args)

    try:
        node = GroundTruthPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
        return 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == '__main__':
    exit(main())
