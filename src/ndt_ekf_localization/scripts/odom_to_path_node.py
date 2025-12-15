#!/usr/bin/env python3
"""
Odometry to Path Converter Node

Converts nav_msgs/Odometry messages to nav_msgs/Path for RViz visualization.
Accumulates all poses into a path that grows over time.

Usage:
  ros2 run ndt_ekf_localization odom_to_path_node.py \
    --ros-args -p odom_topic:=/odometry/global -p path_topic:=/ekf_global_path
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class OdomToPathNode(Node):
    """Convert Odometry messages to Path for visualization."""

    def __init__(self):
        super().__init__('odom_to_path')

        # Parameters
        self.declare_parameter('odom_topic', '/odometry/global')
        self.declare_parameter('path_topic', '/ekf_global_path')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('max_poses', 10000)  # Limit path length
        self.declare_parameter('min_distance', 0.05)  # Min distance between poses (m)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.path_topic = self.get_parameter('path_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.max_poses = self.get_parameter('max_poses').value
        self.min_distance = self.get_parameter('min_distance').value

        # Path message
        self.path = Path()
        self.path.header.frame_id = self.frame_id

        # Last pose for distance filtering
        self.last_x = None
        self.last_y = None

        # QoS for reliable communication
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Subscriber
        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            qos
        )

        # Publisher
        self.path_pub = self.create_publisher(Path, self.path_topic, qos)

        self.get_logger().info(
            f'Odom-to-Path converter started: {self.odom_topic} -> {self.path_topic}'
        )

    def odom_callback(self, msg: Odometry):
        """Convert odometry to path pose and publish."""
        # Extract position
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Distance filtering - only add if moved enough
        if self.last_x is not None and self.last_y is not None:
            dist = ((x - self.last_x)**2 + (y - self.last_y)**2)**0.5
            if dist < self.min_distance:
                return  # Skip this pose

        # Create PoseStamped from Odometry
        pose_stamped = PoseStamped()
        pose_stamped.header = msg.header
        pose_stamped.header.frame_id = self.frame_id
        pose_stamped.pose = msg.pose.pose

        # Add to path
        self.path.poses.append(pose_stamped)
        self.last_x = x
        self.last_y = y

        # Limit path length
        if len(self.path.poses) > self.max_poses:
            self.path.poses = self.path.poses[-self.max_poses:]

        # Update header timestamp
        self.path.header.stamp = msg.header.stamp

        # Publish
        self.path_pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToPathNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
