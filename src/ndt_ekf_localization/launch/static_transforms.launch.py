#!/usr/bin/env python3
"""
Static TF transforms for M2DGR sensor configuration.
Loads transforms from sensor_calibration.yaml and publishes them.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import yaml


def load_sensor_calibration(config_path):
    """Load static transforms from YAML config."""
    if not os.path.exists(config_path):
        print(f"Warning: Config file not found: {config_path}")
        return []

    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)

    return config.get('static_transforms', [])


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('ndt_ekf_localization')
    config_file = os.path.join(pkg_dir, 'config', 'sensor_calibration.yaml')

    # Load transforms
    transforms = load_sensor_calibration(config_file)

    if not transforms:
        print("Warning: No static transforms found in sensor_calibration.yaml")
        print("Using default sensor mounting positions")
        # Default transforms if config not found
        transforms = [
            {
                'parent_frame': 'base_link',
                'child_frame': 'velodyne',
                'translation': {'x': 0.0, 'y': 0.0, 'z': 1.8},
                'rotation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
            },
            {
                'parent_frame': 'base_link',
                'child_frame': 'imu_link',
                'translation': {'x': 0.0, 'y': 0.0, 'z': 0.5},
                'rotation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
            },
            {
                'parent_frame': 'base_link',
                'child_frame': 'gps_link',
                'translation': {'x': 0.0, 'y': 0.0, 'z': 2.0},
                'rotation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
            }
        ]

    # Create static_transform_publisher nodes for each transform
    tf_nodes = []

    for tf in transforms:
        parent = tf['parent_frame']
        child = tf['child_frame']
        trans = tf['translation']
        rot = tf['rotation']

        # Use named arguments to avoid ambiguity in ROS2 Humble
        node = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'static_tf_{parent}_to_{child}',
            arguments=[
                '--x', str(trans['x']),
                '--y', str(trans['y']),
                '--z', str(trans['z']),
                '--qx', str(rot['x']),
                '--qy', str(rot['y']),
                '--qz', str(rot['z']),
                '--qw', str(rot['w']),
                '--frame-id', parent,
                '--child-frame-id', child
            ],
            output='log'
        )
        tf_nodes.append(node)

    print(f"Loaded {len(tf_nodes)} static transform(s)")

    return LaunchDescription(tf_nodes)
