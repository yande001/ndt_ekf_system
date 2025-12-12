#!/usr/bin/env python3
"""
Quick launch for M2DGR gate_01 dataset with default paths.

This is a convenience launch file that includes m2dgr_visualization.launch.py
with hardcoded paths for the gate_01 sequence.

Usage:
  ros2 launch ndt_ekf_localization m2dgr_gate01_quick.launch.py

Note: Make sure you have:
1. Converted gate_01.bag to ROS2 format
2. Converted gate_01_gt.txt to ENU coordinates

Run these commands first if you haven't:
  ./scripts/convert_m2dgr_bags.sh gate_01
  python3 scripts/convert_gt_ecef_to_enu.py \\
    M2DGR_dataset/gate_01_gt.txt \\
    M2DGR_dataset/gate_01_gt_enu.txt
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_dir = get_package_share_directory('ndt_ekf_localization')

    # Default paths (user can override with launch arguments)
    default_bag_file = '/home/newslab/ndt_ekf_test/M2DGR_dataset/ros2_bags/gate_01'
    default_gt_file = '/home/newslab/ndt_ekf_test/M2DGR_dataset/gate_01_gt_enu.txt'

    # Declare override arguments
    bag_file_arg = DeclareLaunchArgument(
        'bag_file',
        default_value=default_bag_file,
        description='Override default gate_01 bag path'
    )

    gt_file_arg = DeclareLaunchArgument(
        'gt_file',
        default_value=default_gt_file,
        description='Override default gate_01 GT path'
    )

    bag_rate_arg = DeclareLaunchArgument(
        'bag_rate',
        default_value='1.0',
        description='Playback rate (1.0 = real-time)'
    )

    # Get launch configurations
    bag_file = LaunchConfiguration('bag_file')
    gt_file = LaunchConfiguration('gt_file')
    bag_rate = LaunchConfiguration('bag_rate')

    # Include main visualization launch
    visualization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'm2dgr_visualization.launch.py')
        ),
        launch_arguments={
            'bag_file': bag_file,
            'gt_file': gt_file,
            'use_sim_time': 'true',
            'bag_rate': bag_rate,
            'start_paused': 'false',
            'enable_rviz': 'true'
        }.items()
    )

    return LaunchDescription([
        bag_file_arg,
        gt_file_arg,
        bag_rate_arg,
        visualization_launch
    ])
