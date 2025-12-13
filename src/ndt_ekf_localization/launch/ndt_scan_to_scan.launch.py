#!/usr/bin/env python3
"""
NDT Scan-to-Scan Matching Launch File

Launches scan-to-scan NDT odometry (no map required).

Features:
  - Consecutive scan matching using PCL NDT
  - Provides odometry without pre-built map
  - Accumulates drift over time (for comparison with scan-to-map)

Usage:
  ros2 launch ndt_ekf_localization ndt_scan_to_scan.launch.py \
    use_sim_time:=true

Parameters:
  - use_sim_time: Use simulation time from bag (default: true)
  - ndt_resolution: Voxel grid resolution (default: 2.0m)
  - max_iterations: Maximum NDT iterations (default: 30)
  - voxel_leaf_size: Downsampling voxel size (default: 0.5m)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetParameter
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time from bag'
    )

    ndt_resolution_arg = DeclareLaunchArgument(
        'ndt_resolution',
        default_value='2.0',
        description='NDT voxel grid resolution (meters)'
    )

    max_iterations_arg = DeclareLaunchArgument(
        'max_iterations',
        default_value='30',
        description='Maximum NDT iterations'
    )

    voxel_leaf_size_arg = DeclareLaunchArgument(
        'voxel_leaf_size',
        default_value='0.5',
        description='Voxel downsampling leaf size (meters)'
    )

    # Get configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    ndt_resolution = LaunchConfiguration('ndt_resolution')
    max_iterations = LaunchConfiguration('max_iterations')
    voxel_leaf_size = LaunchConfiguration('voxel_leaf_size')

    # ========================================
    # NDT Scan-to-Scan Node
    # ========================================
    ndt_scan_to_scan_node = Node(
        package='ndt_ekf_localization',
        executable='ndt_scan_to_scan_node',
        name='ndt_scan_to_scan',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'ndt_resolution': ndt_resolution,
            'max_iterations': max_iterations,
            'trans_epsilon': 0.01,
            'step_size': 0.1,
            'voxel_leaf_size': voxel_leaf_size,
            'min_scan_range': 1.0,
            'max_scan_range': 100.0,
            'base_frame': 'base_link',
            'odom_frame': 'odom',
        }]
    )

    # ========================================
    # Launch Description
    # ========================================
    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        ndt_resolution_arg,
        max_iterations_arg,
        voxel_leaf_size_arg,

        # Global parameters
        SetParameter(name='use_sim_time', value=use_sim_time),

        # Nodes
        ndt_scan_to_scan_node,
    ])
