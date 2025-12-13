#!/usr/bin/env python3
"""
M2DGR Dataset Visualization Launch File.

Launches:
1. ROS2 bag playback (converted from ROS1)
2. Ground truth publisher
3. PCD map loader (with downsampling)
4. Static TF transforms
5. RViz2 with custom configuration

Usage:
  ros2 launch ndt_ekf_localization m2dgr_visualization.launch.py \
    bag_file:=/path/to/ros2_bags/gate_01 \
    gt_file:=/path/to/gate_01_gt_enu.txt \
    map_path:=/path/to/gate_01_map.pcd

Optional arguments:
  enable_map:=false    # Disable map visualization
  enable_rviz:=false   # Disable RViz
  start_paused:=true   # Start bag paused
  bag_rate:=0.5        # Slow down playback
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.conditions import IfCondition, UnlessCondition


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('ndt_ekf_localization')

    # Declare launch arguments
    bag_file_arg = DeclareLaunchArgument(
        'bag_file',
        default_value='',
        description='Path to ROS2 bag directory (without trailing slash)'
    )

    gt_file_arg = DeclareLaunchArgument(
        'gt_file',
        default_value='',
        description='Path to ground truth ENU file'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg_dir, 'rviz', 'm2dgr_visualization.rviz'),
        description='Path to RViz config file'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time from bag file'
    )

    bag_rate_arg = DeclareLaunchArgument(
        'bag_rate',
        default_value='1.0',
        description='Bag playback rate multiplier'
    )

    start_paused_arg = DeclareLaunchArgument(
        'start_paused',
        default_value='false',
        description='Start bag playback paused'
    )

    enable_rviz_arg = DeclareLaunchArgument(
        'enable_rviz',
        default_value='true',
        description='Enable RViz visualization'
    )

    map_path_arg = DeclareLaunchArgument(
        'map_path',
        default_value='/home/newslab/ndt_ekf_test/maps/gate_01_map.pcd',
        description='Path to PCD map file for visualization'
    )

    enable_map_arg = DeclareLaunchArgument(
        'enable_map',
        default_value='true',
        description='Enable map visualization'
    )

    # Launch configurations
    bag_file = LaunchConfiguration('bag_file')
    gt_file = LaunchConfiguration('gt_file')
    rviz_config = LaunchConfiguration('rviz_config')
    use_sim_time = LaunchConfiguration('use_sim_time')
    bag_rate = LaunchConfiguration('bag_rate')
    start_paused = LaunchConfiguration('start_paused')
    enable_rviz = LaunchConfiguration('enable_rviz')
    map_path = LaunchConfiguration('map_path')
    enable_map = LaunchConfiguration('enable_map')

    # Static TF transforms
    static_transforms_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'static_transforms.launch.py')
        )
    )

    # ROS2 bag playback (with clock and loop)
    # Build command with conditional paused flag
    bag_play_cmd = ['ros2', 'bag', 'play', bag_file, '--clock', '--rate', bag_rate, '--loop']

    bag_play = ExecuteProcess(
        cmd=bag_play_cmd + ['--start-paused'],
        output='screen',
        shell=False,
        condition=IfCondition(start_paused)
    )

    bag_play_no_pause = ExecuteProcess(
        cmd=bag_play_cmd,
        output='screen',
        shell=False,
        condition=UnlessCondition(start_paused)
    )

    # Ground truth publisher node
    gt_publisher = Node(
        package='ndt_ekf_localization',
        executable='gt_publisher_node.py',
        name='gt_publisher',
        parameters=[{
            'gt_file': gt_file,
            'map_frame': 'map',
            'base_frame': 'base_link',
            'odom_frame': 'odom',
            'publish_rate': 100.0,
            'publish_tf': True,
            'use_sim_time': use_sim_time,
            'publish_path_rate': 1.0
        }],
        output='screen'
    )

    # Map loader node (with downsampling for visualization)
    map_loader_node = Node(
        package='ndt_ekf_localization',
        executable='map_loader_node',
        name='map_loader',
        parameters=[{
            'map_path': map_path,
            'map_frame': 'map',
            'use_downsampling': True,
            'downsample_resolution': 0.5,  # 0.5m voxels for performance
            'use_sim_time': use_sim_time
        }],
        output='screen',
        condition=IfCondition(enable_map)
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(enable_rviz)
    )

    # Delayed start for GT publisher (let bag start first)
    delayed_gt_publisher = TimerAction(
        period=2.0,
        actions=[gt_publisher]
    )

    # Delayed start for map loader (after bag starts, before RViz)
    delayed_map_loader = TimerAction(
        period=1.5,
        actions=[map_loader_node]
    )

    # Delayed start for RViz (let everything else start first)
    delayed_rviz = TimerAction(
        period=3.0,
        actions=[rviz_node]
    )

    return LaunchDescription([
        # Arguments
        bag_file_arg,
        gt_file_arg,
        rviz_config_arg,
        use_sim_time_arg,
        bag_rate_arg,
        start_paused_arg,
        enable_rviz_arg,
        map_path_arg,
        enable_map_arg,

        # Nodes
        static_transforms_launch,
        bag_play,
        bag_play_no_pause,  # Fixed: Both versions needed for conditional launch
        delayed_map_loader,
        delayed_gt_publisher,
        delayed_rviz
    ])
