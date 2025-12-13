#!/usr/bin/env python3
"""
NDT Localization Launch File

Launches complete NDT-based localization system:
  - Map loader (PCD map)
  - Autoware NDT scan matcher (scan-to-map)
  - Initial pose publisher (GPS/manual/GT)
  - Dual-EKF sensor fusion (odom + map)
  - Localization monitor

Usage:
  ros2 launch ndt_ekf_localization ndt_localization.launch.py \
    map_path:=/path/to/map.pcd \
    use_sim_time:=true

Parameters:
  - map_path: Path to PCD map file (required)
  - use_sim_time: Use simulation time from bag (default: true)
  - init_x, init_y, init_z, init_yaw: Manual initial pose (optional)
  - use_gps_init: Use GPS for initial pose (default: false)
  - use_gt_init: Use ground truth for initial pose (default: false, for testing)
  - gt_file: Ground truth file path (if use_gt_init=true)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetParameter
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Package directory
    pkg_share = FindPackageShare('ndt_ekf_localization')

    # Launch arguments
    map_path_arg = DeclareLaunchArgument(
        'map_path',
        default_value='',
        description='Path to PCD map file'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time from bag'
    )

    # Initial pose arguments
    init_x_arg = DeclareLaunchArgument('init_x', default_value='0.0')
    init_y_arg = DeclareLaunchArgument('init_y', default_value='0.0')
    init_z_arg = DeclareLaunchArgument('init_z', default_value='0.0')
    init_yaw_arg = DeclareLaunchArgument('init_yaw', default_value='0.0')
    use_manual_init_arg = DeclareLaunchArgument('use_manual_init', default_value='true')
    use_gps_init_arg = DeclareLaunchArgument('use_gps_init', default_value='false')
    use_gt_init_arg = DeclareLaunchArgument('use_gt_init', default_value='false')
    gt_file_arg = DeclareLaunchArgument('gt_file', default_value='')

    # Get launch configurations
    map_path = LaunchConfiguration('map_path')
    use_sim_time = LaunchConfiguration('use_sim_time')
    init_x = LaunchConfiguration('init_x')
    init_y = LaunchConfiguration('init_y')
    init_z = LaunchConfiguration('init_z')
    init_yaw = LaunchConfiguration('init_yaw')
    use_manual_init = LaunchConfiguration('use_manual_init')
    use_gps_init = LaunchConfiguration('use_gps_init')
    use_gt_init = LaunchConfiguration('use_gt_init')
    gt_file = LaunchConfiguration('gt_file')

    # Config file paths
    ndt_params = PathJoinSubstitution([pkg_share, 'config', 'autoware_ndt_params.yaml'])
    ekf_odom_params = PathJoinSubstitution([pkg_share, 'config', 'ekf_odom.yaml'])
    ekf_map_params = PathJoinSubstitution([pkg_share, 'config', 'ekf_map.yaml'])

    # ========================================
    # Node 1: Map Loader
    # ========================================
    map_loader_node = Node(
        package='ndt_ekf_localization',
        executable='map_loader_node',
        name='map_loader',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'map_path': map_path,
            'map_frame': 'map',
            'use_downsampling': False,  # Map already downsampled during building
        }]
    )

    # ========================================
    # Node 2: Autoware NDT Scan Matcher
    # ========================================
    ndt_scan_matcher_node = Node(
        package='autoware_ndt_scan_matcher',
        executable='autoware_ndt_scan_matcher_node',
        name='ndt_scan_matcher',
        output='screen',
        parameters=[
            ndt_params,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('/points_raw', '/velodyne_points'),          # Input LiDAR
            ('/pointcloud_map', '/map/pointcloud'),       # Map from map_loader
            ('/ndt_pose', '/ndt_pose_with_covariance'),  # Output pose
        ]
    )

    # ========================================
    # Node 3: Initial Pose Publisher
    # ========================================
    initial_pose_node = Node(
        package='ndt_ekf_localization',
        executable='initial_pose_publisher.py',
        name='initial_pose_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'use_manual': use_manual_init,
            'use_gps': use_gps_init,
            'use_ground_truth': use_gt_init,
            'x': init_x,
            'y': init_y,
            'z': init_z,
            'yaw': init_yaw,
            'gt_file': gt_file,
            'frame_id': 'map',
            'publish_once': True,
            'delay_sec': 2.0,  # Wait for system to start
        }]
    )

    # ========================================
    # Node 4: EKF Odometry (continuous tracking)
    # ========================================
    ekf_odom_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_odom',
        output='screen',
        parameters=[
            ekf_odom_params,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('/odometry/filtered', '/odometry/local'),
        ]
    )

    # ========================================
    # Node 5: EKF Map (global localization)
    # ========================================
    ekf_map_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_map',
        output='screen',
        parameters=[
            ekf_map_params,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('/odometry/filtered', '/odometry/global'),
        ]
    )

    # ========================================
    # Node 6: Localization Monitor
    # ========================================
    localization_monitor_node = Node(
        package='ndt_ekf_localization',
        executable='localization_monitor',
        name='localization_monitor',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
        }]
    )

    # ========================================
    # Launch Description
    # ========================================
    return LaunchDescription([
        # Arguments
        map_path_arg,
        use_sim_time_arg,
        init_x_arg,
        init_y_arg,
        init_z_arg,
        init_yaw_arg,
        use_manual_init_arg,
        use_gps_init_arg,
        use_gt_init_arg,
        gt_file_arg,

        # Global parameters
        SetParameter(name='use_sim_time', value=use_sim_time),

        # Nodes
        map_loader_node,
        ndt_scan_matcher_node,
        initial_pose_node,
        ekf_odom_node,
        ekf_map_node,
        localization_monitor_node,
    ])
