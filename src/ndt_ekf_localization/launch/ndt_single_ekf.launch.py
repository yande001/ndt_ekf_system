#!/usr/bin/env python3
"""
NDT Single-EKF Localization System

Simplified localization system using single-EKF architecture:
  - ROS2 bag playback (M2DGR or custom dataset)
  - Ground truth publisher (for validation)
  - Map loader (PCD map with coordinate fix applied)
  - NDT scan matcher (scan-to-map)
  - Single EKF sensor fusion (NDT + IMU + GPS optional)
  - RViz visualization

Key Differences from Dual-EKF:
  - ONE EKF filter (not two)
  - Direct map → base_link transform (no intermediate odom frame)
  - Simpler configuration (ekf_single.yaml)
  - Easier to tune and debug

Usage:
  # Use FIXED map with coordinate correction
  ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py

  # Custom paths
  ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py \
    bag_path:=/path/to/bag \
    gt_file:=/path/to/gt_enu.txt \
    map_path:=/path/to/map_FIXED.pcd

Parameters:
  - bag_path: Path to ROS2 bag directory
  - gt_file: Path to ground truth ENU file
  - map_path: Path to PCD map file (use FIXED map!)
  - enable_rviz: Launch RViz visualization (default: false)
  - enable_gps: Enable GPS fusion in EKF (default: false)
  - loop_bag: Loop bag playback (default: false)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition


def generate_launch_description():
    # Package directory
    pkg_share = FindPackageShare('ndt_ekf_localization')

    # Default paths (M2DGR gate_01 with FIXED map)
    default_bag_path = '/home/newslab/ndt_ekf_test/M2DGR_dataset/ros2_bags/gate_01'
    default_gt_file = '/home/newslab/ndt_ekf_test/M2DGR_dataset/gate_01_gt_enu.txt'
    default_map_path = '/home/newslab/ndt_ekf_test/maps/gate_01_map_M2DGR_CALIB.pcd'  # ← Original GT-built map

    # ========================================
    # Launch Arguments
    # ========================================
    bag_path_arg = DeclareLaunchArgument(
        'bag_path',
        default_value=default_bag_path,
        description='Path to ROS2 bag directory'
    )

    gt_file_arg = DeclareLaunchArgument(
        'gt_file',
        default_value=default_gt_file,
        description='Path to ground truth ENU file'
    )

    map_path_arg = DeclareLaunchArgument(
        'map_path',
        default_value=default_map_path,
        description='Path to PCD map file (use FIXED map with coordinate correction!)'
    )

    enable_rviz_arg = DeclareLaunchArgument(
        'enable_rviz',
        default_value='false',  # Default off for faster testing
        description='Launch RViz visualization'
    )

    enable_gps_arg = DeclareLaunchArgument(
        'enable_gps',
        default_value='true',  # GPS enabled: 76% improvement with correct yaw_offset=0.0
        description='Enable GPS fusion in EKF (recommended - improves accuracy from 16.8m to 4.1m RMS)'
    )

    loop_bag_arg = DeclareLaunchArgument(
        'loop_bag',
        default_value='false',
        description='Loop bag playback (false for evaluation, true for visualization)'
    )

    bag_rate_arg = DeclareLaunchArgument(
        'bag_rate',
        default_value='0.5',
        description='Bag playback rate (0.5 = half speed, 1.0 = real-time). Slower = better NDT performance'
    )

    sync_initial_pose_arg = DeclareLaunchArgument(
        'sync_initial_pose',
        default_value='true',
        description='Wait for first scan before publishing initial pose'
    )

    # Get configurations
    bag_path = LaunchConfiguration('bag_path')
    gt_file = LaunchConfiguration('gt_file')
    map_path = LaunchConfiguration('map_path')
    enable_rviz = LaunchConfiguration('enable_rviz')
    enable_gps = LaunchConfiguration('enable_gps')
    loop_bag = LaunchConfiguration('loop_bag')
    bag_rate = LaunchConfiguration('bag_rate')
    sync_initial_pose = LaunchConfiguration('sync_initial_pose')

    # ========================================
    # Bag Player Function
    # ========================================
    def create_bag_player(context, *args, **kwargs):
        """Create bag player with conditional looping and rate control"""
        bag_path_str = context.perform_substitution(bag_path)
        loop_bag_str = context.perform_substitution(loop_bag)
        bag_rate_str = context.perform_substitution(bag_rate)

        cmd = ['ros2', 'bag', 'play', bag_path_str, '--clock', '--rate', bag_rate_str]
        if loop_bag_str.lower() == 'true':
            cmd.append('--loop')

        return [ExecuteProcess(
            cmd=cmd,
            output='screen',
            shell=False
        )]

    # ========================================
    # Config File Paths
    # ========================================
    ndt_omp_params = PathJoinSubstitution([pkg_share, 'config', 'ndt_omp_params.yaml'])
    ekf_single_params = PathJoinSubstitution([pkg_share, 'config', 'ekf_single.yaml'])
    navsat_params = PathJoinSubstitution([pkg_share, 'config', 'navsat_params.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'single_ekf_visualization.rviz'])

    # ========================================
    # Static TF Transforms
    # ========================================
    static_transforms_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_share, 'launch', 'static_transforms.launch.py'])
        )
    )

    # Static TF: map → odom (identity - for single-EKF architecture)
    # EKF publishes odom → base_link, this completes the TF tree
    from launch_ros.actions import Node as LaunchNode
    map_to_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_to_odom',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
            '--frame-id', 'map', '--child-frame-id', 'odom'
        ],
        parameters=[{'use_sim_time': True}]
    )

    # ========================================
    # Node 1: Bag Player
    # ========================================
    bag_player_node = OpaqueFunction(function=create_bag_player)

    # ========================================
    # Node 2: Ground Truth Publisher
    # ========================================
    gt_publisher_node = Node(
        package='ndt_ekf_localization',
        executable='gt_publisher_node.py',
        name='gt_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'gt_file': gt_file,
            'publish_rate': 100.0,
            'frame_id': 'map',
            'child_frame_id': 'base_link_gt',
            'publish_tf': False,  # Disable GT TF - only EKF publishes TF
        }]
    )

    # ========================================
    # Node 3: Map Loader
    # ========================================
    map_loader_node = Node(
        package='ndt_ekf_localization',
        executable='map_loader_node',
        name='map_loader',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'map_path': map_path,
            'map_frame': 'map',
            'use_downsampling': True,
            'downsample_resolution': 0.5,
        }]
    )

    # ========================================
    # Node 4: NDT Scan Matcher (scan-to-map)
    # ========================================
    ndt_omp_node = Node(
        package='ndt_ekf_localization',
        executable='ndt_omp_node',
        name='ndt_scan_matcher',
        output='screen',
        parameters=[
            ndt_omp_params,
            {'use_sim_time': True}
        ],
        # No remapping needed - NDT subscribes to /velodyne_points which bag publishes
        remappings=[]
    )

    # ========================================
    # Node 5: Single EKF Localization
    # ========================================
    # CRITICAL: This is the ONLY EKF node (no dual-EKF!)
    # Directly publishes map → base_link transform
    ekf_single_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_localization',
        output='screen',
        parameters=[
            ekf_single_params,
            {'use_sim_time': True}
        ],
        remappings=[
            # Output topic (ensure consistent naming)
            ('odometry/filtered', '/odometry/filtered'),
        ]
    )

    # ========================================
    # Node 6: Navsat Transform (GPS → ENU)
    # ========================================
    # Only launch if GPS is enabled
    navsat_transform_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        condition=IfCondition(enable_gps),
        parameters=[
            navsat_params,
            {'use_sim_time': True}
        ],
        remappings=[
            ('/gps/fix', '/ublox/fix'),  # Remap navsat GPS subscription to M2DGR GPS topic
            ('/imu/data', '/handsfree/imu'),  # Remap navsat IMU subscription to M2DGR IMU topic
            ('odometry/filtered', '/odometry/filtered'),  # From EKF
            ('odometry/gps', '/odometry/gps'),
        ]
    )

    # ========================================
    # Node 7: Initial Pose Publisher
    # ========================================
    initial_pose_node = Node(
        package='ndt_ekf_localization',
        executable='initial_pose_publisher.py',
        name='initial_pose_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'gt_file': gt_file,
            'target_topic': '/ekf_pose_with_covariance',  # EKF initial pose
            'sync_with_scan': sync_initial_pose,
            'use_ground_truth': True,  # Use GT for initial pose
            'publish_once': False,  # Publish repeatedly until received
        }]
    )

    # ========================================
    # Node 8: Odom to Path Converter (for visualization)
    # ========================================
    odom_to_path_node = Node(
        package='ndt_ekf_localization',
        executable='odom_to_path_node.py',
        name='odom_to_path_ekf',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_topic': '/odometry/filtered',  # Single-EKF output
            'path_topic': '/ekf_path',
            'frame_id': 'map',
            'min_distance': 0.05,  # Filter poses by distance (meters)
            'max_poses': 10000,    # Limit memory usage
        }],
        remappings=[
            ('/odom', '/odometry/filtered'),
            ('/path', '/ekf_path'),
        ]
    )

    # ========================================
    # Node 9: RViz (Optional)
    # ========================================
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(enable_rviz),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}]
    )

    # ========================================
    # Launch Description
    # ========================================
    return LaunchDescription([
        # Arguments
        bag_path_arg,
        gt_file_arg,
        map_path_arg,
        enable_rviz_arg,
        enable_gps_arg,
        loop_bag_arg,
        bag_rate_arg,
        sync_initial_pose_arg,

        # Nodes
        static_transforms_launch,   # Static TF (sensor calibration)
        map_to_odom_tf,              # Static TF: map → odom (identity)
        bag_player_node,             # ROS2 bag playback
        gt_publisher_node,           # Ground truth (for validation)
        map_loader_node,             # PCD map
        ndt_omp_node,                # NDT scan-to-map matching
        ekf_single_node,             # SINGLE EKF (key difference!)
        navsat_transform_node,       # GPS → ENU (optional)
        initial_pose_node,           # Initial pose from GT
        odom_to_path_node,           # Path visualization
        rviz_node,                   # RViz (optional)
    ])


if __name__ == '__main__':
    generate_launch_description()
