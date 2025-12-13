#!/usr/bin/env python3
"""
NDT Full System Launch File

Complete NDT-EKF localization system with M2DGR dataset:
  - ROS2 bag playback (M2DGR)
  - Ground truth publisher
  - Map loader (PCD map)
  - Autoware NDT scan matcher (scan-to-map)
  - NDT scan-to-scan (odometry, for comparison)
  - Dual-EKF sensor fusion
  - Localization monitor
  - RViz visualization

Usage:
  ros2 launch ndt_ekf_localization ndt_full_system.launch.py

Or with custom paths:
  ros2 launch ndt_ekf_localization ndt_full_system.launch.py \
    bag_path:=/path/to/bag \
    gt_file:=/path/to/gt_enu.txt \
    map_path:=/path/to/map.pcd

Parameters:
  - bag_path: Path to ROS2 bag directory
  - gt_file: Path to ground truth ENU file
  - map_path: Path to PCD map file
  - enable_rviz: Launch RViz visualization (default: true)
  - enable_scan_to_scan: Enable scan-to-scan NDT (default: true)
  - init_from_gt: Use ground truth for initial pose (default: true)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Package directory
    pkg_share = FindPackageShare('ndt_ekf_localization')

    # Default paths (M2DGR gate_01)
    default_bag_path = '/home/newslab/ndt_ekf_test/M2DGR_dataset/ros2_bags/gate_01'
    default_gt_file = '/home/newslab/ndt_ekf_test/M2DGR_dataset/gate_01_gt_enu.txt'
    default_map_path = '/home/newslab/ndt_ekf_test/maps/gate_01_map.pcd'
    default_map_dir = '/home/newslab/ndt_ekf_test/maps'  # Directory containing PCD + metadata

    # Launch arguments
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
        description='Path to PCD map file'
    )

    enable_rviz_arg = DeclareLaunchArgument(
        'enable_rviz',
        default_value='true',
        description='Launch RViz visualization'
    )

    enable_scan_to_scan_arg = DeclareLaunchArgument(
        'enable_scan_to_scan',
        default_value='true',
        description='Enable NDT scan-to-scan matching'
    )

    init_from_gt_arg = DeclareLaunchArgument(
        'init_from_gt',
        default_value='true',
        description='Use ground truth for initial pose (testing)'
    )

    loop_bag_arg = DeclareLaunchArgument(
        'loop_bag',
        default_value='false',  # Changed from 'true' - evaluation needs single-pass
        description='Loop bag playback (use true for visualization, false for evaluation)'
    )

    sync_initial_pose_arg = DeclareLaunchArgument(
        'sync_initial_pose',
        default_value='true',  # True gives better initial pose accuracy
        description='Wait for first scan before publishing initial pose (recommended: true)'
    )

    # Get configurations
    bag_path = LaunchConfiguration('bag_path')
    gt_file = LaunchConfiguration('gt_file')
    map_path = LaunchConfiguration('map_path')
    enable_rviz = LaunchConfiguration('enable_rviz')
    enable_scan_to_scan = LaunchConfiguration('enable_scan_to_scan')
    init_from_gt = LaunchConfiguration('init_from_gt')
    loop_bag = LaunchConfiguration('loop_bag')
    sync_initial_pose = LaunchConfiguration('sync_initial_pose')

    # Define bag player function (needs access to LaunchConfiguration objects)
    def create_bag_player(context, *args, **kwargs):
        """Create bag player node with conditional looping"""
        # Get launch configuration values from context
        bag_path_str = context.perform_substitution(bag_path)
        loop_bag_str = context.perform_substitution(loop_bag)

        # Build command with conditional --loop flag
        cmd = ['ros2', 'bag', 'play', bag_path_str, '--clock']
        if loop_bag_str.lower() == 'true':
            cmd.append('--loop')

        return [ExecuteProcess(
            cmd=cmd,
            output='screen',
            shell=False
        )]

    # Config file paths
    ndt_omp_params = PathJoinSubstitution([pkg_share, 'config', 'ndt_omp_params.yaml'])
    ekf_odom_params = PathJoinSubstitution([pkg_share, 'config', 'ekf_odom.yaml'])
    ekf_map_params = PathJoinSubstitution([pkg_share, 'config', 'ekf_map.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'm2dgr_visualization.rviz'])

    # ========================================
    # Static TF Transforms
    # ========================================
    static_transforms_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_share, 'launch', 'static_transforms.launch.py'])
        )
    )

    # ========================================
    # Node 1: Bag Player
    # ========================================
    # Use OpaqueFunction to conditionally add --loop flag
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
        }]
    )

    # ========================================
    # Node 3: Custom Map Loader (provides /pcd_loader_service + topic)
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
    # Node 4: NDT OMP Scan Matcher (scan-to-map)
    # ========================================
    ndt_omp_node = Node(
        package='ndt_ekf_localization',
        executable='ndt_omp_node',
        name='ndt_omp_matcher',
        output='screen',
        parameters=[
            ndt_omp_params,
            {'use_sim_time': True}
        ]
    )

    # ========================================
    # Node 5: Initial Pose Publisher
    # ========================================
    initial_pose_node = Node(
        package='ndt_ekf_localization',
        executable='initial_pose_publisher.py',
        name='initial_pose_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'use_manual': False,
            'use_gps': False,
            'use_ground_truth': init_from_gt,
            'gt_file': gt_file,
            'frame_id': 'map',
            'publish_once': True,
            'delay_sec': 3.0,  # Wait for bag to start
            'sync_with_scan': sync_initial_pose,  # Control timing of initial pose
        }],
        remappings=[
            ('/initialpose', '/ekf_pose_with_covariance'),
        ]
    )

    # ========================================
    # Node 6: NDT Scan-to-Scan (Optional)
    # ========================================
    ndt_scan_to_scan_node = Node(
        package='ndt_ekf_localization',
        executable='ndt_scan_to_scan_node',
        name='ndt_scan_to_scan',
        output='screen',
        condition=IfCondition(enable_scan_to_scan),
        parameters=[{
            'use_sim_time': True,
            'ndt_resolution': 2.0,
            'max_iterations': 30,
            'voxel_leaf_size': 0.5,
            'min_scan_range': 1.0,
            'max_scan_range': 100.0,
        }]
    )

    # ========================================
    # Node 7: EKF Odometry
    # ========================================
    ekf_odom_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_odom',
        output='screen',
        parameters=[
            ekf_odom_params,
            {'use_sim_time': True}
        ],
        remappings=[
            ('/odometry/filtered', '/odometry/local'),
        ]
    )

    # ========================================
    # Node 8: EKF Map
    # ========================================
    ekf_map_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_map',
        output='screen',
        parameters=[
            ekf_map_params,
            {'use_sim_time': True}
        ],
        remappings=[
            ('/odometry/filtered', '/odometry/global'),
        ]
    )

    # ========================================
    # Node 9: Localization Monitor
    # ========================================
    localization_monitor_node = Node(
        package='ndt_ekf_localization',
        executable='localization_monitor',
        name='localization_monitor',
        output='screen',
        parameters=[{
            'use_sim_time': True,
        }]
    )

    # ========================================
    # Node 10: RViz (Optional)
    # ========================================
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(enable_rviz),
        arguments=['-d', rviz_config],
        parameters=[{
            'use_sim_time': True,
        }]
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
        enable_scan_to_scan_arg,
        init_from_gt_arg,
        loop_bag_arg,
        sync_initial_pose_arg,

        # Static transforms
        static_transforms_launch,

        # Nodes (in order)
        bag_player_node,          # 1. Play dataset
        gt_publisher_node,        # 2. Publish ground truth
        map_loader_node,          # 3. Load PCD map
        ndt_omp_node,             # 4. NDT OMP scan-to-map (ndt_omp)
        initial_pose_node,        # 5. Initial pose
        ndt_scan_to_scan_node,    # 6. NDT scan-to-scan (optional)
        ekf_odom_node,            # 7. EKF continuous odometry
        ekf_map_node,             # 8. EKF global localization
        localization_monitor_node,  # 9. System monitoring
        rviz_node,                # 10. Visualization (optional)
    ])
