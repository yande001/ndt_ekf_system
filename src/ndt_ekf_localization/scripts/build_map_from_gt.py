#!/usr/bin/env python3
"""
Map Builder using Ground Truth Poses

Builds a PCD map by accumulating LiDAR scans transformed by ground truth poses.
This is simpler and more accurate than SLAM for testing NDT localization.

Input:
  - ROS2 bag with LiDAR scans
  - Ground truth poses file (ENU)

Output:
  - PCD map file

Usage:
  python3 build_map_from_gt.py \
    --bag /path/to/bag \
    --gt /path/to/gt_enu.txt \
    --output /path/to/output.pcd \
    --resolution 0.1
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import numpy as np
from scipy.spatial.transform import Rotation
import argparse
import sys
from pathlib import Path

try:
    import pcl
    HAS_PYTHON_PCL = True
except ImportError:
    HAS_PYTHON_PCL = False
    print("Warning: python-pcl not available, will use numpy arrays")


class MapBuilder(Node):
    def __init__(self, gt_file, output_file, resolution=0.1, max_range=100.0):
        super().__init__('map_builder')

        self.output_file = output_file
        self.resolution = resolution
        self.max_range = max_range

        # Load ground truth poses
        self.get_logger().info(f'Loading ground truth from: {gt_file}')
        self.gt_poses = self.load_ground_truth(gt_file)
        self.get_logger().info(f'Loaded {len(self.gt_poses)} ground truth poses')

        # Accumulated points (x, y, z, intensity)
        self.accumulated_points = []
        self.scan_count = 0

        # Subscribe to LiDAR
        self.subscription = self.create_subscription(
            PointCloud2,
            '/velodyne_points',
            self.lidar_callback,
            10
        )

        self.get_logger().info('Map builder initialized')
        self.get_logger().info(f'Downsampling resolution: {resolution}m')
        self.get_logger().info(f'Max range filter: {max_range}m')

    def load_ground_truth(self, gt_file):
        """Load ground truth poses from ENU file"""
        poses = {}

        with open(gt_file, 'r') as f:
            for line_num, line in enumerate(f):
                # Skip header line
                if line_num == 0 or line.startswith('timestamp'):
                    continue

                parts = line.strip().split()
                if len(parts) < 8:
                    continue

                try:
                    timestamp = float(parts[0])
                    x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                    qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])

                    poses[timestamp] = {
                        'position': np.array([x, y, z]),
                        'quaternion': np.array([qx, qy, qz, qw])
                    }
                except ValueError:
                    continue

        return poses

    def find_closest_pose(self, timestamp_sec):
        """Find ground truth pose closest to timestamp"""
        if not self.gt_poses:
            return None

        # Convert to seconds (ROS2 timestamp is in nanoseconds)
        closest_time = min(self.gt_poses.keys(), key=lambda t: abs(t - timestamp_sec))

        # Check if within 0.1 seconds
        if abs(closest_time - timestamp_sec) > 0.1:
            return None

        return self.gt_poses[closest_time]

    def lidar_callback(self, msg):
        """Process LiDAR scan and add to map"""
        # Get timestamp in seconds
        timestamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Find corresponding ground truth pose
        gt_pose = self.find_closest_pose(timestamp_sec)
        if gt_pose is None:
            self.get_logger().warn(f'No ground truth pose for timestamp {timestamp_sec}')
            return

        # Extract points from PointCloud2
        points_list = []
        for point in point_cloud2.read_points(msg, field_names=("x", "y", "z", "intensity"), skip_nans=True):
            x, y, z, intensity = point

            # Range filter
            range_val = np.sqrt(x*x + y*y + z*z)
            if range_val > self.max_range or range_val < 0.5:
                continue

            points_list.append([x, y, z, intensity])

        if len(points_list) == 0:
            return

        points = np.array(points_list)

        # Transform points to map frame
        # GT pose is for base_link, but LiDAR points are in velodyne frame
        # Need to account for sensor offset: velodyne is 1.8m above base_link

        position = gt_pose['position']  # base_link position in map
        quaternion = gt_pose['quaternion']  # base_link orientation [qx, qy, qz, qw]

        # Create T_map_base transform (4x4 homogeneous matrix)
        rotation = Rotation.from_quat(quaternion)
        R_map_base = rotation.as_matrix()

        T_map_base = np.eye(4)
        T_map_base[:3, :3] = R_map_base
        T_map_base[:3, 3] = position

        # Static transform from base_link to velodyne
        # velodyne is 1.8m above base_link in z-axis
        T_base_velodyne = np.eye(4)
        T_base_velodyne[2, 3] = 1.8  # z offset

        # Combined transform: T_map_velodyne = T_map_base * T_base_velodyne
        T_map_velodyne = T_map_base @ T_base_velodyne

        # Transform points using combined transform
        # p_map = T_map_velodyne * p_velodyne
        xyz = points[:, :3]
        xyz_homogeneous = np.hstack([xyz, np.ones((len(xyz), 1))])
        xyz_transformed = (T_map_velodyne @ xyz_homogeneous.T).T[:, :3]

        # Combine with intensity
        transformed_points = np.column_stack([xyz_transformed, points[:, 3]])

        # Add to accumulated points
        self.accumulated_points.append(transformed_points)

        self.scan_count += 1
        if self.scan_count % 10 == 0:
            self.get_logger().info(f'Processed {self.scan_count} scans, '
                                 f'total points: {sum(len(p) for p in self.accumulated_points)}')

    def save_map(self):
        """Save accumulated points to PCD file"""
        if len(self.accumulated_points) == 0:
            self.get_logger().error('No points accumulated!')
            return False

        # Concatenate all points
        self.get_logger().info('Concatenating points...')
        all_points = np.vstack(self.accumulated_points)
        self.get_logger().info(f'Total points before downsampling: {len(all_points)}')

        # Voxel downsampling
        self.get_logger().info(f'Downsampling with resolution {self.resolution}m...')
        downsampled = self.voxel_downsample(all_points, self.resolution)
        self.get_logger().info(f'Points after downsampling: {len(downsampled)}')

        # Save as PCD file
        self.get_logger().info(f'Saving map to: {self.output_file}')
        self.save_pcd(downsampled, self.output_file)

        self.get_logger().info('Map saved successfully!')
        return True

    def voxel_downsample(self, points, resolution):
        """Voxel grid downsampling"""
        # Create voxel grid
        voxel_coords = np.floor(points[:, :3] / resolution).astype(int)

        # Use dictionary to keep one point per voxel
        voxels = {}
        for i, coord in enumerate(voxel_coords):
            key = tuple(coord)
            if key not in voxels:
                voxels[key] = points[i]

        # Convert back to array
        return np.array(list(voxels.values()))

    def save_pcd(self, points, filename):
        """Save points to PCD file (ASCII format)"""
        # Create output directory if needed
        Path(filename).parent.mkdir(parents=True, exist_ok=True)

        with open(filename, 'w') as f:
            # PCD header
            f.write("# .PCD v0.7 - Point Cloud Data file format\n")
            f.write("VERSION 0.7\n")
            f.write("FIELDS x y z intensity\n")
            f.write("SIZE 4 4 4 4\n")
            f.write("TYPE F F F F\n")
            f.write("COUNT 1 1 1 1\n")
            f.write(f"WIDTH {len(points)}\n")
            f.write("HEIGHT 1\n")
            f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
            f.write(f"POINTS {len(points)}\n")
            f.write("DATA ascii\n")

            # Point data
            for point in points:
                f.write(f"{point[0]} {point[1]} {point[2]} {point[3]}\n")


def main():
    parser = argparse.ArgumentParser(description='Build PCD map from ROS2 bag using ground truth poses')
    parser.add_argument('--bag', required=True, help='Path to ROS2 bag directory')
    parser.add_argument('--gt', required=True, help='Path to ground truth ENU file')
    parser.add_argument('--output', required=True, help='Output PCD file path')
    parser.add_argument('--resolution', type=float, default=0.1, help='Voxel resolution for downsampling (default: 0.1m)')
    parser.add_argument('--max-range', type=float, default=100.0, help='Maximum LiDAR range (default: 100m)')
    parser.add_argument('--duration', type=float, default=0.0, help='Duration to process (0 = all, default: 0)')

    args = parser.parse_args()

    # Initialize ROS2
    rclpy.init()

    # Create map builder
    builder = MapBuilder(args.gt, args.output, args.resolution, args.max_range)

    # Import rosbag2 player
    from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions

    # Open bag
    storage_options = StorageOptions(uri=args.bag, storage_id='sqlite3')
    converter_options = ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )

    reader = SequentialReader()
    reader.open(storage_options, converter_options)

    # Get topic types
    topic_types = reader.get_all_topics_and_types()
    type_map = {topic.name: topic.type for topic in topic_types}

    print(f"Processing bag: {args.bag}")
    print(f"Available topics: {list(type_map.keys())}")

    # Process bag
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    msg_count = 0
    start_time = None

    while reader.has_next():
        topic, data, timestamp = reader.read_next()

        # Only process velodyne_points
        if topic != '/velodyne_points':
            continue

        # Duration limit
        if args.duration > 0:
            if start_time is None:
                start_time = timestamp
            elif (timestamp - start_time) / 1e9 > args.duration:
                print(f"Reached duration limit of {args.duration}s")
                break

        # Deserialize message
        msg_type = get_message(type_map[topic])
        msg = deserialize_message(data, msg_type)

        # Process through callback
        builder.lidar_callback(msg)
        msg_count += 1

    print(f"Processed {msg_count} LiDAR messages")

    # Save map
    builder.save_map()

    # Cleanup
    rclpy.shutdown()
    print("Done!")


if __name__ == '__main__':
    main()
