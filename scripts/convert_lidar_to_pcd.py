#!/usr/bin/env python3
"""
Convert LiDAR data from M2DGR ROS2 bags to PCD (Point Cloud Data) format.

Usage:
    python3 convert_lidar_to_pcd.py <bag_path> <output_dir>

Example:
    python3 convert_lidar_to_pcd.py M2DGR_dataset/ros2_bags/gate_01 M2DGR_dataset/pcd/gate_01
"""

import os
import sys
import argparse
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import sqlite3


def read_messages_from_db(bag_path, topic_name):
    """Read messages from ROS2 bag SQLite database."""
    db_path = Path(bag_path) / "gate_01.db3"

    if not db_path.exists():
        # Try without specific name
        db_files = list(Path(bag_path).glob("*.db3"))
        if not db_files:
            raise FileNotFoundError(f"No .db3 file found in {bag_path}")
        db_path = db_files[0]

    print(f"Reading from database: {db_path}")

    conn = sqlite3.connect(str(db_path))
    cursor = conn.cursor()

    # Get topic ID for the velodyne_points topic
    cursor.execute("SELECT id FROM topics WHERE name = ?", (topic_name,))
    topic_result = cursor.fetchone()

    if not topic_result:
        cursor.close()
        conn.close()
        raise ValueError(f"Topic {topic_name} not found in bag")

    topic_id = topic_result[0]

    # Get message type
    cursor.execute("SELECT type FROM topics WHERE id = ?", (topic_id,))
    msg_type = cursor.fetchone()[0]
    print(f"Message type: {msg_type}")

    # Get all messages for this topic
    cursor.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp",
        (topic_id,)
    )

    messages = []
    msg_class = get_message(msg_type)

    for timestamp, data in cursor:
        msg = deserialize_message(data, msg_class)
        messages.append((timestamp, msg))

    cursor.close()
    conn.close()

    print(f"Found {len(messages)} messages")
    return messages


def pointcloud2_to_array(cloud_msg):
    """
    Convert sensor_msgs/PointCloud2 to numpy array.

    Returns:
        numpy array with shape (N, 4) containing [x, y, z, intensity]
    """
    import struct

    # Get point step and fields
    point_step = cloud_msg.point_step

    # Parse field offsets
    field_names = [field.name for field in cloud_msg.fields]
    field_offsets = {field.name: field.offset for field in cloud_msg.fields}
    field_datatypes = {field.name: field.datatype for field in cloud_msg.fields}

    # Common datatype mapping (from sensor_msgs/PointField)
    datatype_formats = {
        1: 'b',  # INT8
        2: 'B',  # UINT8
        3: 'h',  # INT16
        4: 'H',  # UINT16
        5: 'i',  # INT32
        6: 'I',  # UINT32
        7: 'f',  # FLOAT32
        8: 'd',  # FLOAT64
    }

    # Calculate number of points
    num_points = len(cloud_msg.data) // point_step

    # Extract x, y, z, intensity
    points = []

    for i in range(num_points):
        offset = i * point_step
        point_data = cloud_msg.data[offset:offset + point_step]

        # Extract x, y, z
        x_offset = field_offsets['x']
        y_offset = field_offsets['y']
        z_offset = field_offsets['z']

        x = struct.unpack_from('f', point_data, x_offset)[0]
        y = struct.unpack_from('f', point_data, y_offset)[0]
        z = struct.unpack_from('f', point_data, z_offset)[0]

        # Extract intensity if available
        if 'intensity' in field_offsets:
            intensity_offset = field_offsets['intensity']
            intensity_format = datatype_formats[field_datatypes['intensity']]
            intensity = struct.unpack_from(intensity_format, point_data, intensity_offset)[0]
        else:
            intensity = 0.0

        points.append([x, y, z, intensity])

    return np.array(points, dtype=np.float32)


def write_pcd(filename, points):
    """
    Write point cloud to PCD (Point Cloud Data) format.

    Args:
        filename: Output PCD file path
        points: numpy array with shape (N, 4) containing [x, y, z, intensity]
    """
    num_points = points.shape[0]

    with open(filename, 'w') as f:
        # Write PCD header
        f.write("# .PCD v0.7 - Point Cloud Data file format\n")
        f.write("VERSION 0.7\n")
        f.write("FIELDS x y z intensity\n")
        f.write("SIZE 4 4 4 4\n")
        f.write("TYPE F F F F\n")
        f.write("COUNT 1 1 1 1\n")
        f.write(f"WIDTH {num_points}\n")
        f.write("HEIGHT 1\n")
        f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        f.write(f"POINTS {num_points}\n")
        f.write("DATA ascii\n")

        # Write point data
        for point in points:
            f.write(f"{point[0]} {point[1]} {point[2]} {point[3]}\n")


def write_pcd_binary(filename, points):
    """
    Write point cloud to binary PCD format (faster and smaller).

    Args:
        filename: Output PCD file path
        points: numpy array with shape (N, 4) containing [x, y, z, intensity]
    """
    num_points = points.shape[0]

    with open(filename, 'wb') as f:
        # Write PCD header (ASCII)
        header = (
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z intensity\n"
            "SIZE 4 4 4 4\n"
            "TYPE F F F F\n"
            "COUNT 1 1 1 1\n"
            f"WIDTH {num_points}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {num_points}\n"
            "DATA binary\n"
        )
        f.write(header.encode('ascii'))

        # Write binary data
        points.tofile(f)


def convert_bag_to_pcd(bag_path, output_dir, topic_name="/velodyne_points", binary=True):
    """
    Convert all point clouds in a ROS2 bag to PCD files.

    Args:
        bag_path: Path to ROS2 bag directory
        output_dir: Output directory for PCD files
        topic_name: Point cloud topic name
        binary: If True, save as binary PCD (smaller files)
    """
    # Create output directory
    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)

    print(f"Converting bag: {bag_path}")
    print(f"Output directory: {output_dir}")
    print(f"Topic: {topic_name}")
    print(f"Format: {'binary' if binary else 'ascii'} PCD\n")

    # Read messages from bag
    messages = read_messages_from_db(bag_path, topic_name)

    if not messages:
        print("No messages found!")
        return

    # Convert each message to PCD
    print("Converting point clouds to PCD format...")

    for idx, (timestamp, cloud_msg) in enumerate(messages):
        # Convert timestamp to seconds
        timestamp_sec = timestamp / 1e9

        # Create filename with timestamp
        filename = f"cloud_{idx:06d}_{timestamp}.pcd"
        filepath = output_path / filename

        # Convert PointCloud2 to numpy array
        points = pointcloud2_to_array(cloud_msg)

        # Write PCD file
        if binary:
            write_pcd_binary(str(filepath), points)
        else:
            write_pcd(str(filepath), points)

        if (idx + 1) % 100 == 0:
            print(f"Processed {idx + 1}/{len(messages)} point clouds...")

    print(f"\n✓ Conversion complete!")
    print(f"✓ Saved {len(messages)} PCD files to {output_dir}")

    # Calculate total size
    total_size = sum(f.stat().st_size for f in output_path.glob("*.pcd"))
    print(f"✓ Total size: {total_size / (1024**2):.1f} MB")


def main():
    parser = argparse.ArgumentParser(
        description="Convert LiDAR data from M2DGR ROS2 bags to PCD format"
    )
    parser.add_argument(
        "bag_path",
        type=str,
        help="Path to ROS2 bag directory (e.g., M2DGR_dataset/ros2_bags/gate_01)"
    )
    parser.add_argument(
        "output_dir",
        type=str,
        help="Output directory for PCD files (e.g., M2DGR_dataset/pcd/gate_01)"
    )
    parser.add_argument(
        "--topic",
        type=str,
        default="/velodyne_points",
        help="Point cloud topic name (default: /velodyne_points)"
    )
    parser.add_argument(
        "--ascii",
        action="store_true",
        help="Save as ASCII PCD instead of binary (larger files, human-readable)"
    )

    args = parser.parse_args()

    try:
        convert_bag_to_pcd(
            args.bag_path,
            args.output_dir,
            topic_name=args.topic,
            binary=not args.ascii
        )
    except Exception as e:
        print(f"Error: {e}", file=sys.stderr)
        import traceback
        traceback.print_exc()
        sys.exit(1)


if __name__ == "__main__":
    main()
