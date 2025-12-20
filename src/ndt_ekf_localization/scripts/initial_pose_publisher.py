#!/usr/bin/env python3
"""
Initial Pose Publisher for NDT Localization

Publishes an initial pose estimate to /initialpose to help NDT scan matcher converge.

Sources for initial pose (in priority order):
  1. Manual parameters (x, y, z, yaw) - highest priority
  2. GPS fix (first message, converted to ENU)
  3. Ground truth (first pose, for testing only)

Usage:
  # Manual pose
  ros2 run ndt_ekf_localization initial_pose_publisher.py \
    --ros-args -p use_manual:=true -p x:=0.0 -p y:=0.0 -p yaw:=0.0

  # GPS-based
  ros2 run ndt_ekf_localization initial_pose_publisher.py \
    --ros-args -p use_gps:=true

  # Ground truth (testing)
  ros2 run ndt_ekf_localization initial_pose_publisher.py \
    --ros-args -p use_ground_truth:=true -p gt_file:=/path/to/gt.txt
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Pose, Point, Quaternion
from sensor_msgs.msg import NavSatFix, PointCloud2
import numpy as np
from scipy.spatial.transform import Rotation
import math


class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__('initial_pose_publisher')

        # Declare parameters
        self.declare_parameter('use_manual', False)
        self.declare_parameter('use_gps', False)
        self.declare_parameter('use_ground_truth', False)
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('z', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('roll', 0.0)
        self.declare_parameter('pitch', 0.0)
        self.declare_parameter('gt_file', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_once', True)
        self.declare_parameter('delay_sec', 2.0)  # Delay before publishing
        self.declare_parameter('sync_with_scan', True)  # Wait for first scan before publishing
        self.declare_parameter('wait_for_map', True)  # Wait for map to be loaded before publishing

        # Get parameters
        self.use_manual = self.get_parameter('use_manual').value
        self.use_gps = self.get_parameter('use_gps').value
        self.use_ground_truth = self.get_parameter('use_ground_truth').value
        self.manual_x = self.get_parameter('x').value
        self.manual_y = self.get_parameter('y').value
        self.manual_z = self.get_parameter('z').value
        self.manual_yaw = self.get_parameter('yaw').value
        self.manual_roll = self.get_parameter('roll').value
        self.manual_pitch = self.get_parameter('pitch').value
        self.gt_file = self.get_parameter('gt_file').value
        self.frame_id = self.get_parameter('frame_id').value
        self.publish_once = self.get_parameter('publish_once').value
        self.delay_sec = self.get_parameter('delay_sec').value
        self.sync_with_scan = self.get_parameter('sync_with_scan').value
        self.wait_for_map = self.get_parameter('wait_for_map').value

        # Publisher with volatile QoS - publish multiple times to ensure receipt
        # Avoid transient_local to prevent stale messages from previous runs
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
        qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
            reliability=QoSReliabilityPolicy.RELIABLE
        )
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/ekf_pose_with_covariance',
            qos
        )

        # Counter for repeated publishing
        self.publish_count = 0
        self.max_publish_count = 10  # Publish up to 10 times at 1Hz

        # State
        self.pose_published = False
        self.gps_received = False
        self.map_received = False  # Track if map has been loaded
        self.enu_origin = None
        self.gt_data = []  # Loaded GT data for timestamp lookup

        # Determine mode
        if self.use_manual:
            self.get_logger().info('Using manual initial pose')
            self.publish_manual_pose()
        elif self.use_ground_truth:
            self.get_logger().info(f'Using ground truth from: {self.gt_file}')
            self.load_gt_data()

            # Subscribe to map if wait_for_map is enabled
            if self.wait_for_map:
                self.get_logger().info('Waiting for map to be loaded...')
                from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
                map_qos = QoSProfile(
                    depth=1,
                    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=QoSReliabilityPolicy.RELIABLE
                )
                self.map_sub = self.create_subscription(
                    PointCloud2,
                    '/map/pointcloud',
                    self.map_callback,
                    map_qos
                )
            else:
                self.map_received = True  # Skip map waiting

            if self.sync_with_scan:
                self.get_logger().info('Will synchronize initial pose with scan after map is ready...')
                # Subscribe to scans to get timing
                self.scan_sub = self.create_subscription(
                    PointCloud2,
                    '/velodyne_points',
                    self.scan_callback_for_init_pose,
                    10
                )
            else:
                if not self.wait_for_map:
                    self.publish_gt_pose()
                # If waiting for map, the map_callback will trigger publishing
        elif self.use_gps:
            self.get_logger().info('Waiting for GPS fix...')
            self.gps_sub = self.create_subscription(
                NavSatFix,
                '/ublox/fix',
                self.gps_callback,
                10
            )
        else:
            self.get_logger().warn('No initial pose source specified! Use use_manual, use_gps, or use_ground_truth')

    def publish_manual_pose(self):
        """Publish manually specified pose"""
        # Wait for delay
        if self.delay_sec > 0:
            self.get_logger().info(f'Waiting {self.delay_sec}s before publishing...')
            self.create_timer(self.delay_sec, self._publish_manual_pose_callback)
        else:
            self._do_publish_manual_pose()

    def _publish_manual_pose_callback(self):
        """Timer callback for delayed publishing"""
        self._do_publish_manual_pose()
        self.destroy_timer(self.get_clock().now())

    def _do_publish_manual_pose(self):
        """Actually publish the manual pose"""
        if self.pose_published and self.publish_once:
            return

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = self.frame_id

        # Position
        pose_msg.pose.pose.position.x = self.manual_x
        pose_msg.pose.pose.position.y = self.manual_y
        pose_msg.pose.pose.position.z = self.manual_z

        # Orientation (from roll, pitch, yaw)
        r = Rotation.from_euler('xyz', [self.manual_roll, self.manual_pitch, self.manual_yaw])
        quat = r.as_quat()  # [x, y, z, w]
        pose_msg.pose.pose.orientation.x = quat[0]
        pose_msg.pose.pose.orientation.y = quat[1]
        pose_msg.pose.pose.orientation.z = quat[2]
        pose_msg.pose.pose.orientation.w = quat[3]

        # Large covariance for initial uncertainty
        # Diagonal: x, y, z, roll, pitch, yaw
        covariance = [
            1.0,  0.0, 0.0, 0.0, 0.0, 0.0,   # x: 1m std
            0.0,  1.0, 0.0, 0.0, 0.0, 0.0,   # y: 1m std
            0.0,  0.0, 0.5, 0.0, 0.0, 0.0,   # z: 0.7m std
            0.0,  0.0, 0.0, 0.1, 0.0, 0.0,   # roll: 0.3 rad std
            0.0,  0.0, 0.0, 0.0, 0.1, 0.0,   # pitch: 0.3 rad std
            0.0,  0.0, 0.0, 0.0, 0.0, 0.5    # yaw: 0.7 rad std
        ]
        pose_msg.pose.covariance = covariance

        self.pose_pub.publish(pose_msg)
        self.pose_published = True

        self.get_logger().info(f'Published manual initial pose: '
                             f'x={self.manual_x:.2f}, y={self.manual_y:.2f}, z={self.manual_z:.2f}, '
                             f'yaw={math.degrees(self.manual_yaw):.1f}°')

        if self.publish_once:
            self.get_logger().info('Initial pose published (once), shutting down')
            rclpy.shutdown()

    def load_gt_data(self):
        """Load all ground truth data into memory for timestamp lookup"""
        if not self.gt_file:
            self.get_logger().error('Ground truth file not specified!')
            return

        try:
            with open(self.gt_file, 'r') as f:
                lines = f.readlines()
                for line in lines:
                    if line.startswith('timestamp') or not line.strip():
                        continue

                    parts = line.strip().split()
                    if len(parts) < 8:
                        continue

                    # Parse pose: timestamp, x, y, z, qx, qy, qz, qw
                    timestamp = float(parts[0])
                    x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                    qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])

                    self.gt_data.append((timestamp, x, y, z, qx, qy, qz, qw))

            self.get_logger().info(f'Loaded {len(self.gt_data)} ground truth poses for timestamp lookup')

        except Exception as e:
            self.get_logger().error(f'Failed to load ground truth file: {e}')

    def map_callback(self, msg):
        """Callback when map is received - now ready to publish initial pose"""
        if self.map_received:
            return

        self.map_received = True
        map_points = msg.width * msg.height
        self.get_logger().info(f'Map received ({map_points} points). Initial pose will be synchronized with next scan.')

        # If not syncing with scan, publish GT pose now
        if not self.sync_with_scan and not self.pose_published:
            self.publish_gt_pose()

    def scan_callback_for_init_pose(self, msg):
        """Callback for scan - publish GT pose at scan timestamp after map is ready"""
        if self.pose_published:
            return

        # Wait for map to be ready
        if self.wait_for_map and not self.map_received:
            return  # Don't publish yet, wait for map

        # Get scan timestamp
        scan_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Find closest GT pose
        gt_pose = self.find_closest_gt_pose(scan_time)
        if gt_pose is None:
            self.get_logger().warn(f'No GT pose found for scan time {scan_time:.3f}')
            return

        timestamp, x, y, z, qx, qy, qz, qw = gt_pose

        self.get_logger().info(f'Map ready. Scan at t={scan_time:.3f}, using GT at t={timestamp:.3f}')
        self._publish_pose(x, y, z, qx, qy, qz, qw, 'ground truth (map+scan synchronized)')

    def find_closest_gt_pose(self, target_time):
        """Find GT pose closest to target timestamp"""
        if not self.gt_data:
            return None

        min_diff = float('inf')
        best_pose = None

        for pose in self.gt_data:
            timestamp = pose[0]
            diff = abs(timestamp - target_time)
            if diff < min_diff:
                min_diff = diff
                best_pose = pose

        # Allow up to 0.1s time difference
        if min_diff > 0.1:
            self.get_logger().warn(f'Large time diff for GT lookup: {min_diff:.3f}s')

        return best_pose

    def publish_gt_pose(self):
        """Publish first ground truth pose as initial pose (legacy, non-sync mode)"""
        if not self.gt_file:
            self.get_logger().error('Ground truth file not specified!')
            return

        try:
            with open(self.gt_file, 'r') as f:
                # Skip header
                lines = f.readlines()
                for line in lines:
                    if line.startswith('timestamp') or not line.strip():
                        continue

                    parts = line.strip().split()
                    if len(parts) < 8:
                        continue

                    # Parse first valid pose
                    timestamp = float(parts[0])
                    x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                    qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])

                    # Wait for delay
                    if self.delay_sec > 0:
                        self.get_logger().info(f'Waiting {self.delay_sec}s before publishing...')
                        self.create_timer(self.delay_sec,
                                        lambda: self._publish_pose(x, y, z, qx, qy, qz, qw, 'ground truth'))
                    else:
                        self._publish_pose(x, y, z, qx, qy, qz, qw, 'ground truth')

                    break

        except Exception as e:
            self.get_logger().error(f'Failed to read ground truth file: {e}')

    def gps_callback(self, msg):
        """Convert first GPS fix to ENU and publish as initial pose"""
        if self.gps_received:
            return

        if msg.status.status < 0:  # No GPS fix
            self.get_logger().warn('GPS has no fix, waiting...')
            return

        # Use first GPS as ENU origin
        if self.enu_origin is None:
            self.enu_origin = {
                'lat': msg.latitude,
                'lon': msg.longitude,
                'alt': msg.altitude
            }
            self.get_logger().info(f'Set ENU origin: lat={msg.latitude:.6f}, lon={msg.longitude:.6f}')

        # Convert to ENU (simplified, assumes small distances)
        # For more accuracy, use pyproj
        lat_rad = math.radians(msg.latitude)
        lon_rad = math.radians(msg.longitude)
        lat0_rad = math.radians(self.enu_origin['lat'])
        lon0_rad = math.radians(self.enu_origin['lon'])

        # Earth radius (meters)
        R = 6378137.0

        # ENU conversion (simplified)
        delta_lat = lat_rad - lat0_rad
        delta_lon = lon_rad - lon0_rad

        east = R * delta_lon * math.cos(lat0_rad)
        north = R * delta_lat
        up = msg.altitude - self.enu_origin['alt']

        # Publish with zero orientation (no heading from GPS)
        self._publish_pose(east, north, up, 0.0, 0.0, 0.0, 1.0, 'GPS')

        self.gps_received = True
        if self.publish_once:
            self.destroy_subscription(self.gps_sub)
            self.get_logger().info('Initial pose from GPS published (once), shutting down')
            rclpy.shutdown()

    def _publish_pose(self, x, y, z, qx, qy, qz, qw, source):
        """Publish pose with covariance - publishes multiple times for reliability"""
        if self.pose_published and self.publish_once:
            return

        # Store pose data for repeated publishing
        self._pending_pose = (x, y, z, qx, qy, qz, qw, source)

        # Publish immediately
        self._do_publish_pose()

        # Set up timer for repeated publishing (ensures late subscribers receive it)
        if not hasattr(self, '_publish_timer') or self._publish_timer is None:
            self._publish_timer = self.create_timer(1.0, self._repeated_publish_callback)

    def _do_publish_pose(self):
        """Actually publish the pose message"""
        x, y, z, qx, qy, qz, qw, source = self._pending_pose

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = self.frame_id

        pose_msg.pose.pose.position.x = x
        pose_msg.pose.pose.position.y = y
        pose_msg.pose.pose.position.z = z
        pose_msg.pose.pose.orientation.x = qx
        pose_msg.pose.pose.orientation.y = qy
        pose_msg.pose.pose.orientation.z = qz
        pose_msg.pose.pose.orientation.w = qw

        # Large covariance for initial uncertainty
        covariance = [
            2.0,  0.0, 0.0, 0.0, 0.0, 0.0,   # x: 1.4m std
            0.0,  2.0, 0.0, 0.0, 0.0, 0.0,   # y: 1.4m std
            0.0,  0.0, 1.0, 0.0, 0.0, 0.0,   # z: 1.0m std
            0.0,  0.0, 0.0, 0.2, 0.0, 0.0,   # roll: 0.45 rad std
            0.0,  0.0, 0.0, 0.0, 0.2, 0.0,   # pitch: 0.45 rad std
            0.0,  0.0, 0.0, 0.0, 0.0, 1.0    # yaw: 1.0 rad std (large!)
        ]
        pose_msg.pose.covariance = covariance

        self.pose_pub.publish(pose_msg)
        self.publish_count += 1

        # Extract yaw for logging
        r = Rotation.from_quat([qx, qy, qz, qw])
        euler = r.as_euler('xyz')
        yaw_deg = math.degrees(euler[2])

        if self.publish_count == 1:
            self.get_logger().info(f'Published initial pose from {source}: '
                                 f'x={x:.2f}, y={y:.2f}, z={z:.2f}, yaw={yaw_deg:.1f}°')
            self.pose_published = True

    def _repeated_publish_callback(self):
        """Timer callback for repeated publishing"""
        if self.publish_count >= self.max_publish_count:
            if self._publish_timer:
                self._publish_timer.cancel()
                self._publish_timer = None
            self.get_logger().info(f'Stopped publishing initial pose after {self.publish_count} times')
            return

        self._do_publish_pose()


def main(args=None):
    rclpy.init(args=args)
    node = InitialPosePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
