#!/usr/bin/env python3
"""
Convert M2DGR ground truth from ECEF to local ENU coordinates.

Input: gate_01_gt.txt (ECEF format)
Output: gate_01_gt_enu.txt (ENU with local origin)

Ground truth format (input):
  timestamp ecef_x ecef_y ecef_z quat_x quat_y quat_z quat_w

Ground truth format (output):
  timestamp enu_east enu_north enu_up quat_x quat_y quat_z quat_w
"""

import numpy as np
import pyproj
import argparse
from pathlib import Path


def ecef_to_enu(ecef_coords, lat0, lon0, h0):
    """
    Convert ECEF coordinates to local ENU frame.

    Args:
        ecef_coords: Nx3 array of ECEF coordinates (x, y, z in meters)
        lat0, lon0, h0: Origin in geodetic coordinates (degrees, degrees, meters)

    Returns:
        Nx3 array of ENU coordinates (east, north, up in meters)
    """
    # Define coordinate transformations
    ecef_proj = pyproj.Proj(proj='geocent', ellps='WGS84', datum='WGS84')
    lla_proj = pyproj.Proj(proj='latlong', ellps='WGS84', datum='WGS84')

    # Create transformer for ECEF to LLA
    transformer = pyproj.Transformer.from_proj(ecef_proj, lla_proj, always_xy=True)

    # Convert origin ECEF to geodetic (for rotation matrix)
    lon0_rad = np.radians(lon0)
    lat0_rad = np.radians(lat0)

    # Rotation matrix from ECEF to ENU
    R_enu = np.array([
        [-np.sin(lon0_rad), np.cos(lon0_rad), 0],
        [-np.sin(lat0_rad) * np.cos(lon0_rad), -np.sin(lat0_rad) * np.sin(lon0_rad), np.cos(lat0_rad)],
        [np.cos(lat0_rad) * np.cos(lon0_rad), np.cos(lat0_rad) * np.sin(lon0_rad), np.sin(lat0_rad)]
    ])

    # Convert origin to ECEF
    transformer_to_ecef = pyproj.Transformer.from_proj(lla_proj, ecef_proj, always_xy=True)
    x0, y0, z0 = transformer_to_ecef.transform(lon0, lat0, h0)

    # Compute ECEF differences
    d_ecef = ecef_coords - np.array([x0, y0, z0])

    # Transform to ENU
    enu_coords = d_ecef @ R_enu.T

    return enu_coords


def main():
    parser = argparse.ArgumentParser(
        description='Convert M2DGR ground truth from ECEF to ENU',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
Examples:
  %(prog)s gate_01_gt.txt gate_01_gt_enu.txt
  %(prog)s street_01_gt.txt street_01_gt_enu.txt

The first pose in the ground truth file will be used as the local origin (0, 0, 0).
        '''
    )
    parser.add_argument('input_file', type=Path, help='Input GT file (ECEF format)')
    parser.add_argument('output_file', type=Path, help='Output GT file (ENU format)')
    parser.add_argument('--verbose', '-v', action='store_true', help='Verbose output')

    args = parser.parse_args()

    # Check input file exists
    if not args.input_file.exists():
        print(f"Error: Input file not found: {args.input_file}")
        return 1

    # Read ground truth file
    print(f"Reading {args.input_file}...")
    try:
        data = np.loadtxt(args.input_file)
    except Exception as e:
        print(f"Error reading file: {e}")
        return 1

    if data.shape[1] != 8:
        print(f"Error: Expected 8 columns, got {data.shape[1]}")
        print("Expected format: timestamp ecef_x ecef_y ecef_z quat_x quat_y quat_z quat_w")
        return 1

    timestamps = data[:, 0]
    ecef_positions = data[:, 1:4]  # x, y, z in ECEF
    quaternions = data[:, 4:8]     # qx, qy, qz, qw

    print(f"Loaded {len(timestamps)} poses")
    if args.verbose:
        print(f"Time range: {timestamps[0]:.3f}s to {timestamps[-1]:.3f}s")
        print(f"Duration: {timestamps[-1] - timestamps[0]:.1f}s")
        print(f"First ECEF position: [{ecef_positions[0, 0]:.2f}, {ecef_positions[0, 1]:.2f}, {ecef_positions[0, 2]:.2f}]")

    # Use first pose as origin
    ecef_origin = ecef_positions[0]

    # Convert origin to geodetic
    ecef_proj = pyproj.Proj(proj='geocent', ellps='WGS84', datum='WGS84')
    lla_proj = pyproj.Proj(proj='latlong', ellps='WGS84', datum='WGS84')
    transformer = pyproj.Transformer.from_proj(ecef_proj, lla_proj, always_xy=True)

    lon0, lat0, h0 = transformer.transform(
        ecef_origin[0], ecef_origin[1], ecef_origin[2]
    )

    print(f"Origin (geodetic): lat={lat0:.8f}°, lon={lon0:.8f}°, h={h0:.2f}m")

    # Convert all positions to ENU
    print("Converting to ENU...")
    enu_positions = ecef_to_enu(ecef_positions, lat0, lon0, h0)

    # Verify origin is near zero
    origin_dist = np.linalg.norm(enu_positions[0])
    if origin_dist > 1.0:
        print(f"Warning: Origin not at (0, 0, 0), distance: {origin_dist:.3f}m")
    else:
        if args.verbose:
            print(f"✓ Origin at (0, 0, 0), distance: {origin_dist:.6f}m")

    print(f"First ENU position: [{enu_positions[0, 0]:.6f}, {enu_positions[0, 1]:.6f}, {enu_positions[0, 2]:.6f}]")
    print(f"ENU trajectory extent:")
    print(f"  East:  [{enu_positions[:, 0].min():.2f}, {enu_positions[:, 0].max():.2f}] m")
    print(f"  North: [{enu_positions[:, 1].min():.2f}, {enu_positions[:, 1].max():.2f}] m")
    print(f"  Up:    [{enu_positions[:, 2].min():.2f}, {enu_positions[:, 2].max():.2f}] m")

    # Calculate total trajectory distance
    distances = np.linalg.norm(np.diff(enu_positions, axis=0), axis=1)
    total_distance = np.sum(distances)
    print(f"Total trajectory distance: {total_distance:.2f} m")

    # Save to output file
    output_data = np.hstack([
        timestamps[:, np.newaxis],
        enu_positions,
        quaternions
    ])

    print(f"Writing {args.output_file}...")
    np.savetxt(
        args.output_file, output_data,
        fmt='%.9f %.6f %.6f %.6f %.6f %.6f %.6f %.6f',
        header='timestamp(s) enu_east(m) enu_north(m) enu_up(m) quat_x quat_y quat_z quat_w',
        comments=''
    )

    print("")
    print("✓ Conversion complete!")
    print(f"Output saved to: {args.output_file}")

    return 0


if __name__ == '__main__':
    exit(main())
