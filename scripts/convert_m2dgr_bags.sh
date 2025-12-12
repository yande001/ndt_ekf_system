#!/bin/bash
# Convert M2DGR ROS1 bags to ROS2 format
# Usage: ./convert_m2dgr_bags.sh gate_01|street_01 [selective]

set -e

DATASET_DIR="/home/newslab/ndt_ekf_test/M2DGR_dataset"
OUTPUT_DIR="$DATASET_DIR/ros2_bags"

# Parse arguments
if [ "$#" -lt 1 ]; then
    echo "Usage: $0 [gate_01|street_01] [selective]"
    echo ""
    echo "Arguments:"
    echo "  gate_01|street_01  - Sequence to convert"
    echo "  selective          - Optional: Only convert main topics (reduces size)"
    echo ""
    echo "Examples:"
    echo "  $0 gate_01           # Convert all topics"
    echo "  $0 street_01 selective  # Convert only LiDAR, IMU, GPS"
    exit 1
fi

SEQUENCE="$1"
SELECTIVE="${2:-}"

# Set input and output paths
if [ "$SEQUENCE" == "gate_01" ]; then
    INPUT_BAG="$DATASET_DIR/gate_01.bag"
    OUTPUT_BAG="$OUTPUT_DIR/gate_01"
elif [ "$SEQUENCE" == "street_01" ]; then
    INPUT_BAG="$DATASET_DIR/street_01.bag"
    OUTPUT_BAG="$OUTPUT_DIR/street_01"
else
    echo "Error: Invalid sequence '$SEQUENCE'"
    echo "Valid options: gate_01, street_01"
    exit 1
fi

# Check input bag exists
if [ ! -f "$INPUT_BAG" ]; then
    echo "Error: Input bag not found: $INPUT_BAG"
    exit 1
fi

# Create output directory
mkdir -p "$OUTPUT_DIR"

echo "========================================"
echo "M2DGR Bag Conversion: ROS1 → ROS2"
echo "========================================"
echo "Input:  $INPUT_BAG"
echo "Output: $OUTPUT_BAG"
echo "Mode:   $([ "$SELECTIVE" == "selective" ] && echo "Selective topics only" || echo "All topics")"
echo ""

# Use rosbags.convert for conversion
if [ "$SELECTIVE" == "selective" ]; then
    echo "Converting selective topics (LiDAR, IMU, GPS)..."
    echo "This significantly reduces output size (~70-80% smaller)"
    echo ""

    python3 << EOFPYTHON
from pathlib import Path
from rosbags.convert.converter import convert

input_bag = Path('$INPUT_BAG')
output_bag = Path('$OUTPUT_BAG')

# Topics to include (selective mode)
include_topics = [
    '/velodyne_points',
    '/handsfree/imu',
    '/ublox/fix'
]

print(f'Converting from: {input_bag}')
print(f'Writing to: {output_bag}')
print(f'Including topics: {include_topics}')
print('')

convert(
    srcs=[input_bag],
    dst=output_bag,
    dst_storage='sqlite3',
    dst_version=9,
    compress=None,
    compress_mode='',
    default_typestore=None,
    typestore=None,
    exclude_topics=[],
    include_topics=include_topics,
    exclude_msgtypes=[],
    include_msgtypes=[]
)

print('')
print('Conversion complete!')
EOFPYTHON

else
    echo "Converting all topics..."
    echo "This may take 10-60 minutes depending on bag size"
    echo ""

    python3 << EOFPYTHON
from pathlib import Path
from rosbags.convert.converter import convert

input_bag = Path('$INPUT_BAG')
output_bag = Path('$OUTPUT_BAG')

print(f'Converting from: {input_bag}')
print(f'Writing to: {output_bag}')
print('')

convert(
    srcs=[input_bag],
    dst=output_bag,
    dst_storage='sqlite3',
    dst_version=9,
    compress=None,
    compress_mode='',
    default_typestore=None,
    typestore=None,
    exclude_topics=[],
    include_topics=[],
    exclude_msgtypes=[],
    include_msgtypes=[]
)

print('')
print('Conversion complete!')
EOFPYTHON

fi

echo ""
echo "========================================"
echo "Conversion Summary"
echo "========================================"
echo "Output location: $OUTPUT_BAG"
echo ""
echo "To verify the converted bag:"
echo "  ros2 bag info $OUTPUT_BAG"
echo ""
echo "To play the bag:"
echo "  ros2 bag play $OUTPUT_BAG --clock"
echo ""
