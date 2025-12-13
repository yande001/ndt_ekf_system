#!/bin/bash

# Rebuild map with correct coordinate transformations

set -e  # Exit on error

# Paths
BAG_PATH="/home/newslab/ndt_ekf_test/M2DGR_dataset/ros2_bags/gate_01"
GT_FILE="/home/newslab/ndt_ekf_test/M2DGR_dataset/gate_01_gt_enu.txt"
OUTPUT_MAP="/home/newslab/ndt_ekf_test/maps/gate_01_map.pcd"
RESOLUTION=0.5
MAX_RANGE=100.0

echo "========================================="
echo "Rebuilding Map with Correct Transforms"
echo "========================================="
echo "Bag: $BAG_PATH"
echo "GT File: $GT_FILE"
echo "Output: $OUTPUT_MAP"
echo "Resolution: ${RESOLUTION}m"
echo "Max Range: ${MAX_RANGE}m"
echo ""

# Source ROS2
source /opt/ros/humble/setup.bash
source /home/newslab/ndt_ekf_test/install/setup.bash 2>/dev/null || true

# Run map builder
echo "Starting map builder (this may take several minutes)..."
python3 /home/newslab/ndt_ekf_test/src/ndt_ekf_localization/scripts/build_map_from_gt.py \
  --bag "$BAG_PATH" \
  --gt "$GT_FILE" \
  --output "$OUTPUT_MAP" \
  --resolution $RESOLUTION \
  --max-range $MAX_RANGE

# Check if map was created
if [ -f "$OUTPUT_MAP" ]; then
    echo ""
    echo "========================================="
    echo "Map rebuilt successfully!"
    echo "========================================="
    echo "Output: $OUTPUT_MAP"
    ls -lh "$OUTPUT_MAP"
    echo ""
    echo "Next steps:"
    echo "1. Run evaluation: bash scripts/run_evaluation.sh"
    echo "2. Check results in evaluation_results/"
else
    echo ""
    echo "ERROR: Map file not created!"
    echo "Check the logs above for errors"
    exit 1
fi
