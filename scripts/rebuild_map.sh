#!/bin/bash

# Rebuild map with correct coordinate transformations
# After fixing the sensor offset issue in build_map_from_gt.py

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
source /home/newslab/ndt_ekf_test/install/setup.bash

# Create temporary script to run map builder
TEMP_SCRIPT="/tmp/run_map_builder.sh"
cat > "$TEMP_SCRIPT" <<'EOF'
#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/newslab/ndt_ekf_test/install/setup.bash

# Wait for bag to start
sleep 5

# Run map builder
echo "Starting map builder..."
python3 /home/newslab/ndt_ekf_test/src/ndt_ekf_localization/scripts/build_map_from_gt.py \
  --bag /home/newslab/ndt_ekf_test/M2DGR_dataset/ros2_bags/gate_01 \
  --gt /home/newslab/ndt_ekf_test/M2DGR_dataset/gate_01_gt_enu.txt \
  --output /home/newslab/ndt_ekf_test/maps/gate_01_map.pcd \
  --resolution 0.5 \
  --max-range 100.0
EOF

chmod +x "$TEMP_SCRIPT"

echo "[1/3] Starting bag playback in background..."
ros2 bag play "$BAG_PATH" --clock --loop &
BAG_PID=$!

echo "[2/3] Waiting 5 seconds for bag to initialize..."
sleep 5

echo "[3/3] Running map builder (this will take several minutes)..."
bash "$TEMP_SCRIPT"
MAP_BUILDER_PID=$!

# Wait for map builder to finish
wait $MAP_BUILDER_PID 2>/dev/null || {
    echo "Map builder finished or was interrupted"
}

# Stop bag playback
kill $BAG_PID 2>/dev/null || true
wait $BAG_PID 2>/dev/null || true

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

# Cleanup
rm -f "$TEMP_SCRIPT"
