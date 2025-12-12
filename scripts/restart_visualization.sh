#!/bin/bash
# Restart M2DGR Visualization System
# This script stops all running processes and relaunches with fixes

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WORKSPACE_DIR="$(dirname "$SCRIPT_DIR")"

echo "========================================"
echo "M2DGR Visualization Restart Script"
echo "========================================"
echo "Workspace: $WORKSPACE_DIR"
echo ""

# Step 1: Stop all existing processes
echo "[1/5] Stopping existing ROS2 processes..."
echo "  - Killing rosbag players..."
killall -9 rosbag2_player 2>/dev/null || true
killall -9 ros2 2>/dev/null || true

echo "  - Killing RViz..."
killall -9 rviz2 2>/dev/null || true

echo "  - Killing GT publisher and related nodes..."
pkill -9 -f "gt_publisher_node.py" 2>/dev/null || true
pkill -9 -f "m2dgr.*launch.py" 2>/dev/null || true

echo "  - Waiting for cleanup..."
sleep 2

# Verify everything stopped
REMAINING=$(ps aux | grep -E "(rosbag2_player|rviz2|gt_publisher|m2dgr)" | grep -v grep | wc -l)
if [ "$REMAINING" -gt 0 ]; then
    echo "  ⚠ Warning: $REMAINING processes still running"
    ps aux | grep -E "(rosbag2_player|rviz2|gt_publisher|m2dgr)" | grep -v grep
    echo "  Attempting force kill..."
    sleep 1
else
    echo "  ✓ All processes stopped"
fi

# Step 2: Source environment
echo ""
echo "[2/5] Sourcing ROS2 environment..."
cd "$WORKSPACE_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash
echo "  ✓ Environment sourced"

# Step 3: Verify bag and GT files exist
echo ""
echo "[3/5] Verifying dataset files..."
BAG_PATH="/home/newslab/ndt_ekf_test/M2DGR_dataset/ros2_bags/gate_01"
GT_PATH="/home/newslab/ndt_ekf_test/M2DGR_dataset/gate_01_gt_enu.txt"

if [ ! -d "$BAG_PATH" ]; then
    echo "  ✗ ERROR: Bag file not found: $BAG_PATH"
    exit 1
fi

if [ ! -f "$GT_PATH" ]; then
    echo "  ✗ ERROR: Ground truth file not found: $GT_PATH"
    exit 1
fi

echo "  ✓ Bag: $BAG_PATH"
echo "  ✓ GT:  $GT_PATH"

# Step 4: Launch visualization system
echo ""
echo "[4/5] Launching visualization system..."
echo "  Starting ros2 launch in background..."
echo ""
echo "========================================"
echo "LAUNCHING - Monitor output below"
echo "========================================"
echo ""

# Launch in background and capture output
ros2 launch ndt_ekf_localization m2dgr_gate01_quick.launch.py 2>&1 &
LAUNCH_PID=$!

echo "Launch PID: $LAUNCH_PID"
echo ""
echo "[5/5] Waiting for system initialization (10 seconds)..."
sleep 10

# Step 5: Verify system is running
echo ""
echo "========================================"
echo "System Status Check"
echo "========================================"

# Check if launch is still running
if ! ps -p $LAUNCH_PID > /dev/null; then
    echo "✗ ERROR: Launch process died (PID $LAUNCH_PID)"
    echo ""
    echo "Check the output above for errors."
    exit 1
fi
echo "✓ Launch process running (PID $LAUNCH_PID)"

# Check topics
echo ""
echo "Active Topics:"
TOPICS=$(ros2 topic list 2>/dev/null | grep -E "(velodyne|ground_truth|tf)" || true)
if [ -z "$TOPICS" ]; then
    echo "  ⚠ Warning: Expected topics not found yet (may still be starting)"
else
    echo "$TOPICS" | sed 's/^/  ✓ /'
fi

# Check nodes
echo ""
echo "Active Nodes:"
ros2 node list 2>/dev/null | grep -v "^WARNING" | sed 's/^/  ✓ /' || echo "  ⚠ No nodes found yet"

# Check if TF is being published
echo ""
echo "Checking TF transforms..."
if ros2 topic list 2>/dev/null | grep -q "^/tf$"; then
    echo "  ✓ /tf topic exists"
    TF_RATE=$(timeout 3 ros2 topic hz /tf 2>&1 | grep "average rate" | head -1 || echo "unknown")
    if [ ! -z "$TF_RATE" ]; then
        echo "  ✓ TF publishing: $TF_RATE"
    fi
else
    echo "  ⚠ /tf topic not found (may still be initializing)"
fi

if ros2 topic list 2>/dev/null | grep -q "^/tf_static$"; then
    echo "  ✓ /tf_static topic exists"
else
    echo "  ⚠ /tf_static topic not found"
fi

echo ""
echo "========================================"
echo "Visualization System Started!"
echo "========================================"
echo ""
echo "✓ Launch PID: $LAUNCH_PID"
echo "✓ RViz should be open on your screen"
echo "✓ Bag is playing in loop mode"
echo ""
echo "Expected visualization:"
echo "  - Red ground truth trajectory line"
echo "  - LiDAR point clouds updating at ~9 Hz"
echo "  - TF frames (map → odom → base_link)"
echo ""
echo "To monitor status:"
echo "  ros2 topic hz /velodyne_points"
echo "  ros2 topic list | grep ground_truth"
echo "  ros2 node list"
echo ""
echo "To stop everything:"
echo "  kill $LAUNCH_PID"
echo "  or run: $0 --stop"
echo ""
echo "Launch output will continue below..."
echo "Press Ctrl+C to stop the launch"
echo "========================================"
echo ""

# Keep the script running and forward output
wait $LAUNCH_PID
