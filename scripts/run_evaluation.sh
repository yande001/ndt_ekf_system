#!/bin/bash
# NDT OMP Evaluation Test Script
# Launches system and evaluation node, collects data

set -e

# Configuration
DURATION=90  # seconds to run evaluation
OUTPUT_DIR="/home/newslab/ndt_ekf_test/evaluation_results"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
OUTPUT_FILE="${OUTPUT_DIR}/ndt_eval_${TIMESTAMP}.csv"
LOG_FILE="${OUTPUT_DIR}/system_log_${TIMESTAMP}.log"

echo "========================================"
echo "NDT OMP Evaluation Test"
echo "========================================"
echo "Duration: ${DURATION}s"
echo "Output CSV: ${OUTPUT_FILE}"
echo "System Log: ${LOG_FILE}"
echo ""

# Source workspace
source /home/newslab/ndt_ekf_test/install/setup.bash

# Launch system in background
echo "[1/4] Launching NDT localization system..."
ros2 launch ndt_ekf_localization ndt_full_system.launch.py > "${LOG_FILE}" 2>&1 &
LAUNCH_PID=$!

# Wait for system to initialize
echo "[2/4] Waiting for system to initialize (30s)..."
sleep 30

# Check if launch is still running
if ! ps -p $LAUNCH_PID > /dev/null; then
    echo "ERROR: System launch failed!"
    cat "${LOG_FILE}"
    exit 1
fi

echo "[3/4] System initialized. Starting evaluation node..."
echo "      Collecting data for ${DURATION} seconds..."

# Launch evaluation node
timeout ${DURATION} ros2 run ndt_ekf_localization ndt_evaluation_node.py \
    --ros-args -p output_file:="${OUTPUT_FILE}" \
    -p publish_rate_hz:=1.0 || true

echo "[4/4] Evaluation complete. Stopping system..."

# Kill system launch
kill $LAUNCH_PID 2>/dev/null || true
sleep 2

# Kill any remaining nodes
pkill -f "ros2 launch" 2>/dev/null || true
pkill -f "ndt_omp" 2>/dev/null || true
pkill -f "rviz2" 2>/dev/null || true
sleep 1

echo ""
echo "========================================"
echo "Evaluation Complete!"
echo "========================================"
echo "Results saved to:"
echo "  CSV: ${OUTPUT_FILE}"
echo "  Log: ${LOG_FILE}"
echo ""

# Quick stats preview
if [ -f "${OUTPUT_FILE}" ]; then
    LINE_COUNT=$(wc -l < "${OUTPUT_FILE}")
    SAMPLE_COUNT=$((LINE_COUNT - 1))  # Exclude header
    echo "Collected ${SAMPLE_COUNT} evaluation samples"
    echo ""
    echo "Preview (first 5 samples):"
    head -6 "${OUTPUT_FILE}" | column -t -s,
else
    echo "WARNING: No evaluation data collected!"
fi

echo ""
echo "To analyze results, run:"
echo "  python3 /home/newslab/ndt_ekf_test/scripts/analyze_ndt_results.py ${OUTPUT_FILE}"
