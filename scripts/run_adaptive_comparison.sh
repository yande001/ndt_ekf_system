#!/bin/bash
###############################################################################
# Adaptive NDT Comparison Experiment
#
# Runs automated comparison of baseline vs adaptive NDT configurations:
#   - 3 baseline runs (adaptive OFF)
#   - 3 adaptive runs (adaptive ON)
#   - Automated analysis with statistical comparison
#
# Usage:
#   bash scripts/run_adaptive_comparison.sh
#
# Output:
#   evaluation_results/adaptive_comparison_YYYYMMDD_HHMMSS/
#     ├── baseline/run_{1,2,3}/evaluation.csv
#     ├── adaptive/run_{1,2,3}/evaluation.csv
#     └── analysis/comparison_report.txt + plots
###############################################################################

set -e  # Exit on error

# Configuration
NUM_RUNS=3
EVALUATION_DURATION=90  # seconds
INIT_WAIT=30  # seconds for system initialization
CLEANUP_WAIT=5  # seconds between runs

# Create timestamped output directory
OUTPUT_BASE="evaluation_results/adaptive_comparison_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${OUTPUT_BASE}"/{baseline,adaptive,analysis}

echo "========================================================================"
echo "Adaptive NDT Comparison Experiment"
echo "========================================================================"
echo "Output directory: ${OUTPUT_BASE}"
echo "Runs per configuration: ${NUM_RUNS}"
echo "Evaluation duration: ${EVALUATION_DURATION}s"
echo ""

# Source ROS2 workspace
echo "[INFO] Sourcing ROS2 workspace..."
source /opt/ros/humble/setup.bash
source /home/newslab/ndt_ekf_test/install/setup.bash

###############################################################################
# Function: Run single evaluation
###############################################################################
run_single_evaluation() {
    local config_name=$1     # "baseline" or "adaptive"
    local enable_adaptive=$2 # "false" or "true"
    local run_number=$3

    local output_dir="${OUTPUT_BASE}/${config_name}/run_${run_number}"
    mkdir -p "${output_dir}"

    echo ""
    echo "========================================================================"
    echo "[${config_name} Run ${run_number}/${NUM_RUNS}] Starting evaluation..."
    echo "========================================================================"

    # Launch system in background
    echo "[INFO] Launching NDT-EKF localization system..."
    ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py \
        enable_rviz:=false \
        bag_rate:=0.5 \
        > "${output_dir}/system.log" 2>&1 &

    local launch_pid=$!
    echo "[INFO] System launched (PID: ${launch_pid})"

    # Wait for system initialization
    echo "[INFO] Waiting ${INIT_WAIT}s for system initialization..."
    sleep ${INIT_WAIT}

    # Override adaptive NDT parameter
    echo "[INFO] Setting enable_adaptive_resolution=${enable_adaptive}..."
    ros2 param set /ndt_scan_matcher enable_adaptive_resolution ${enable_adaptive} || {
        echo "[WARN] Failed to set parameter, continuing anyway..."
    }

    # Verify parameter was set
    local param_value=$(ros2 param get /ndt_scan_matcher enable_adaptive_resolution 2>/dev/null | grep -oP 'Boolean value is: \K.*' || echo "unknown")
    echo "[INFO] Current enable_adaptive_resolution: ${param_value}"

    # Run evaluation node
    echo "[INFO] Running evaluation for ${EVALUATION_DURATION}s..."
    timeout ${EVALUATION_DURATION} ros2 run ndt_ekf_localization ndt_evaluation_enhanced_node.py \
        --ros-args \
        -p output_file:="${output_dir}/evaluation.csv" \
        -r /odometry/global:=/odometry/filtered \
        >> "${output_dir}/evaluation.log" 2>&1 || {
        echo "[INFO] Evaluation completed (timeout expected)"
    }

    # Cleanup processes
    echo "[INFO] Cleaning up processes..."
    kill ${launch_pid} 2>/dev/null || true
    pkill -f "ros2 launch ndt_single_ekf" 2>/dev/null || true
    pkill -f "ndt_scan_matcher" 2>/dev/null || true
    pkill -f "ekf_node" 2>/dev/null || true
    pkill -f "ros2 bag play" 2>/dev/null || true
    pkill -f "ndt_evaluation_enhanced" 2>/dev/null || true
    sleep ${CLEANUP_WAIT}

    # Verify output
    if [ -f "${output_dir}/evaluation.csv" ]; then
        local line_count=$(wc -l < "${output_dir}/evaluation.csv")
        echo "[SUCCESS] Evaluation data collected: ${line_count} lines"
    else
        echo "[ERROR] No evaluation data generated!"
        return 1
    fi

    echo "[${config_name} Run ${run_number}/${NUM_RUNS}] Completed"
}

###############################################################################
# Main Experiment Execution
###############################################################################

# Run baseline experiments (adaptive OFF)
echo ""
echo "========================================================================"
echo "BASELINE CONFIGURATION (Adaptive OFF)"
echo "========================================================================"
for i in $(seq 1 $NUM_RUNS); do
    run_single_evaluation "baseline" "false" "$i"
done

# Run adaptive experiments (adaptive ON)
echo ""
echo "========================================================================"
echo "ADAPTIVE CONFIGURATION (Adaptive ON)"
echo "========================================================================"
for i in $(seq 1 $NUM_RUNS); do
    run_single_evaluation "adaptive" "true" "$i"
done

###############################################################################
# Analysis
###############################################################################

echo ""
echo "========================================================================"
echo "RUNNING STATISTICAL ANALYSIS"
echo "========================================================================"

# Check if analysis script exists
if [ ! -f "scripts/analyze_adaptive_comparison.py" ]; then
    echo "[WARN] Analysis script not found. Skipping analysis."
    echo "[INFO] You can run analysis later with:"
    echo "  python3 scripts/analyze_adaptive_comparison.py \\"
    echo "    --baseline-dir ${OUTPUT_BASE}/baseline \\"
    echo "    --adaptive-dir ${OUTPUT_BASE}/adaptive \\"
    echo "    --output-dir ${OUTPUT_BASE}/analysis"
else
    python3 scripts/analyze_adaptive_comparison.py \
        --baseline-dir "${OUTPUT_BASE}/baseline" \
        --adaptive-dir "${OUTPUT_BASE}/adaptive" \
        --output-dir "${OUTPUT_BASE}/analysis" || {
        echo "[WARN] Analysis failed, but results are saved"
    }
fi

###############################################################################
# Summary
###############################################################################

echo ""
echo "========================================================================"
echo "EXPERIMENT COMPLETE!"
echo "========================================================================"
echo "Results saved to: ${OUTPUT_BASE}"
echo ""
echo "Output structure:"
echo "  ${OUTPUT_BASE}/"
echo "    ├── baseline/run_{1,2,3}/evaluation.csv"
echo "    ├── adaptive/run_{1,2,3}/evaluation.csv"
echo "    └── analysis/"
echo "          ├── comparison_report.txt"
echo "          ├── comparison_errors_over_time.png"
echo "          ├── comparison_boxplots.png"
echo "          └── comparison_computational.png"
echo ""
echo "View results:"
echo "  cat ${OUTPUT_BASE}/analysis/comparison_report.txt"
echo "  xdg-open ${OUTPUT_BASE}/analysis/comparison_errors_over_time.png"
echo ""
echo "========================================================================"
