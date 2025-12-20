# NDT + EKF Localization System

**3D LiDAR-based localization using NDT scan matching and EKF sensor fusion for ROS2 Humble**

## System Requirements

### Hardware Requirements
- **CPU**: 4+ cores recommended (NDT uses OpenMP parallelization)
- **RAM**: 4 GB minimum, 8 GB recommended
- **Storage**: 20+ GB for datasets and maps

### Software Requirements

#### Required Packages
- **ROS2 Humble** (Ubuntu 22.04)
- **Point Cloud Library (PCL)**: 1.12+
  ```bash
  sudo apt install libpcl-dev
  ```
- **Eigen3**: 3.4+
  ```bash
  sudo apt install libeigen3-dev
  ```
- **ROS2 Packages**:
  ```bash
  sudo apt install \
    ros-humble-robot-localization \
    ros-humble-pcl-ros \
    ros-humble-pcl-conversions \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-sensor-msgs \
    ros-humble-rviz2
  ```
- **NDT OMP** (install from source):
  ```bash
  cd ~/ndt_ekf_test/src
  git clone https://github.com/koide3/ndt_omp.git
  cd ~/ndt_ekf_test
  colcon build --packages-select ndt_omp
  ```

### Dataset Requirements
- **M2DGR Dataset** (default): Multi-modal dataset with LiDAR, IMU, GPS
  - Download from: https://github.com/SJTU-ViSYS/M2DGR
  - Pre-built map: `maps/gate_01_map_M2DGR_CALIB.pcd`
  - Ground truth: `M2DGR_dataset/gate_01_gt_enu.txt`

## Quick Start: Single-EKF Localization

The single-EKF system is a simplified localization architecture that's easier to configure and debug than the dual-EKF system.

### 1. Build the Package

```bash
cd /home/newslab/ndt_ekf_test
source /opt/ros/humble/setup.bash
colcon build --packages-select ndt_ekf_localization
source install/setup.bash
```

### 2. Run Single-EKF System (Default Configuration)

**Basic launch (no visualization):**
```bash
ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py
```

This will:
- Play the M2DGR gate_01 bag at 0.5x speed
- Load the pre-built map
- Run NDT scan matching
- Run single-EKF sensor fusion (NDT + IMU + GPS)
- Publish localization results to `/odometry/filtered`

**Launch with RViz visualization:**
```bash
ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py enable_rviz:=true
```

### 3. View Localization Results

In RViz, you should see:
- **Map point cloud** (white/gray)
- **Current scan** (colored by height)
- **Ground truth path** (green)
- **EKF estimated path** (red)
- **Coordinate frames**: map → odom → base_link

**Monitor system status:**
```bash
# Check EKF output rate
ros2 topic hz /odometry/filtered

# View TF tree
ros2 run tf2_tools view_frames
evince frames.pdf

# Echo localization output
ros2 topic echo /odometry/filtered
```

### 4. Customize Parameters (Optional)

**Use custom bag/map:**
```bash
ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py \
  bag_path:=/path/to/your/bag \
  map_path:=/path/to/your/map.pcd \
  gt_file:=/path/to/ground_truth.txt \
  enable_rviz:=true
```

**Adjust playback speed:**
```bash
# Slower playback (better NDT performance)
ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py bag_rate:=0.3

# Real-time playback
ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py bag_rate:=1.0
```

**Disable GPS fusion:**
```bash
ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py enable_gps:=false
```

## System Architecture

### Single-EKF Architecture
```
ROS2 Bag Playback (M2DGR)
├── /velodyne_points → NDT Scan Matcher → /ndt_pose_with_covariance ─┐
├── /handsfree/imu ─────────────────────────────────────────────────┼→ Single EKF
└── /ublox/fix → Navsat Transform → /odometry/gps ─────────────────┘      ↓
                                                                    /odometry/filtered
                                                                    (map → base_link)
```

**Key Components:**
- **Map Loader**: Loads PCD map for NDT matching
- **NDT OMP**: GPU-accelerated scan-to-map matching (provides pose + covariance)
- **Single EKF**: Fuses NDT pose + IMU + GPS into single estimate
- **Navsat Transform**: Converts GPS lat/lon to local ENU coordinates
- **Ground Truth Publisher**: Publishes reference trajectory for evaluation

### Dual-EKF Architecture (Advanced)
The project also includes a dual-EKF system for production deployments:
```
LiDAR → NDT Scan Matcher → Pose Estimates ┐
IMU ────────────────────────────────────────┼→ EKF-Odom → Continuous Odometry
Wheel Odometry ─────────────────────────────┤         ↓
                                            │    EKF-Map → Global Localization
GPS → Navsat Transform → UTM Odometry ──────┘
```

See `CLAUDE.md` for details on the dual-EKF system.

## Key Features

- **Single-EKF Architecture**: Simplified localization with direct map→base_link transform
- **Multi-Sensor Fusion**: LiDAR (NDT) + IMU + GPS (optional)
- **Production-Ready**: Uses Autoware NDT OMP and robot_localization packages
- **M2DGR Dataset**: Pre-configured for gate_01 sequence with ground truth
- **Real-time Visualization**: RViz integration with path comparison

## Launch File Reference

### Single-EKF System
- **ndt_single_ekf.launch.py**: Complete single-EKF localization with M2DGR dataset
  - Parameters: `bag_path`, `map_path`, `gt_file`, `enable_rviz`, `enable_gps`, `bag_rate`

### Advanced Launches (Dual-EKF)
- **ndt_full_system.launch.py**: Complete dual-EKF system
- **m2dgr_visualization.launch.py**: M2DGR-specific visualization
- **ndt_scan_to_scan.launch.py**: Scan-to-scan odometry (no map required)

## Configuration Files

Located in `src/ndt_ekf_localization/config/`:

- **ekf_single.yaml**: Single-EKF sensor fusion parameters
- **ekf_odom.yaml / ekf_map.yaml**: Dual-EKF configurations
- **ndt_omp_params.yaml**: NDT scan matching parameters
- **navsat_params.yaml**: GPS coordinate transformation
- **sensor_calibration.yaml**: Static TF transforms (LiDAR/IMU mounting)

## Package Structure

```
ndt_ekf_localization/
├── config/                    # Configuration files
│   ├── ekf_single.yaml        # Single-EKF parameters
│   ├── ndt_omp_params.yaml    # NDT scan matching
│   └── navsat_params.yaml     # GPS transformation
├── launch/                    # Launch files
│   ├── ndt_single_ekf.launch.py        # Single-EKF system
│   ├── ndt_full_system.launch.py       # Dual-EKF system
│   └── m2dgr_visualization.launch.py   # Visualization
├── maps/                      # PCD map files
│   └── gate_01_map_M2DGR_CALIB.pcd
├── rviz/                      # RViz configurations
│   └── single_ekf_visualization.rviz
├── scripts/                   # Python utilities
│   ├── initial_pose_publisher.py
│   ├── odom_to_path_node.py
│   └── build_map_from_gt.py
├── src/                       # C++ source code
│   ├── ndt_omp_node.cpp       # NDT scan matcher
│   ├── map_loader_node.cpp    # Map loading
│   └── ndt_scan_to_scan_node.cpp
├── CLAUDE.md                  # Comprehensive documentation
└── README.md                  # This file
```

## Documentation

### Quick Reference (This File)
- System requirements and installation
- Quick start guide for single-EKF system
- Common launch configurations

### Comprehensive Guide (CLAUDE.md)
- Detailed algorithm explanations (NDT, EKF)
- Parameter tuning guidelines
- Dual-EKF architecture
- Dataset integration (CMHT, M2DGR)
- Advanced troubleshooting

## Monitoring System Health

**Single-EKF Topics:**
```bash
# Check EKF localization output
ros2 topic hz /odometry/filtered
ros2 topic echo /odometry/filtered

# Check NDT matching
ros2 topic hz /ndt_pose_with_covariance

# Check GPS conversion (if enabled)
ros2 topic hz /odometry/gps

# View TF tree
ros2 run tf2_tools view_frames
evince frames.pdf
```

**Dual-EKF Topics:**
```bash
# Check dual EKF outputs
ros2 topic hz /odometry/local   # Continuous odometry
ros2 topic hz /odometry/global  # Global localization
ros2 topic echo /localization/status
```

## Troubleshooting

### Issue: "No tf from map to base_link" or RViz shows no data

**Symptoms:** RViz is blank, TF errors in terminal

**Solutions:**
1. Check that the bag is playing:
   ```bash
   ros2 topic list | grep velodyne
   ```
2. Verify map is loaded:
   ```bash
   ros2 topic echo /map/pointcloud --once
   ```
3. Check NDT is publishing:
   ```bash
   ros2 topic hz /ndt_pose_with_covariance
   ```
4. Verify EKF is running:
   ```bash
   ros2 node list | grep ekf
   ```

### Issue: NDT not converging or publishing

**Symptoms:** No output on `/ndt_pose_with_covariance`

**Solutions:**
1. Check initial pose was set (should auto-publish from ground truth)
2. Verify LiDAR data is arriving:
   ```bash
   ros2 topic hz /velodyne_points
   ```
3. Reduce NDT resolution in `config/ndt_omp_params.yaml`:
   ```yaml
   ndt_resolution: 1.5  # Try 1.0-2.0 range
   ```
4. Slow down bag playback:
   ```bash
   ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py bag_rate:=0.3
   ```

### Issue: EKF output diverges from ground truth

**Symptoms:** Red path (EKF) deviates significantly from green path (GT)

**Solutions:**
1. Enable GPS fusion (if not already enabled):
   ```bash
   ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py enable_gps:=true
   ```
2. Check navsat_transform is running:
   ```bash
   ros2 node list | grep navsat
   ros2 topic hz /odometry/gps
   ```
3. Verify GPS yaw offset in `config/navsat_params.yaml`:
   ```yaml
   yaw_offset: 0.0  # Critical for M2DGR dataset!
   ```
4. Enable EKF diagnostics in `config/ekf_single.yaml`:
   ```yaml
   print_diagnostics: true
   ```

### Issue: Bag playback too fast, NDT can't keep up

**Symptoms:** High CPU usage, dropped frames, poor matching

**Solutions:**
1. Reduce playback rate:
   ```bash
   ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py bag_rate:=0.5
   ```
2. Increase NDT resolution (faster but less accurate):
   ```yaml
   ndt_resolution: 2.5  # in config/ndt_omp_params.yaml
   ```

## Performance Expectations

### Accuracy (M2DGR gate_01 dataset)
- **With GPS**: ~4.1m RMS position error
- **Without GPS**: ~16.8m RMS position error
- **Orientation**: < 5° heading error

### Computational Performance
- **CPU**: 40-60% on 4-core system (at 0.5x playback)
- **Memory**: < 2 GB RAM
- **NDT matching**: 50-100ms per scan
- **EKF update rate**: 30-50 Hz

### Real-time Capability
- Can run at real-time (1.0x) on modern CPUs
- Recommended 0.5x for evaluation to ensure stable NDT convergence

## Advanced Usage

### Building a Map from Ground Truth

If you have ground truth poses, you can build a map:

```bash
# Edit map building script with your dataset paths
python3 scripts/build_map_from_gt.py \
  --bag /path/to/bag \
  --gt /path/to/ground_truth.txt \
  --output maps/my_map.pcd
```

### Running Evaluation

Automatically evaluate localization accuracy:

```bash
bash scripts/run_evaluation.sh
```

Results are saved to `evaluation_results/` with timestamped CSV files.

### Using Your Own Dataset

Requirements:
1. ROS2 bag with LiDAR point cloud topic
2. IMU data (optional but recommended)
3. GPS data (optional)
4. Ground truth poses for evaluation (optional)
5. Pre-built PCD map

Update the launch file parameters to point to your data.

## References

### Datasets
- **M2DGR Dataset** (used by default): https://github.com/SJTU-ViSYS/M2DGR
  - Multi-modal dataset with LiDAR, IMU, GPS, ground truth
  - Gate sequences ideal for localization testing
- **CMHT Dataset**: https://www.frdr-dfdr.ca/repo/dataset/88b29aa4-b77a-4500-8812-9bec4bae9a16
  - Alternative ROS2 dataset with adverse weather conditions

### Key Packages
- **NDT OMP**: https://github.com/koide3/ndt_omp
  - OpenMP-accelerated NDT implementation
- **robot_localization**: https://github.com/cra-ros-pkg/robot_localization
  - ROS2 EKF sensor fusion package
- **Autoware**: https://github.com/autowarefoundation/autoware
  - Production autonomous driving stack

### Documentation
- **REP-105** (Coordinate Frames): https://www.ros.org/reps/rep-0105.html
- **ROS2 Humble**: https://docs.ros.org/en/humble/

## Additional Documentation

- **CLAUDE.md**: Comprehensive technical documentation including:
  - Detailed algorithm explanations
  - Dual-EKF architecture guide
  - Parameter tuning reference
  - Dataset integration guides
  - Advanced troubleshooting

## Support

**Project Location**: `/home/newslab/ndt_ekf_test`

**Package Name**: `ndt_ekf_localization`

**Maintainer**: NewsLab Team

For technical details and advanced configuration, see `CLAUDE.md` in the package directory.

---

*NDT + EKF Localization System*
*ROS2 Humble | Ubuntu 22.04*
*Version 1.0.0*
