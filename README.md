# NDT + EKF Localization System

**3D LiDAR-based localization using NDT scan matching and EKF sensor fusion for ROS2 Humble**

## Demo Video

[![NDT-EKF Localization Demo](https://img.youtube.com/vi/eJf2Bh-vUfI/0.jpg)](https://www.youtube.com/watch?v=eJf2Bh-vUfI)

**Demo Video – Execution Steps:**
1. `git clone https://github.com/yande001/ndt_ekf_system...`
2. `cd ndt_ekf_system/`
3. `make info` – Display system and workspace information
4. `make all` – Complete setup: install dependencies, download dataset, and build packages
5. `make run` – Run Single-EKF localization system with RViz visualization

## Report

For detailed technical documentation on the implementation and methodology, see our report:

**[Practical_Implementation_of_NDT_and_EKF_for_LiDAR_Based_3D_Localization.pdf](Practical_Implementation_of_NDT_and_EKF_for_LiDAR_Based_3D_Localization.pdf)**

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
  - **Quick Download**: Use the provided download script
    ```bash
    bash scripts/download_dataset.sh
    ```
  - **Manual Download**:
    - Original dataset: https://github.com/SJTU-ViSYS/M2DGR
    - Pre-built map: [Google Drive Link](https://drive.google.com/file/d/1At58hDahMhKE7k5GG8nfDqLLVLrCAvbB/view?usp=drive_link)
    - ROS2 bag (gate_01): [Google Drive Link](https://drive.google.com/drive/folders/1OVsHHHU75IYoQyJRxqQymlo79IpOB_DT?usp=drive_link)
  - Ground truth: `M2DGR_dataset/gate_01_gt_enu.txt` (included in repo)

## Quick Start: Single-EKF Localization

The single-EKF system is a simplified localization architecture that's easier to configure and debug than the dual-EKF system.

### Using Make (Recommended)

The easiest way to get started is using the provided Makefile:

```bash
# View all available commands
make help

# Complete setup (first time only)
make setup    # Install dependencies
make prepare  # Download dataset
make build    # Build the package

# Or do all setup steps at once
make all

# Run the system
make run      # Launch with RViz visualization
```

**Quick start for first-time users:**
```bash
cd ~/ndt_ekf_test
make all      # This will install, download, and build everything
make run      # Launch the system with visualization
```

**Check system status:**
```bash
make info     # Display installation and dataset status
```

### Manual Setup (Alternative)

If you prefer not to use Make, follow these steps:

#### 1. Build the Package

```bash
cd ~/ndt_ekf_test
source /opt/ros/humble/setup.bash
colcon build --packages-select ndt_ekf_localization
source install/setup.bash
```

#### 2. Run Single-EKF System (Default Configuration)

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

#### 3. View Localization Results

In RViz, you should see:
- **Map point cloud** (colored by height)
- **Current scan** (red)
- **Ground truth path** (red)
- **EKF estimated path** (blue)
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
└── README.md                  # This file
```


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
