#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pclomp/ndt_omp.h>

#include <Eigen/Dense>
#include <limits>
#include <chrono>
#include <cmath>
#include <deque>
#include <unordered_map>
#include <algorithm>
#include <sstream>
#include <iomanip>

// Anisotropy statistics for adaptive NDT
struct AnisotropyStats {
  double mean = 0.0;
  double median = 0.0;
  double p90 = 0.0;
  int voxel_used = 0;
};

// Compute voxel covariance anisotropy statistics for adaptive NDT decision
AnisotropyStats computeVoxelCovAnisotropy(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    float voxel_size = 10.0f,
    int min_points_per_voxel = 10,
    double clamp_max_ratio = 1e6)
{
  AnisotropyStats stats;
  if (!cloud || cloud->empty()) return stats;

  // Voxel grid key structure
  struct Key { int x, y, z; };
  struct KeyHash {
    std::size_t operator()(const Key& k) const noexcept {
      return ((std::size_t)k.x * 73856093u) ^ ((std::size_t)k.y * 19349663u) ^ ((std::size_t)k.z * 83492791u);
    }
  };
  struct KeyEq {
    bool operator()(const Key& a, const Key& b) const noexcept {
      return a.x == b.x && a.y == b.y && a.z == b.z;
    }
  };

  // Accumulator for each voxel
  struct Accum {
    int n = 0;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d sum_xxT = Eigen::Matrix3d::Zero();
  };

  std::unordered_map<Key, Accum, KeyHash, KeyEq> voxel_map;
  voxel_map.reserve(cloud->size() / 4 + 1);

  const double inv = 1.0 / (double)voxel_size;

  // Accumulate points into voxels
  for (const auto& p : cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    Key k{ (int)std::floor(p.x * inv), (int)std::floor(p.y * inv), (int)std::floor(p.z * inv) };

    Eigen::Vector3d x(p.x, p.y, p.z);
    auto& a = voxel_map[k];
    a.n += 1;
    a.sum += x;
    a.sum_xxT += x * x.transpose();
  }

  std::vector<double> ratios;
  ratios.reserve(voxel_map.size());

  // Compute anisotropy ratio for each voxel
  for (const auto& kv : voxel_map) {
    const auto& a = kv.second;
    if (a.n < min_points_per_voxel) continue;

    Eigen::Vector3d mean = a.sum / (double)a.n;
    Eigen::Matrix3d cov = (a.sum_xxT / (double)a.n) - (mean * mean.transpose());

    // Add regularization
    cov += 1e-6 * Eigen::Matrix3d::Identity();

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    if (es.info() != Eigen::Success) continue;

    Eigen::Vector3d ev = es.eigenvalues(); // ascending order
    double lmin = std::max(ev(0), 1e-12);
    double lmax = std::max(ev(2), 1e-12);

    double r = lmax / lmin;
    r = std::min(r, clamp_max_ratio);

    ratios.push_back(r);
  }

  stats.voxel_used = (int)ratios.size();
  if (ratios.empty()) return stats;

  // Compute statistics
  double sum = 0.0;
  for (double r : ratios) sum += r;
  stats.mean = sum / ratios.size();

  // Median and p90
  std::sort(ratios.begin(), ratios.end());
  auto at = [&](double q) {
    int idx = (int)std::floor(q * (ratios.size() - 1));
    idx = std::max(0, std::min(idx, (int)ratios.size() - 1));
    return ratios[idx];
  };
  stats.median = at(0.50);
  stats.p90 = at(0.90);

  return stats;
}

class NdtOmpNode : public rclcpp::Node
{
public:
  NdtOmpNode() : Node("ndt_omp_node")
  {
    // Declare parameters
    this->declare_parameter("ndt_resolution", 2.0);
    this->declare_parameter("ndt_max_iterations", 30);
    this->declare_parameter("ndt_transformation_epsilon", 0.01);
    this->declare_parameter("ndt_step_size", 0.1);
    this->declare_parameter("ndt_num_threads", 4);
    this->declare_parameter("neighbor_search_method", "DIRECT7");
    this->declare_parameter("publish_tf", true);
    this->declare_parameter("base_frame", "base_link");
    this->declare_parameter("map_frame", "map");
    this->declare_parameter("min_scan_range", 1.0);
    this->declare_parameter("max_scan_range", 100.0);
    this->declare_parameter("min_points_threshold", 100);
    this->declare_parameter("position_covariance_scale", 1.0);
    this->declare_parameter("orientation_covariance_scale", 1.0);
    this->declare_parameter("fitness_score_threshold", 0.8);
    this->declare_parameter("imu_yaw_offset", 0.0);
    this->declare_parameter("max_position_jump", 2.0);
    this->declare_parameter("max_yaw_jump", 0.5);

    // Dataset-agnostic topic names (parameterized for different datasets)
    this->declare_parameter("scan_topic", "/velodyne_points");
    this->declare_parameter("imu_topic", "/imu/data");

    // Adaptive NDT parameters
    this->declare_parameter("enable_adaptive_resolution", false);
    this->declare_parameter("anisotropy_threshold", 40.0);
    this->declare_parameter("multi_scale_resolutions", std::vector<double>{2.0, 1.5, 1.0});
    this->declare_parameter("min_improve_ratio", 0.02);

    // EKF velocity prediction parameters (bidirectional feedback - single-EKF)
    this->declare_parameter("use_ekf_prediction", false);
    this->declare_parameter("ekf_topic", "/odometry/filtered");
    this->declare_parameter("ekf_timeout", 0.5);
    this->declare_parameter("max_prediction_dt", 0.2);
    this->declare_parameter("use_ekf_yaw", false);
    this->declare_parameter("enable_ekf_diagnostics", true);

    // Get parameters
    ndt_resolution_ = this->get_parameter("ndt_resolution").as_double();
    ndt_max_iterations_ = this->get_parameter("ndt_max_iterations").as_int();
    ndt_transformation_epsilon_ = this->get_parameter("ndt_transformation_epsilon").as_double();
    ndt_step_size_ = this->get_parameter("ndt_step_size").as_double();
    ndt_num_threads_ = this->get_parameter("ndt_num_threads").as_int();
    neighbor_search_method_ = this->get_parameter("neighbor_search_method").as_string();
    publish_tf_ = this->get_parameter("publish_tf").as_bool();
    base_frame_ = this->get_parameter("base_frame").as_string();
    map_frame_ = this->get_parameter("map_frame").as_string();
    min_scan_range_ = this->get_parameter("min_scan_range").as_double();
    max_scan_range_ = this->get_parameter("max_scan_range").as_double();
    min_points_threshold_ = this->get_parameter("min_points_threshold").as_int();
    position_covariance_scale_ = this->get_parameter("position_covariance_scale").as_double();
    orientation_covariance_scale_ = this->get_parameter("orientation_covariance_scale").as_double();
    fitness_score_threshold_ = this->get_parameter("fitness_score_threshold").as_double();
    imu_yaw_offset_ = this->get_parameter("imu_yaw_offset").as_double();
    max_position_jump_ = this->get_parameter("max_position_jump").as_double();
    max_yaw_jump_ = this->get_parameter("max_yaw_jump").as_double();
    scan_topic_ = this->get_parameter("scan_topic").as_string();
    imu_topic_ = this->get_parameter("imu_topic").as_string();
    enable_adaptive_resolution_ = this->get_parameter("enable_adaptive_resolution").as_bool();
    anisotropy_threshold_ = this->get_parameter("anisotropy_threshold").as_double();
    multi_scale_resolutions_ = this->get_parameter("multi_scale_resolutions").as_double_array();
    min_improve_ratio_ = this->get_parameter("min_improve_ratio").as_double();
    use_ekf_prediction_ = this->get_parameter("use_ekf_prediction").as_bool();
    ekf_topic_ = this->get_parameter("ekf_topic").as_string();
    ekf_timeout_ = this->get_parameter("ekf_timeout").as_double();
    max_prediction_dt_ = this->get_parameter("max_prediction_dt").as_double();
    use_ekf_yaw_ = this->get_parameter("use_ekf_yaw").as_bool();
    enable_ekf_diagnostics_ = this->get_parameter("enable_ekf_diagnostics").as_bool();

    // Initialize NDT
    ndt_ = std::make_shared<pclomp::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ>>();
    ndt_->setResolution(ndt_resolution_);
    ndt_->setMaximumIterations(ndt_max_iterations_);
    ndt_->setTransformationEpsilon(ndt_transformation_epsilon_);
    ndt_->setStepSize(ndt_step_size_);
    ndt_->setNumThreads(ndt_num_threads_);

    // Set neighbor search method
    if (neighbor_search_method_ == "KDTREE") {
      ndt_->setNeighborhoodSearchMethod(pclomp::KDTREE);
    } else if (neighbor_search_method_ == "DIRECT1") {
      ndt_->setNeighborhoodSearchMethod(pclomp::DIRECT1);
    } else if (neighbor_search_method_ == "DIRECT7") {
      ndt_->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    } else {
      RCLCPP_WARN(this->get_logger(), "Unknown neighbor search method '%s', defaulting to DIRECT7",
                  neighbor_search_method_.c_str());
      ndt_->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    }

    // Create subscribers
    auto qos_transient_local = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

    map_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/map/pointcloud", qos_transient_local,
      std::bind(&NdtOmpNode::map_callback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&NdtOmpNode::scan_callback, this, std::placeholders::_1));

    // Use volatile QoS to avoid receiving stale messages from previous runs
    // The initial_pose_publisher should publish repeatedly until acknowledged
    auto qos_initial_pose = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/ekf_pose_with_covariance", qos_initial_pose,
      std::bind(&NdtOmpNode::initial_pose_callback, this, std::placeholders::_1));

    // Subscribe to IMU for yaw prediction
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&NdtOmpNode::imu_callback, this, std::placeholders::_1));

    // Subscribe to single-EKF odometry for velocity-based pose prediction (bidirectional feedback)
    if (use_ekf_prediction_) {
      ekf_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        ekf_topic_, rclcpp::SensorDataQoS(),
        std::bind(&NdtOmpNode::ekf_odom_callback, this, std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(), "EKF velocity prediction ENABLED - subscribing to %s",
                  ekf_topic_.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "EKF velocity prediction DISABLED - using previous pose method");
    }

    // Create publishers
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/ndt_pose", 10);
    pose_with_cov_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/ndt_pose_with_covariance", 10);
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/ndt_path", 10);
    diagnostics_pub_ = this->create_publisher<std_msgs::msg::String>("/ndt_diagnostics", 10);

    // Create TF broadcaster and listener
    if (publish_tf_) {
      tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    }
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Initialize state
    map_received_ = false;
    initial_pose_received_ = false;
    tf_validated_ = false;  // TF must be validated before processing
    previous_pose_ = Eigen::Matrix4f::Identity();

    // Initialize IMU state
    last_imu_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    current_imu_yaw_ = 0.0;
    imu_initialized_ = false;
    initial_imu_yaw_ = 0.0;
    initial_pose_yaw_ = 0.0;

    // Initialize EKF prediction state (bidirectional feedback)
    last_ekf_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    ekf_initialized_ = false;

    // Initialize path for visualization
    ndt_path_.header.frame_id = map_frame_;

    RCLCPP_INFO(this->get_logger(), "NDT OMP node initialized");
    RCLCPP_INFO(this->get_logger(), "  Resolution: %.2f m", ndt_resolution_);
    RCLCPP_INFO(this->get_logger(), "  Max iterations: %d", ndt_max_iterations_);
    RCLCPP_INFO(this->get_logger(), "  Threads: %d", ndt_num_threads_);
    RCLCPP_INFO(this->get_logger(), "  Method: %s", neighbor_search_method_.c_str());
    RCLCPP_INFO(this->get_logger(), "  IMU-aided yaw prediction: ENABLED");
    RCLCPP_INFO(this->get_logger(), "  IMU yaw offset: %.3f rad (%.1f deg)", imu_yaw_offset_, imu_yaw_offset_ * 180.0 / M_PI);
    RCLCPP_INFO(this->get_logger(), "  Fitness threshold: %.2f", fitness_score_threshold_);
    RCLCPP_INFO(this->get_logger(), "  Max position jump: %.1f m", max_position_jump_);
    RCLCPP_INFO(this->get_logger(), "  Max yaw jump: %.2f rad (%.1f deg)", max_yaw_jump_, max_yaw_jump_ * 180.0 / M_PI);
  }

private:
  // Helper function to compute angle difference with wrapping
  static inline double angle_diff(double a, double b) {
    double diff = a - b;
    while (diff > M_PI) diff -= 2.0 * M_PI;
    while (diff < -M_PI) diff += 2.0 * M_PI;
    return diff;
  }

  void map_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "Received map with %lu points", msg->width * msg->height);

    // Convert to PCL format
    pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *map_cloud);

    // Set as NDT target
    ndt_->setInputTarget(map_cloud);
    map_received_ = true;

    RCLCPP_INFO(this->get_logger(), "Map set as NDT target (%zu points)", map_cloud->size());
  }

  void initial_pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (initial_pose_received_) {
      return; // Only use first initial pose
    }

    RCLCPP_INFO(this->get_logger(), "Received initial pose (base_link frame): x=%.2f, y=%.2f, z=%.2f",
                msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);

    // NOTE: TF validation disabled - using identity transform directly
    // The M2DGR_CALIB map was built without the sensor offset, so we treat
    // sensor frame and base_link as identical (identity TF)
    tf_validated_ = true;
    RCLCPP_INFO(this->get_logger(), "TF validation disabled - using identity transform");

    // Convert initial pose (in base_link frame) to Eigen matrix
    Eigen::Quaternionf q(
      msg->pose.pose.orientation.w,
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z
    );
    Eigen::Matrix3f rotation = q.toRotationMatrix();

    Eigen::Matrix4f T_map_base = Eigen::Matrix4f::Identity();
    T_map_base.block<3, 3>(0, 0) = rotation;
    T_map_base(0, 3) = msg->pose.pose.position.x;
    T_map_base(1, 3) = msg->pose.pose.position.y;
    T_map_base(2, 3) = msg->pose.pose.position.z;

    // Using identity transform (T_base_sensor = I)
    // T_map_sensor = T_map_base * I = T_map_base
    // This means sensor frame = base_link frame for this configuration
    previous_pose_ = T_map_base;

    // Store initial yaw for IMU prediction
    initial_pose_yaw_ = std::atan2(rotation(1, 0), rotation(0, 0));

    RCLCPP_INFO(this->get_logger(), "Initial pose set (identity TF - sensor=base_link):");
    RCLCPP_INFO(this->get_logger(), "  Position: x=%.2f, y=%.2f, z=%.2f",
                msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    RCLCPP_INFO(this->get_logger(), "  Initial yaw: %.1f deg", initial_pose_yaw_ * 180.0 / M_PI);

    initial_pose_received_ = true;
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    // Extract yaw from IMU orientation
    // M2DGR uses xyzw quaternion order
    double qx = msg->orientation.x;
    double qy = msg->orientation.y;
    double qz = msg->orientation.z;
    double qw = msg->orientation.w;

    // Compute yaw from quaternion
    double siny_cosp = 2.0 * (qw * qz + qx * qy);
    double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    double imu_yaw_raw = std::atan2(siny_cosp, cosy_cosp);

    // Apply IMU-to-map yaw offset to correct for frame convention difference
    double imu_yaw = imu_yaw_raw - imu_yaw_offset_;

    if (!imu_initialized_ && initial_pose_received_) {
      // Initialize IMU reference
      initial_imu_yaw_ = imu_yaw;
      current_imu_yaw_ = initial_pose_yaw_;
      imu_initialized_ = true;
      last_imu_time_ = msg->header.stamp;
      RCLCPP_INFO(this->get_logger(), "IMU initialized: raw_yaw=%.1f deg, offset=%.1f deg, corrected=%.1f deg",
                  imu_yaw_raw * 180.0 / M_PI, imu_yaw_offset_ * 180.0 / M_PI, imu_yaw * 180.0 / M_PI);
      return;
    }

    if (imu_initialized_) {
      // Compute yaw delta from IMU (offset already applied)
      double delta_yaw = imu_yaw - initial_imu_yaw_;
      // Normalize to [-pi, pi]
      while (delta_yaw > M_PI) delta_yaw -= 2.0 * M_PI;
      while (delta_yaw < -M_PI) delta_yaw += 2.0 * M_PI;

      // Update predicted yaw
      current_imu_yaw_ = initial_pose_yaw_ + delta_yaw;
      // Normalize result to [-pi, pi]
      while (current_imu_yaw_ > M_PI) current_imu_yaw_ -= 2.0 * M_PI;
      while (current_imu_yaw_ < -M_PI) current_imu_yaw_ += 2.0 * M_PI;

      last_imu_time_ = msg->header.stamp;
    }
  }

  void ekf_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    // Store latest EKF odometry state for velocity-based pose prediction
    latest_ekf_odom_ = msg;
    last_ekf_time_ = msg->header.stamp;

    // Extract pose and twist for quick access in prediction
    ekf_pose_ = msg->pose.pose;
    ekf_twist_ = msg->twist.twist;

    // Mark EKF as initialized
    ekf_initialized_ = true;

    // Diagnostic logging (throttled to avoid spam - every 10 seconds)
    if (enable_ekf_diagnostics_) {
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
        "EKF state: pos=(%.2f, %.2f) m, vel=(%.2f, %.2f) m/s, vyaw=%.3f rad/s",
        ekf_pose_.position.x, ekf_pose_.position.y,
        ekf_twist_.linear.x, ekf_twist_.linear.y,
        ekf_twist_.angular.z);
    }
  }

  // Predict pose at target timestamp using EKF velocity extrapolation
  // Uses previous NDT pose (map frame) + EKF velocities to predict motion
  Eigen::Matrix4f predict_pose_from_ekf(const rclcpp::Time& target_time)
  {
    // Default fallback: use previous pose
    Eigen::Matrix4f predicted_pose = previous_pose_;

    // Validation 1: Is EKF initialized?
    if (!ekf_initialized_) {
      if (enable_ekf_diagnostics_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "EKF not initialized - using previous pose");
      }
      return predicted_pose;
    }

    // Validation 2: Is EKF data fresh enough?
    double ekf_age = (target_time - last_ekf_time_).seconds();
    if (ekf_age > ekf_timeout_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "EKF data stale (%.2f s > %.2f s timeout) - using previous pose",
        ekf_age, ekf_timeout_);
      return predicted_pose;
    }

    // Compute prediction time delta
    double dt = (target_time - last_ekf_time_).seconds();

    // Validation 3: Is prediction dt reasonable?
    if (std::abs(dt) > max_prediction_dt_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Prediction dt too large (%.2f s) - clamping to %.2f s",
        dt, max_prediction_dt_);
      dt = std::copysign(max_prediction_dt_, dt);
    }

    // Extract base position from previous NDT pose (map frame)
    // CRITICAL: Use previous_pose_, NOT ekf_pose_!
    // ekf_pose_ is in odom frame (starts at 0,0), but NDT needs map frame
    double x_base = previous_pose_(0, 3);
    double y_base = previous_pose_(1, 3);
    double z_base = previous_pose_(2, 3);

    // Extract velocities from EKF (frame-independent for short dt)
    double vx = ekf_twist_.linear.x;
    double vy = ekf_twist_.linear.y;
    double vyaw = ekf_twist_.angular.z;

    // Predict position using velocity extrapolation
    double x_pred = x_base + vx * dt;
    double y_pred = y_base + vy * dt;
    double z_pred = z_base;  // Keep z constant (2D ground vehicle)

    // Predict yaw
    double yaw_pred;
    if (use_ekf_yaw_) {
      // Option A: Use EKF yaw with vyaw extrapolation (experimental)
      // Extract yaw from EKF quaternion
      double qx = ekf_pose_.orientation.x;
      double qy = ekf_pose_.orientation.y;
      double qz = ekf_pose_.orientation.z;
      double qw = ekf_pose_.orientation.w;

      double siny_cosp = 2.0 * (qw * qz + qx * qy);
      double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
      double ekf_yaw = std::atan2(siny_cosp, cosy_cosp);

      // Extrapolate yaw using angular velocity
      yaw_pred = ekf_yaw + vyaw * dt;

      // Normalize to [-π, π]
      while (yaw_pred > M_PI) yaw_pred -= 2.0 * M_PI;
      while (yaw_pred < -M_PI) yaw_pred += 2.0 * M_PI;
    } else {
      // Option B: Use IMU yaw (RECOMMENDED - proven reliable)
      yaw_pred = current_imu_yaw_;
    }

    // Build transformation matrix
    Eigen::Matrix3f rotation;
    rotation << std::cos(yaw_pred), -std::sin(yaw_pred), 0,
                std::sin(yaw_pred),  std::cos(yaw_pred), 0,
                0, 0, 1;

    predicted_pose.setIdentity();
    predicted_pose.block<3, 3>(0, 0) = rotation;
    predicted_pose(0, 3) = static_cast<float>(x_pred);
    predicted_pose(1, 3) = static_cast<float>(y_pred);
    predicted_pose(2, 3) = static_cast<float>(z_pred);

    // Diagnostic output (throttled to every 5 seconds)
    if (enable_ekf_diagnostics_) {
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "EKF velocity prediction: dt=%.3f s, vel=(%.2f, %.2f) m/s, "
        "motion=(Δx=%.2f, Δy=%.2f) m, yaw=%.1f°",
        dt, vx, vy, vx*dt, vy*dt, yaw_pred * 180.0 / M_PI);
    }

    return predicted_pose;
  }

  // Multi-scale NDT alignment with early stopping
  // Returns the aligned cloud and sets the final transformation in ndt_
  pcl::PointCloud<pcl::PointXYZ>::Ptr multiScaleAlign(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr& source,
      const Eigen::Matrix4f& initial_guess)
  {
    // Track that adaptive multi-scale was triggered for diagnostics
    adaptive_triggered_this_scan_ = true;
    multi_scale_levels_used_ = multi_scale_resolutions_.size();

    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned(new pcl::PointCloud<pcl::PointXYZ>);
    Eigen::Matrix4f guess = initial_guess;
    double prev_fitness = std::numeric_limits<double>::infinity();

    // Save original resolution to restore later
    float original_resolution = ndt_resolution_;

    // Set input source for NDT (target/map is already set in map_callback)
    ndt_->setInputSource(source);

    for (size_t i = 0; i < multi_scale_resolutions_.size(); i++) {
      // Set resolution for this scale
      ndt_->setResolution(multi_scale_resolutions_[i]);

      // Perform alignment
      ndt_->align(*aligned, guess);

      // Get current fitness score
      double current_fitness = ndt_->getFitnessScore();

      // Early stopping check
      if (i > 0 && std::isfinite(prev_fitness) && std::isfinite(current_fitness)) {
        double improve = (prev_fitness - current_fitness) / std::max(std::abs(prev_fitness), 1e-9);

        RCLCPP_INFO(this->get_logger(),
                    "  Multi-scale [%zu/%zu]: res=%.2fm, fitness=%.4f, improve=%.1f%%",
                    i + 1, multi_scale_resolutions_.size(), multi_scale_resolutions_[i],
                    current_fitness, improve * 100.0);

        if (improve < min_improve_ratio_) {
          RCLCPP_INFO(this->get_logger(),
                      "  Early stop at scale %zu (improve %.1f%% < %.1f%% threshold)",
                      i + 1, improve * 100.0, min_improve_ratio_ * 100.0);
          break;
        }
      } else if (i == 0) {
        RCLCPP_INFO(this->get_logger(),
                    "  Multi-scale [%zu/%zu]: res=%.2fm, fitness=%.4f (initial)",
                    i + 1, multi_scale_resolutions_.size(), multi_scale_resolutions_[i],
                    current_fitness);
      }

      // Update guess for next iteration
      guess = ndt_->getFinalTransformation();
      prev_fitness = current_fitness;
    }

    // Restore original resolution
    ndt_->setResolution(original_resolution);

    return aligned;
  }

  void scan_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // Check prerequisites
    if (!map_received_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Waiting for map...");
      return;
    }

    if (!initial_pose_received_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Waiting for initial pose...");
      return;
    }

    // CRITICAL: Verify TF is correct before processing ANY scan
    if (!tf_validated_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "TF not yet validated - waiting for correct base_link->velodyne transform...");
      return;
    }

    // Convert to PCL format
    pcl::PointCloud<pcl::PointXYZ>::Ptr scan_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *scan_cloud);

    // Filter by range
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (const auto& point : scan_cloud->points) {
      float range = std::sqrt(point.x * point.x + point.y * point.y + point.z * point.z);
      if (range >= min_scan_range_ && range <= max_scan_range_) {
        filtered_cloud->points.push_back(point);
      }
    }
    filtered_cloud->width = filtered_cloud->points.size();
    filtered_cloud->height = 1;
    filtered_cloud->is_dense = false;

    // Check minimum points
    if (static_cast<int>(filtered_cloud->size()) < min_points_threshold_) {
      RCLCPP_WARN(this->get_logger(), "Insufficient points in scan: %zu (min: %d)",
                  filtered_cloud->size(), min_points_threshold_);
      return;
    }

    // Set scan as NDT source
    ndt_->setInputSource(filtered_cloud);

    // Create initial guess - Use EKF velocity prediction if available, otherwise fallback
    Eigen::Matrix4f initial_guess;
    std::string guess_source;

    if (use_ekf_prediction_ && ekf_initialized_) {
      // Primary method: EKF velocity-based prediction
      // Uses previous NDT pose (map frame) + EKF velocities to predict motion
      initial_guess = predict_pose_from_ekf(msg->header.stamp);
      guess_source = "EKF-Velocity";
    } else {
      // Fallback method: previous pose + IMU yaw (current behavior)
      initial_guess = previous_pose_;

      if (imu_initialized_) {
        // Keep position from previous pose, but use IMU-predicted yaw
        float imu_yaw = static_cast<float>(current_imu_yaw_);
        Eigen::Matrix3f new_rot;
        new_rot << std::cos(imu_yaw), -std::sin(imu_yaw), 0,
                   std::sin(imu_yaw),  std::cos(imu_yaw), 0,
                   0, 0, 1;
        initial_guess.block<3, 3>(0, 0) = new_rot;
      }

      guess_source = use_ekf_prediction_ ? "Previous+IMU (EKF unavailable)" : "Previous+IMU";
    }

    // Debug: Extract yaw from initial guess
    Eigen::Matrix3f init_rot = initial_guess.block<3, 3>(0, 0);
    float init_yaw = std::atan2(init_rot(1, 0), init_rot(0, 0)) * 180.0 / M_PI;
    float imu_yaw_deg = imu_initialized_ ? current_imu_yaw_ * 180.0 / M_PI : init_yaw;

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "NDT Initial Guess [%s]: x=%.2f, y=%.2f, z=%.2f, yaw=%.1f° (IMU: %.1f°)",
        guess_source.c_str(),
        initial_guess(0, 3), initial_guess(1, 3), initial_guess(2, 3), init_yaw, imu_yaw_deg);

    // Decide whether to use adaptive multi-scale NDT
    bool use_multi_scale = false;
    if (enable_adaptive_resolution_) {
      auto aniso = computeVoxelCovAnisotropy(filtered_cloud, 10.0f);
      use_multi_scale = (aniso.median > anisotropy_threshold_);

      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "Adaptive NDT | Anisotropy: median=%.1f (threshold=%.1f) -> %s",
                           aniso.median, anisotropy_threshold_,
                           use_multi_scale ? "MULTI-SCALE" : "SINGLE-SCALE");
    }

    // Run alignment with IMU-aided initial guess
    auto start_time = std::chrono::high_resolution_clock::now();

    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (use_multi_scale) {
      aligned_cloud = multiScaleAlign(filtered_cloud, initial_guess);
    } else {
      ndt_->align(*aligned_cloud, initial_guess);
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    // Update statistics
    scan_count_++;

    // Check convergence
    if (!ndt_->hasConverged()) {
      convergence_failures_++;
      RCLCPP_WARN(this->get_logger(), "NDT failed to converge (score: %.3f) [%d/%d failures]",
                  ndt_->getFitnessScore(), convergence_failures_, scan_count_);
      return;
    }

    // Get result
    Eigen::Matrix4f current_pose = ndt_->getFinalTransformation();
    double fitness_score = ndt_->getFitnessScore();
    int final_iterations = ndt_->getFinalNumIteration();

    // Extract position and yaw from result
    Eigen::Vector3f result_pos = current_pose.block<3, 1>(0, 3);
    Eigen::Matrix3f result_rot = current_pose.block<3, 3>(0, 0);
    float result_yaw_rad = std::atan2(result_rot(1, 0), result_rot(0, 0));
    float result_yaw = result_yaw_rad * 180.0 / M_PI;

    // Extract previous position and yaw for validation
    Eigen::Vector3f prev_pos = previous_pose_.block<3, 1>(0, 3);
    Eigen::Matrix3f prev_rot = previous_pose_.block<3, 3>(0, 0);
    float prev_yaw_rad = std::atan2(prev_rot(1, 0), prev_rot(0, 0));

    // Compute jumps for validation
    double pos_jump = (result_pos - prev_pos).norm();
    double yaw_jump = std::abs(angle_diff(result_yaw_rad, prev_yaw_rad));

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "NDT Result: x=%.2f, y=%.2f, z=%.2f, yaw=%.1f°, score=%.3f, iter=%d, pos_jump=%.2fm, yaw_jump=%.1f°",
        current_pose(0, 3), current_pose(1, 3), current_pose(2, 3),
        result_yaw, fitness_score, final_iterations, pos_jump, yaw_jump * 180.0 / M_PI);

    // Update fitness score statistics
    fitness_score_sum_ += fitness_score;
    fitness_score_min_ = std::min(fitness_score_min_, fitness_score);
    fitness_score_max_ = std::max(fitness_score_max_, fitness_score);

    // Quality gating: Check fitness score threshold
    if (fitness_score > fitness_score_threshold_) {
      fitness_rejections_++;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                  "NDT converged but fitness score too high: %.3f > %.3f (REJECTED) [%d/%d rejected]",
                  fitness_score, fitness_score_threshold_, fitness_rejections_, scan_count_);
      return;
    }

    // Result validation: Check for implausible jumps
    bool valid_result = true;
    std::string reject_reason = "";

    if (pos_jump > max_position_jump_) {
      valid_result = false;
      reject_reason = "position jump " + std::to_string(pos_jump) + "m > " + std::to_string(max_position_jump_) + "m";
    }
    if (yaw_jump > max_yaw_jump_) {
      valid_result = false;
      if (!reject_reason.empty()) reject_reason += ", ";
      reject_reason += "yaw jump " + std::to_string(yaw_jump * 180.0 / M_PI) + "° > " + std::to_string(max_yaw_jump_ * 180.0 / M_PI) + "°";
    }

    if (!valid_result) {
      validation_rejections_++;
      RCLCPP_WARN(this->get_logger(),
                  "NDT result rejected (implausible): %s [%d/%d validation rejections]",
                  reject_reason.c_str(), validation_rejections_, scan_count_);

      // Use IMU-predicted pose instead of rejected NDT result
      if (imu_initialized_) {
        // Keep previous position, update only with IMU yaw
        float imu_yaw = static_cast<float>(current_imu_yaw_);
        Eigen::Matrix3f imu_rot;
        imu_rot << std::cos(imu_yaw), -std::sin(imu_yaw), 0,
                   std::sin(imu_yaw),  std::cos(imu_yaw), 0,
                   0, 0, 1;
        current_pose = previous_pose_;
        current_pose.block<3, 3>(0, 0) = imu_rot;
        RCLCPP_INFO(this->get_logger(), "Using IMU-predicted yaw: %.1f° instead", imu_yaw * 180.0 / M_PI);
      }
      // Don't return - still publish the fallback pose but with higher covariance
    }

    // Match accepted
    accepted_matches_++;
    RCLCPP_DEBUG(this->get_logger(),
                 "NDT match accepted: score=%.3f < threshold=%.3f",
                 fitness_score, fitness_score_threshold_);

    // Update previous pose for next iteration
    previous_pose_ = current_pose;

    // Using identity transform: T_map_base = T_map_sensor
    // (sensor frame = base_link frame for this configuration)
    Eigen::Matrix4f base_pose = current_pose;

    // Extract position and orientation from base_link pose
    Eigen::Vector3f position = base_pose.block<3, 1>(0, 3);
    Eigen::Matrix3f rotation = base_pose.block<3, 3>(0, 0);
    Eigen::Quaternionf quaternion(rotation);

    // Publish pose
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = msg->header.stamp;
    pose_msg.header.frame_id = map_frame_;
    pose_msg.pose.position.x = position.x();
    pose_msg.pose.position.y = position.y();
    pose_msg.pose.position.z = position.z();
    pose_msg.pose.orientation.w = quaternion.w();
    pose_msg.pose.orientation.x = quaternion.x();
    pose_msg.pose.orientation.y = quaternion.y();
    pose_msg.pose.orientation.z = quaternion.z();
    pose_pub_->publish(pose_msg);

    // Publish pose with covariance
    geometry_msgs::msg::PoseWithCovarianceStamped pose_cov_msg;
    pose_cov_msg.header = pose_msg.header;
    pose_cov_msg.pose.pose = pose_msg.pose;

    // Estimate covariance from fitness score
    // Lower score = better alignment = lower uncertainty
    double position_variance = fitness_score * position_covariance_scale_;
    double orientation_variance = fitness_score * orientation_covariance_scale_ * 0.1;

    // Fitness-based covariance scaling: inflate covariance for poor alignments
    // This makes EKF trust IMU more when NDT alignment is poor
    double cov_multiplier = 1.0;
    if (fitness_score > 0.3) {
      // Scale up covariance for fitness scores above 0.3
      cov_multiplier = 1.0 + (fitness_score - 0.3) * 10.0;
      cov_multiplier = std::min(cov_multiplier, 100.0);  // Cap at 100x
    }

    // If result was rejected/invalid, use much higher covariance
    if (!valid_result) {
      cov_multiplier = 100.0;  // Very high uncertainty for fallback pose
    }

    for (int i = 0; i < 36; i++) {
      pose_cov_msg.pose.covariance[i] = 0.0;
    }
    pose_cov_msg.pose.covariance[0] = position_variance * cov_multiplier;   // x
    pose_cov_msg.pose.covariance[7] = position_variance * cov_multiplier;   // y
    pose_cov_msg.pose.covariance[14] = position_variance * cov_multiplier;  // z
    pose_cov_msg.pose.covariance[21] = orientation_variance * cov_multiplier;  // roll
    pose_cov_msg.pose.covariance[28] = orientation_variance * cov_multiplier;  // pitch
    pose_cov_msg.pose.covariance[35] = orientation_variance * cov_multiplier;  // yaw

    pose_with_cov_pub_->publish(pose_cov_msg);

    // Update and publish path visualization
    geometry_msgs::msg::PoseStamped path_pose;
    path_pose.header = pose_cov_msg.header;
    path_pose.pose = pose_cov_msg.pose.pose;
    ndt_path_.header.stamp = msg->header.stamp;
    ndt_path_.poses.push_back(path_pose);

    path_pub_->publish(ndt_path_);

    // Publish TF
    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = msg->header.stamp;
      transform.header.frame_id = map_frame_;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = position.x();
      transform.transform.translation.y = position.y();
      transform.transform.translation.z = position.z();
      transform.transform.rotation.w = quaternion.w();
      transform.transform.rotation.x = quaternion.x();
      transform.transform.rotation.y = quaternion.y();
      transform.transform.rotation.z = quaternion.z();
      tf_broadcaster_->sendTransform(transform);
    }

    RCLCPP_INFO(this->get_logger(),
                "NDT aligned | Points: %zu | Iterations: %d | Score: %.3f | Time: %ld ms | Pos: (%.2f, %.2f, %.2f)",
                filtered_cloud->size(), final_iterations, fitness_score, duration.count(),
                position.x(), position.y(), position.z());

    // Publish diagnostics in JSON format
    std::ostringstream diag_json;
    diag_json << "{"
              << "\"timestamp\":" << std::fixed << std::setprecision(6) << this->now().seconds() << ","
              << "\"fitness_score\":" << std::setprecision(4) << fitness_score << ","
              << "\"iterations\":" << final_iterations << ","
              << "\"processing_time_ms\":" << std::setprecision(2) << duration.count() << ","
              << "\"adaptive_triggered\":" << (adaptive_triggered_this_scan_ ? "true" : "false") << ","
              << "\"multi_scale_levels\":" << multi_scale_levels_used_ << ","
              << "\"scan_points\":" << filtered_cloud->size()
              << "}";

    std_msgs::msg::String diag_msg;
    diag_msg.data = diag_json.str();
    diagnostics_pub_->publish(diag_msg);

    // Reset diagnostic flags for next scan
    adaptive_triggered_this_scan_ = false;
    multi_scale_levels_used_ = 0;
  }

  // NDT algorithm
  std::shared_ptr<pclomp::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ>> ndt_;

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_with_cov_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Path for visualization
  nav_msgs::msg::Path ndt_path_;

  // State
  bool map_received_;
  bool initial_pose_received_;
  bool tf_validated_;  // TF must be validated before processing
  Eigen::Matrix4f previous_pose_;

  // IMU state for yaw prediction
  rclcpp::Time last_imu_time_;
  double current_imu_yaw_;  // Integrated yaw from IMU
  bool imu_initialized_;
  double initial_imu_yaw_;  // IMU yaw at start (to compute delta)
  double initial_pose_yaw_; // Initial pose yaw (from GT)

  // EKF prediction state (bidirectional feedback - single-EKF)
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_odom_sub_;
  nav_msgs::msg::Odometry::SharedPtr latest_ekf_odom_;
  rclcpp::Time last_ekf_time_;
  geometry_msgs::msg::Pose ekf_pose_;
  geometry_msgs::msg::Twist ekf_twist_;
  bool ekf_initialized_;

  // EKF prediction parameters
  bool use_ekf_prediction_;
  std::string ekf_topic_;
  double ekf_timeout_;
  double max_prediction_dt_;
  bool use_ekf_yaw_;
  bool enable_ekf_diagnostics_;

  // Parameters
  double ndt_resolution_;
  int ndt_max_iterations_;
  double ndt_transformation_epsilon_;
  double ndt_step_size_;
  int ndt_num_threads_;
  std::string neighbor_search_method_;
  bool publish_tf_;
  std::string base_frame_;
  std::string map_frame_;
  double min_scan_range_;
  double max_scan_range_;
  int min_points_threshold_;
  double position_covariance_scale_;
  double orientation_covariance_scale_;
  double fitness_score_threshold_;
  double imu_yaw_offset_;
  double max_position_jump_;
  double max_yaw_jump_;
  std::string scan_topic_;
  std::string imu_topic_;

  // Adaptive NDT parameters
  bool enable_adaptive_resolution_;
  double anisotropy_threshold_;
  std::vector<double> multi_scale_resolutions_;
  double min_improve_ratio_;

  // Quality statistics
  int scan_count_ = 0;
  int convergence_failures_ = 0;
  int fitness_rejections_ = 0;
  int validation_rejections_ = 0;
  int accepted_matches_ = 0;
  double fitness_score_sum_ = 0.0;
  double fitness_score_min_ = std::numeric_limits<double>::max();
  double fitness_score_max_ = 0.0;

  // Diagnostic tracking for adaptive NDT
  bool adaptive_triggered_this_scan_ = false;
  int multi_scale_levels_used_ = 0;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<NdtOmpNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
