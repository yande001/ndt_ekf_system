#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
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
      "/velodyne_points", rclcpp::SensorDataQoS(),
      std::bind(&NdtOmpNode::scan_callback, this, std::placeholders::_1));

    initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/ekf_pose_with_covariance", rclcpp::QoS(1),
      std::bind(&NdtOmpNode::initial_pose_callback, this, std::placeholders::_1));

    // Create publishers
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/ndt_pose", 10);
    pose_with_cov_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/ndt_pose_with_covariance", 10);

    // Create TF broadcaster and listener
    if (publish_tf_) {
      tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    }
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Initialize state
    map_received_ = false;
    initial_pose_received_ = false;
    previous_pose_ = Eigen::Matrix4f::Identity();

    RCLCPP_INFO(this->get_logger(), "NDT OMP node initialized");
    RCLCPP_INFO(this->get_logger(), "  Resolution: %.2f m", ndt_resolution_);
    RCLCPP_INFO(this->get_logger(), "  Max iterations: %d", ndt_max_iterations_);
    RCLCPP_INFO(this->get_logger(), "  Threads: %d", ndt_num_threads_);
    RCLCPP_INFO(this->get_logger(), "  Method: %s", neighbor_search_method_.c_str());
  }

private:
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

    RCLCPP_INFO(this->get_logger(), "Received initial pose (base_link frame)");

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

    // Transform to sensor frame for NDT initial guess
    // NDT aligns scans (in sensor frame) to map, so initial guess must be T_map_sensor
    // T_map_sensor = T_map_base * T_base_sensor
    try {
      // Use static transform (doesn't depend on time)
      geometry_msgs::msg::TransformStamped tf_base_to_sensor =
        tf_buffer_->lookupTransform(base_frame_, "velodyne", rclcpp::Time(0));

      // Convert TF to Eigen matrix
      Eigen::Matrix4f T_base_sensor = Eigen::Matrix4f::Identity();
      T_base_sensor(0, 3) = tf_base_to_sensor.transform.translation.x;
      T_base_sensor(1, 3) = tf_base_to_sensor.transform.translation.y;
      T_base_sensor(2, 3) = tf_base_to_sensor.transform.translation.z;

      Eigen::Quaternionf q_base_sensor(
        tf_base_to_sensor.transform.rotation.w,
        tf_base_to_sensor.transform.rotation.x,
        tf_base_to_sensor.transform.rotation.y,
        tf_base_to_sensor.transform.rotation.z
      );
      T_base_sensor.block<3, 3>(0, 0) = q_base_sensor.toRotationMatrix();

      // Debug: Log the TF transform details
      RCLCPP_INFO(this->get_logger(), "Initial pose TF transform:");
      RCLCPP_INFO(this->get_logger(), "  Translation: (%.3f, %.3f, %.3f)",
                  T_base_sensor(0,3), T_base_sensor(1,3), T_base_sensor(2,3));
      RCLCPP_INFO(this->get_logger(), "  Rotation matrix:\n    [%.3f %.3f %.3f]\n    [%.3f %.3f %.3f]\n    [%.3f %.3f %.3f]",
                  T_base_sensor(0,0), T_base_sensor(0,1), T_base_sensor(0,2),
                  T_base_sensor(1,0), T_base_sensor(1,1), T_base_sensor(1,2),
                  T_base_sensor(2,0), T_base_sensor(2,1), T_base_sensor(2,2));

      // Compute T_map_sensor = T_map_base * T_base_sensor
      previous_pose_ = T_map_base * T_base_sensor;

      RCLCPP_INFO(this->get_logger(), "Initial pose transformed to sensor frame for NDT");
      RCLCPP_INFO(this->get_logger(), "  base_link: x=%.2f, y=%.2f, z=%.2f",
                  msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
      RCLCPP_INFO(this->get_logger(), "  sensor:    x=%.2f, y=%.2f, z=%.2f",
                  previous_pose_(0, 3), previous_pose_(1, 3), previous_pose_(2, 3));

    } catch (tf2::TransformException &ex) {
      RCLCPP_WARN(this->get_logger(), "Failed to transform initial pose to sensor frame: %s", ex.what());
      RCLCPP_WARN(this->get_logger(), "Using initial pose as-is (may cause alignment errors)");
      previous_pose_ = T_map_base;
    }

    initial_pose_received_ = true;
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

    // Run alignment
    auto start_time = std::chrono::high_resolution_clock::now();

    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    ndt_->align(*aligned_cloud, previous_pose_);

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    // Check convergence
    if (!ndt_->hasConverged()) {
      RCLCPP_WARN(this->get_logger(), "NDT failed to converge (score: %.3f)",
                  ndt_->getFitnessScore());
      return;
    }

    // Get result
    Eigen::Matrix4f current_pose = ndt_->getFinalTransformation();
    double fitness_score = ndt_->getFitnessScore();
    int final_iterations = ndt_->getFinalNumIteration();

    // Update previous pose for next iteration
    previous_pose_ = current_pose;

    // Transform from sensor frame to base_link frame
    // current_pose is T_map_sensor, we need T_map_base
    Eigen::Matrix4f base_pose = current_pose;

    // Check if scan is in a different frame than base_link
    std::string scan_frame = msg->header.frame_id;
    if (scan_frame != base_frame_ && scan_frame != "") {
      try {
        // Look up static transform from base_link to sensor frame
        geometry_msgs::msg::TransformStamped tf_base_to_sensor =
          tf_buffer_->lookupTransform(base_frame_, scan_frame, rclcpp::Time(0));

        // Convert to Eigen matrix
        Eigen::Matrix4f T_base_sensor = Eigen::Matrix4f::Identity();
        T_base_sensor(0, 3) = tf_base_to_sensor.transform.translation.x;
        T_base_sensor(1, 3) = tf_base_to_sensor.transform.translation.y;
        T_base_sensor(2, 3) = tf_base_to_sensor.transform.translation.z;

        Eigen::Quaternionf q_base_sensor(
          tf_base_to_sensor.transform.rotation.w,
          tf_base_to_sensor.transform.rotation.x,
          tf_base_to_sensor.transform.rotation.y,
          tf_base_to_sensor.transform.rotation.z
        );
        T_base_sensor.block<3, 3>(0, 0) = q_base_sensor.toRotationMatrix();

        // Verify this is identity rotation with (0,0,1.8) translation
        bool is_identity_rotation =
            std::abs(T_base_sensor(0,0) - 1.0) < 0.001 &&
            std::abs(T_base_sensor(1,1) - 1.0) < 0.001 &&
            std::abs(T_base_sensor(2,2) - 1.0) < 0.001 &&
            std::abs(T_base_sensor(0,1)) < 0.001 &&
            std::abs(T_base_sensor(0,2)) < 0.001 &&
            std::abs(T_base_sensor(1,0)) < 0.001 &&
            std::abs(T_base_sensor(1,2)) < 0.001 &&
            std::abs(T_base_sensor(2,0)) < 0.001 &&
            std::abs(T_base_sensor(2,1)) < 0.001;

        if (!is_identity_rotation) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "UNEXPECTED ROTATION in base_link→velodyne transform!");
            RCLCPP_ERROR(this->get_logger(), "Rotation matrix:\n[%.3f %.3f %.3f]\n[%.3f %.3f %.3f]\n[%.3f %.3f %.3f]",
                T_base_sensor(0,0), T_base_sensor(0,1), T_base_sensor(0,2),
                T_base_sensor(1,0), T_base_sensor(1,1), T_base_sensor(1,2),
                T_base_sensor(2,0), T_base_sensor(2,1), T_base_sensor(2,2));
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "TF transform: trans=(%.3f,%.3f,%.3f), rotation=%s",
            T_base_sensor(0,3), T_base_sensor(1,3), T_base_sensor(2,3),
            is_identity_rotation ? "IDENTITY" : "NON-IDENTITY!");

        // Compute T_map_base = T_map_sensor * T_sensor_base
        // T_sensor_base = inv(T_base_sensor)
        Eigen::Matrix4f T_sensor_base = T_base_sensor.inverse();
        base_pose = current_pose * T_sensor_base;

        // Enhanced debug output with delta verification
        float delta_x = base_pose(0, 3) - current_pose(0, 3);
        float delta_y = base_pose(1, 3) - current_pose(1, 3);
        float delta_z = base_pose(2, 3) - current_pose(2, 3);
        bool xy_unchanged = (std::abs(delta_x) < 0.01 && std::abs(delta_y) < 0.01);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "NDT Result Transformation:\n"
            "  Sensor (map frame):     (%.2f, %.2f, %.2f)\n"
            "  Base (map frame):       (%.2f, %.2f, %.2f)\n"
            "  Delta:                  (%.2f, %.2f, %.2f)\n"
            "  Expected Z delta:       -1.80m\n"
            "  Actual Z delta:         %.2fm\n"
            "  X,Y should be unchanged: %s",
            current_pose(0, 3), current_pose(1, 3), current_pose(2, 3),
            base_pose(0, 3), base_pose(1, 3), base_pose(2, 3),
            delta_x, delta_y, delta_z,
            delta_z,
            xy_unchanged ? "YES" : "NO - BUG!");

      } catch (tf2::TransformException &ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Could not transform from %s to %s: %s",
                             scan_frame.c_str(), base_frame_.c_str(), ex.what());
        // Fall back to using current_pose as-is
      }
    }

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

    for (int i = 0; i < 36; i++) {
      pose_cov_msg.pose.covariance[i] = 0.0;
    }
    pose_cov_msg.pose.covariance[0] = position_variance;   // x
    pose_cov_msg.pose.covariance[7] = position_variance;   // y
    pose_cov_msg.pose.covariance[14] = position_variance;  // z
    pose_cov_msg.pose.covariance[21] = orientation_variance;  // roll
    pose_cov_msg.pose.covariance[28] = orientation_variance;  // pitch
    pose_cov_msg.pose.covariance[35] = orientation_variance;  // yaw

    pose_with_cov_pub_->publish(pose_cov_msg);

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
  }

  // NDT algorithm
  std::shared_ptr<pclomp::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ>> ndt_;

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_with_cov_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // State
  bool map_received_;
  bool initial_pose_received_;
  Eigen::Matrix4f previous_pose_;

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
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<NdtOmpNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
