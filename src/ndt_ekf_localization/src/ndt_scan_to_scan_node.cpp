/**
 * NDT Scan-to-Scan Matching Node
 *
 * Performs consecutive LiDAR scan matching using PCL's NDT algorithm.
 * Provides odometry-style pose estimation without requiring a pre-built map.
 *
 * Features:
 *   - Uses PCL NDT (not Autoware, for comparison)
 *   - Matches current scan to previous scan
 *   - Accumulates transformations (drift-prone)
 *   - Publishes odometry and pose with covariance
 *
 * Subscribed Topics:
 *   - /velodyne_points (sensor_msgs/PointCloud2): Input LiDAR scans
 *
 * Published Topics:
 *   - /ndt_odom (nav_msgs/Odometry): Odometry from scan matching
 *   - /ndt_scan_pose (geometry_msgs/PoseWithCovarianceStamped): Pose for EKF
 *
 * Parameters:
 *   - ndt_resolution: Voxel grid resolution (default: 2.0m)
 *   - max_iterations: Maximum NDT iterations (default: 30)
 *   - trans_epsilon: Convergence threshold (default: 0.01m)
 *   - step_size: Newton's method step size (default: 0.1)
 *   - voxel_leaf_size: Downsampling voxel size (default: 0.5m)
 *   - min_scan_range: Minimum point range filter (default: 1.0m)
 *   - max_scan_range: Maximum point range filter (default: 100.0m)
 *
 * Author: NDT-EKF Localization System
 * Date: 2025-12-13
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/registration/ndt.h>

#include <Eigen/Dense>
#include <chrono>

using namespace std::chrono_literals;

class NDTScanToScanNode : public rclcpp::Node
{
public:
    NDTScanToScanNode() : Node("ndt_scan_to_scan")
    {
        // Declare parameters
        this->declare_parameter("ndt_resolution", 2.0);
        this->declare_parameter("max_iterations", 30);
        this->declare_parameter("trans_epsilon", 0.01);
        this->declare_parameter("step_size", 0.1);
        this->declare_parameter("voxel_leaf_size", 0.5);
        this->declare_parameter("min_scan_range", 1.0);
        this->declare_parameter("max_scan_range", 100.0);
        this->declare_parameter("base_frame", "base_link");
        this->declare_parameter("odom_frame", "odom");

        // Get parameters
        ndt_resolution_ = this->get_parameter("ndt_resolution").as_double();
        max_iterations_ = this->get_parameter("max_iterations").as_int();
        trans_epsilon_ = this->get_parameter("trans_epsilon").as_double();
        step_size_ = this->get_parameter("step_size").as_double();
        voxel_leaf_size_ = this->get_parameter("voxel_leaf_size").as_double();
        min_scan_range_ = this->get_parameter("min_scan_range").as_double();
        max_scan_range_ = this->get_parameter("max_scan_range").as_double();
        base_frame_ = this->get_parameter("base_frame").as_string();
        odom_frame_ = this->get_parameter("odom_frame").as_string();

        // Initialize NDT
        ndt_.setTransformationEpsilon(trans_epsilon_);
        ndt_.setStepSize(step_size_);
        ndt_.setResolution(ndt_resolution_);
        ndt_.setMaximumIterations(max_iterations_);

        // Subscribers
        scan_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/velodyne_points", 10,
            std::bind(&NDTScanToScanNode::scanCallback, this, std::placeholders::_1));

        // Publishers
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/ndt_odom", 10);
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/ndt_scan_pose", 10);

        // TF broadcaster
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        // Initialize state
        first_scan_ = true;
        accumulated_transform_ = Eigen::Matrix4f::Identity();

        RCLCPP_INFO(this->get_logger(), "NDT Scan-to-Scan Node initialized");
        RCLCPP_INFO(this->get_logger(), "  Resolution: %.2f m", ndt_resolution_);
        RCLCPP_INFO(this->get_logger(), "  Max iterations: %d", max_iterations_);
        RCLCPP_INFO(this->get_logger(), "  Voxel leaf size: %.2f m", voxel_leaf_size_);
    }

private:
    void scanCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        auto start_time = std::chrono::high_resolution_clock::now();

        // Convert ROS2 message to PCL point cloud
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_raw(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *cloud_raw);

        // Preprocess: range filter + voxel downsampling
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filtered = preprocessCloud(cloud_raw);

        if (cloud_filtered->points.size() < 100) {
            RCLCPP_WARN(this->get_logger(), "Too few points after filtering: %zu",
                       cloud_filtered->points.size());
            return;
        }

        // First scan: initialize
        if (first_scan_) {
            prev_cloud_ = cloud_filtered;
            prev_stamp_ = msg->header.stamp;
            first_scan_ = false;
            RCLCPP_INFO(this->get_logger(), "First scan received (%zu points)",
                       cloud_filtered->points.size());
            return;
        }

        // Perform NDT scan matching
        ndt_.setInputSource(cloud_filtered);
        ndt_.setInputTarget(prev_cloud_);

        // Initial guess (identity, assuming small motion between scans)
        Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();

        // Align
        pcl::PointCloud<pcl::PointXYZI>::Ptr aligned_cloud(new pcl::PointCloud<pcl::PointXYZI>);
        ndt_.align(*aligned_cloud, guess);

        // Check convergence
        if (!ndt_.hasConverged()) {
            RCLCPP_WARN(this->get_logger(), "NDT did not converge! Score: %.3f",
                       ndt_.getFitnessScore());
            // Still use result, but with high uncertainty
        }

        // Get transformation
        Eigen::Matrix4f transformation = ndt_.getFinalTransformation();

        // Accumulate transformation
        accumulated_transform_ = accumulated_transform_ * transformation;

        // Extract position and orientation
        Eigen::Vector3f position(accumulated_transform_(0, 3),
                                accumulated_transform_(1, 3),
                                accumulated_transform_(2, 3));

        Eigen::Matrix3f rotation = accumulated_transform_.block<3, 3>(0, 0);
        Eigen::Quaternionf quaternion(rotation);

        // Publish odometry
        publishOdometry(msg->header.stamp, position, quaternion);

        // Publish pose with covariance
        publishPose(msg->header.stamp, position, quaternion, ndt_.getFitnessScore());

        // Publish TF
        publishTransform(msg->header.stamp, position, quaternion);

        // Update previous scan
        prev_cloud_ = cloud_filtered;
        prev_stamp_ = msg->header.stamp;

        // Performance metrics
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time);

        if (scan_count_ % 10 == 0) {
            RCLCPP_INFO(this->get_logger(),
                       "Scan %d | Points: %zu | Score: %.3f | Time: %ld ms | Pos: (%.2f, %.2f, %.2f)",
                       scan_count_, cloud_filtered->points.size(), ndt_.getFitnessScore(),
                       duration.count(), position.x(), position.y(), position.z());
        }

        scan_count_++;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr preprocessCloud(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_in)
    {
        // Range filter
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZI>);

        for (const auto& point : cloud_in->points) {
            float range = std::sqrt(point.x * point.x + point.y * point.y + point.z * point.z);
            if (range >= min_scan_range_ && range <= max_scan_range_) {
                cloud_filtered->points.push_back(point);
            }
        }

        cloud_filtered->width = cloud_filtered->points.size();
        cloud_filtered->height = 1;
        cloud_filtered->is_dense = false;

        // Voxel downsampling
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_downsampled(
            new pcl::PointCloud<pcl::PointXYZI>);

        pcl::VoxelGrid<pcl::PointXYZI> voxel_filter;
        voxel_filter.setInputCloud(cloud_filtered);
        voxel_filter.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
        voxel_filter.filter(*cloud_downsampled);

        return cloud_downsampled;
    }

    void publishOdometry(const builtin_interfaces::msg::Time& stamp,
                        const Eigen::Vector3f& position,
                        const Eigen::Quaternionf& quaternion)
    {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = odom_frame_;
        odom.child_frame_id = base_frame_;

        odom.pose.pose.position.x = position.x();
        odom.pose.pose.position.y = position.y();
        odom.pose.pose.position.z = position.z();

        odom.pose.pose.orientation.x = quaternion.x();
        odom.pose.pose.orientation.y = quaternion.y();
        odom.pose.pose.orientation.z = quaternion.z();
        odom.pose.pose.orientation.w = quaternion.w();

        // Covariance (growing over time due to drift)
        double drift_factor = 1.0 + scan_count_ * 0.001;  // 0.1% per scan
        std::array<double, 36> covariance = {
            0.01 * drift_factor, 0, 0, 0, 0, 0,
            0, 0.01 * drift_factor, 0, 0, 0, 0,
            0, 0, 0.01 * drift_factor, 0, 0, 0,
            0, 0, 0, 0.001, 0, 0,
            0, 0, 0, 0, 0.001, 0,
            0, 0, 0, 0, 0, 0.01 * drift_factor
        };
        odom.pose.covariance = covariance;

        odom_pub_->publish(odom);
    }

    void publishPose(const builtin_interfaces::msg::Time& stamp,
                     const Eigen::Vector3f& position,
                     const Eigen::Quaternionf& quaternion,
                     double fitness_score)
    {
        geometry_msgs::msg::PoseWithCovarianceStamped pose;
        pose.header.stamp = stamp;
        pose.header.frame_id = odom_frame_;

        pose.pose.pose.position.x = position.x();
        pose.pose.pose.position.y = position.y();
        pose.pose.pose.position.z = position.z();

        pose.pose.pose.orientation.x = quaternion.x();
        pose.pose.pose.orientation.y = quaternion.y();
        pose.pose.pose.orientation.z = quaternion.z();
        pose.pose.pose.orientation.w = quaternion.w();

        // Covariance based on fitness score and drift
        double uncertainty = std::max(0.01, fitness_score * 0.1);
        double drift_factor = 1.0 + scan_count_ * 0.001;

        std::array<double, 36> covariance = {
            uncertainty * drift_factor, 0, 0, 0, 0, 0,
            0, uncertainty * drift_factor, 0, 0, 0, 0,
            0, 0, uncertainty * drift_factor, 0, 0, 0,
            0, 0, 0, 0.001, 0, 0,
            0, 0, 0, 0, 0.001, 0,
            0, 0, 0, 0, 0, uncertainty * drift_factor
        };
        pose.pose.covariance = covariance;

        pose_pub_->publish(pose);
    }

    void publishTransform(const builtin_interfaces::msg::Time& stamp,
                         const Eigen::Vector3f& position,
                         const Eigen::Quaternionf& quaternion)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = odom_frame_;
        transform.child_frame_id = base_frame_ + "_ndt_scan";

        transform.transform.translation.x = position.x();
        transform.transform.translation.y = position.y();
        transform.transform.translation.z = position.z();

        transform.transform.rotation.x = quaternion.x();
        transform.transform.rotation.y = quaternion.y();
        transform.transform.rotation.z = quaternion.z();
        transform.transform.rotation.w = quaternion.w();

        tf_broadcaster_->sendTransform(transform);
    }

    // ROS2 subscribers and publishers
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // PCL NDT
    pcl::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI> ndt_;

    // Parameters
    double ndt_resolution_;
    int max_iterations_;
    double trans_epsilon_;
    double step_size_;
    double voxel_leaf_size_;
    double min_scan_range_;
    double max_scan_range_;
    std::string base_frame_;
    std::string odom_frame_;

    // State
    bool first_scan_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr prev_cloud_;
    builtin_interfaces::msg::Time prev_stamp_;
    Eigen::Matrix4f accumulated_transform_;
    int scan_count_ = 0;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NDTScanToScanNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
