#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <cmath>

class LocalizationMonitor : public rclcpp::Node
{
public:
  LocalizationMonitor() : Node("localization_monitor")
  {
    // Declare parameters
    this->declare_parameter("ndt_pose_topic", "/ndt_pose_with_covariance");
    this->declare_parameter("ekf_odom_topic", "/odometry/local");
    this->declare_parameter("ekf_map_topic", "/odometry/global");
    this->declare_parameter("covariance_threshold", 1.0);  // m^2
    this->declare_parameter("publish_rate", 1.0);  // Hz

    // Get parameters
    ndt_pose_topic_ = this->get_parameter("ndt_pose_topic").as_string();
    ekf_odom_topic_ = this->get_parameter("ekf_odom_topic").as_string();
    ekf_map_topic_ = this->get_parameter("ekf_map_topic").as_string();
    covariance_threshold_ = this->get_parameter("covariance_threshold").as_double();
    double publish_rate = this->get_parameter("publish_rate").as_double();

    // Create subscribers
    ndt_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      ndt_pose_topic_, 10,
      std::bind(&LocalizationMonitor::ndt_callback, this, std::placeholders::_1));

    ekf_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      ekf_odom_topic_, 10,
      std::bind(&LocalizationMonitor::ekf_odom_callback, this, std::placeholders::_1));

    ekf_map_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      ekf_map_topic_, 10,
      std::bind(&LocalizationMonitor::ekf_map_callback, this, std::placeholders::_1));

    // Create publisher for status messages
    status_pub_ = this->create_publisher<std_msgs::msg::String>("/localization/status", 10);

    // Create timer for periodic status publishing
    auto period = std::chrono::duration<double>(1.0 / publish_rate);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&LocalizationMonitor::publish_status, this));

    RCLCPP_INFO(this->get_logger(), "Localization monitor initialized");
    RCLCPP_INFO(this->get_logger(), "  Monitoring NDT: %s", ndt_pose_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Monitoring EKF-Odom: %s", ekf_odom_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Monitoring EKF-Map: %s", ekf_map_topic_.c_str());
  }

private:
  void ndt_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    ndt_last_time_ = this->now();
    ndt_received_ = true;

    // Check covariance (position uncertainty)
    double cov_x = msg->pose.covariance[0];
    double cov_y = msg->pose.covariance[7];
    double cov_z = msg->pose.covariance[14];
    double position_uncertainty = std::sqrt(cov_x + cov_y + cov_z);

    ndt_uncertainty_ = position_uncertainty;

    if (position_uncertainty > covariance_threshold_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "NDT pose uncertainty high: %.3f m", position_uncertainty);
    }
  }

  void ekf_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    ekf_odom_last_time_ = this->now();
    ekf_odom_received_ = true;
  }

  void ekf_map_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    ekf_map_last_time_ = this->now();
    ekf_map_received_ = true;
  }

  void publish_status()
  {
    auto now = this->now();
    std_msgs::msg::String status_msg;
    std::stringstream ss;

    ss << "Localization System Status:\n";

    // Check NDT
    if (ndt_received_) {
      auto ndt_age = (now - ndt_last_time_).seconds();
      ss << "  NDT: ACTIVE (age: " << ndt_age << "s, uncertainty: "
         << ndt_uncertainty_ << "m)\n";
      if (ndt_age > 1.0) {
        ss << "    WARNING: NDT data is stale\n";
      }
    } else {
      ss << "  NDT: NO DATA\n";
    }

    // Check EKF-Odom
    if (ekf_odom_received_) {
      auto ekf_odom_age = (now - ekf_odom_last_time_).seconds();
      ss << "  EKF-Odom: ACTIVE (age: " << ekf_odom_age << "s)\n";
    } else {
      ss << "  EKF-Odom: NO DATA\n";
    }

    // Check EKF-Map
    if (ekf_map_received_) {
      auto ekf_map_age = (now - ekf_map_last_time_).seconds();
      ss << "  EKF-Map: ACTIVE (age: " << ekf_map_age << "s)\n";
    } else {
      ss << "  EKF-Map: NO DATA\n";
    }

    // Overall status
    if (ndt_received_ && ekf_odom_received_ && ekf_map_received_) {
      ss << "Overall: HEALTHY\n";
    } else {
      ss << "Overall: DEGRADED\n";
    }

    status_msg.data = ss.str();
    status_pub_->publish(status_msg);
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr ndt_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_map_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string ndt_pose_topic_;
  std::string ekf_odom_topic_;
  std::string ekf_map_topic_;
  double covariance_threshold_;

  bool ndt_received_ = false;
  bool ekf_odom_received_ = false;
  bool ekf_map_received_ = false;

  rclcpp::Time ndt_last_time_;
  rclcpp::Time ekf_odom_last_time_;
  rclcpp::Time ekf_map_last_time_;

  double ndt_uncertainty_ = 0.0;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LocalizationMonitor>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
