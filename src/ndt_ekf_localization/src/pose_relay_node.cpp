#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

class PoseRelayNode : public rclcpp::Node
{
public:
  PoseRelayNode() : Node("pose_relay_node")
  {
    // Declare parameters
    this->declare_parameter("input_topic", "/ndt_pose");
    this->declare_parameter("output_topic", "/ndt_pose_relay");
    this->declare_parameter("target_frame", "");

    // Get parameters
    input_topic_ = this->get_parameter("input_topic").as_string();
    output_topic_ = this->get_parameter("output_topic").as_string();
    target_frame_ = this->get_parameter("target_frame").as_string();

    // Create subscriber and publisher
    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      input_topic_, 10,
      std::bind(&PoseRelayNode::pose_callback, this, std::placeholders::_1));

    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      output_topic_, 10);

    // TF buffer and listener (if frame transformation is needed)
    if (!target_frame_.empty()) {
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

    RCLCPP_INFO(this->get_logger(), "Pose relay node initialized");
    RCLCPP_INFO(this->get_logger(), "  Input: %s", input_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Output: %s", output_topic_.c_str());
    if (!target_frame_.empty()) {
      RCLCPP_INFO(this->get_logger(), "  Target frame: %s", target_frame_.c_str());
    }
  }

private:
  void pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    // Simple relay (can be extended for frame transformation)
    auto output_msg = *msg;

    if (!target_frame_.empty()) {
      output_msg.header.frame_id = target_frame_;
      // TODO: Implement actual frame transformation if needed
    }

    pose_pub_->publish(output_msg);
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PoseRelayNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
