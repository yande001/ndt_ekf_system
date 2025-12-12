#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

class MapLoaderNode : public rclcpp::Node
{
public:
  MapLoaderNode() : Node("map_loader_node")
  {
    // Declare parameters
    this->declare_parameter("map_path", "");
    this->declare_parameter("map_frame", "map");
    this->declare_parameter("use_downsampling", false);
    this->declare_parameter("downsample_resolution", 0.5);

    // Get parameters
    map_path_ = this->get_parameter("map_path").as_string();
    map_frame_ = this->get_parameter("map_frame").as_string();
    use_downsampling_ = this->get_parameter("use_downsampling").as_bool();
    downsample_resolution_ = this->get_parameter("downsample_resolution").as_double();

    // Create publisher (latched topic using QoS)
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/map/pointcloud", qos);

    // Load and publish map
    if (!map_path_.empty()) {
      load_and_publish_map();
    } else {
      RCLCPP_WARN(this->get_logger(), "No map_path specified. Waiting for service call...");
    }

    RCLCPP_INFO(this->get_logger(), "Map loader node initialized");
  }

private:
  void load_and_publish_map()
  {
    RCLCPP_INFO(this->get_logger(), "Loading map from: %s", map_path_.c_str());

    // Load PCD file
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_path_, *cloud) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load map file: %s", map_path_.c_str());
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Loaded %zu points from map", cloud->points.size());

    // Apply downsampling if enabled
    if (use_downsampling_) {
      pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
      voxel_filter.setInputCloud(cloud);
      voxel_filter.setLeafSize(downsample_resolution_, downsample_resolution_, downsample_resolution_);
      voxel_filter.filter(*cloud_filtered);

      RCLCPP_INFO(this->get_logger(), "Downsampled to %zu points (voxel size: %.2f m)",
                  cloud_filtered->points.size(), downsample_resolution_);
      cloud = cloud_filtered;
    }

    // Convert to ROS message
    sensor_msgs::msg::PointCloud2 map_msg;
    pcl::toROSMsg(*cloud, map_msg);
    map_msg.header.frame_id = map_frame_;
    map_msg.header.stamp = this->now();

    // Publish map
    map_pub_->publish(map_msg);

    RCLCPP_INFO(this->get_logger(), "Map published successfully on /map/pointcloud");
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  std::string map_path_;
  std::string map_frame_;
  bool use_downsampling_;
  double downsample_resolution_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MapLoaderNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
