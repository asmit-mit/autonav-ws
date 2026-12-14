#include "sparse_mapper/grid.hpp"

#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"

class MapperNode : public rclcpp::Node {
 public:
  MapperNode() : Node("mapper_node"), grid_(load_config()) {
    const auto sensor_qos = rclcpp::SensorDataQoS();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "map", rclcpp::QoS(1).reliable().transient_local());
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "cloud", sensor_qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_cloud(msg); });
    mask_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "mask", sensor_qos, [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_mask(msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", sensor_qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          grid_.set_robot(msg->pose.pose.position.x, msg->pose.pose.position.y);
        });
    relocate_sub_ = create_subscription<std_msgs::msg::String>(
        "map_modify", 1, [this](std_msgs::msg::String::ConstSharedPtr msg) {
          if (msg->data == "relocate") { grid_.relocate(); publish_map(now()); }
        });
  }

 private:
  sparse_mapper::Config load_config() {
    sparse_mapper::Config c;
    c.resolution = declare_parameter("resolution", c.resolution);
    c.width = declare_parameter("width", c.width);
    c.height = declare_parameter("height", c.height);
    c.prior = declare_parameter("prior", c.prior);
    c.hit = declare_parameter("prob_hit", c.hit);
    c.miss = declare_parameter("prob_miss", c.miss);
    c.min_prob = declare_parameter("min_prob", c.min_prob);
    c.max_prob = declare_parameter("max_prob", c.max_prob);
    c.obstacle_threshold = declare_parameter("obstacle_threshold", c.obstacle_threshold);
    c.preserve_meters = declare_parameter("preserve_meters", c.preserve_meters);
    c.range_meters = declare_parameter("range_meters", c.range_meters);
    c.max_z = declare_parameter("max_z", c.max_z);
    c.average_per_cell = declare_parameter("average_per_cell", c.average_per_cell);
    c.enable_relocation = declare_parameter("enable_relocation", c.enable_relocation);
    cloud_frame_ = declare_parameter<std::string>("cloud_frame", "odom");
    return c;
  }

  void on_mask(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    if (msg->encoding != "mono8" || msg->step < msg->width ||
        msg->data.size() < static_cast<size_t>(msg->step) * msg->height) {
      RCLCPP_WARN(get_logger(), "Expected a valid mono8 mask");
      return;
    }
    mask_.clear();
    mask_.reserve(static_cast<size_t>(msg->width) * msg->height);
    for (uint32_t row = 0; row < msg->height; ++row) {
      const auto begin = msg->data.begin() + static_cast<size_t>(row) * msg->step;
      mask_.insert(mask_.end(), begin, begin + msg->width);
    }
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
    if (!grid_.has_robot() || mask_.empty()) return;
    if (msg->header.frame_id != cloud_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Cloud frame must be %s; received %s", cloud_frame_.c_str(),
                           msg->header.frame_id.c_str());
      return;
    }
    const size_t count = static_cast<size_t>(msg->width) * msg->height;
    if (msg->row_step != msg->width * msg->point_step) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Padded PointCloud2 rows are not supported");
      return;
    }
    if (count != mask_.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Mask has %zu pixels, cloud has %zu points", mask_.size(), count);
      return;
    }
    std::vector<float> xyz;
    xyz.reserve(count * 3);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
      for (size_t i = 0; i < count; ++i, ++x, ++y, ++z) {
        xyz.push_back(*x);
        xyz.push_back(*y);
        xyz.push_back(*z);
      }
    } catch (const std::runtime_error& ex) {
      RCLCPP_WARN(get_logger(), "Invalid PointCloud2 fields: %s", ex.what());
      return;
    }
    grid_.update(xyz, mask_);
    publish_map(msg->header.stamp);
  }

  void publish_map(const rclcpp::Time& stamp) {
    nav_msgs::msg::OccupancyGrid map;
    map.header.stamp = stamp;
    map.header.frame_id = cloud_frame_;
    map.info.resolution = grid_.resolution();
    map.info.width = grid_.width();
    map.info.height = grid_.height();
    map.info.origin.position.x = grid_.origin_x();
    map.info.origin.position.y = grid_.origin_y();
    map.info.origin.orientation.w = 1.0;
    map.data = grid_.cells();
    map_pub_->publish(map);
  }

  std::string cloud_frame_;
  sparse_mapper::Grid grid_;
  std::vector<uint8_t> mask_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr mask_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr relocate_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<MapperNode>()); }
  catch (const std::exception& ex) {
    RCLCPP_FATAL(rclcpp::get_logger("mapper_node"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
