#include <cmath>
#include <cstdlib>
#include <deque>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

// Pair an organised odom-frame cloud with its lane mask, then add elevated
// geometry so ground markings and physical obstacles share one observation.
class ObservationSync : public rclcpp::Node {
 public:
  ObservationSync() : Node("observation_sync") {
    slop_ns_ = static_cast<int64_t>(declare_parameter<double>("max_skew_ms", 50.0) * 1e6);
    max_masks_ = declare_parameter<int>("mask_queue_size", 10);
    max_clouds_ = declare_parameter<int>("cloud_queue_size", 10);
    elevated_min_z_ = declare_parameter<double>("elevated_min_z", 0.1);
    elevated_max_z_ = declare_parameter<double>("elevated_max_z", 1.5);
    elevated_min_range_ = declare_parameter<double>("elevated_min_range", 0.75);
    elevated_max_range_ = declare_parameter<double>("elevated_max_range", 8.0);
    enable_mask_filter_ = declare_parameter<bool>("enable_mask_filter", true);
    buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud_out", rclcpp::SensorDataQoS());
    mask_pub_ = create_publisher<sensor_msgs::msg::Image>("mask_out", rclcpp::SensorDataQoS());
    obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("masked_obstacle_cloud", rclcpp::SensorDataQoS());
    mask_sub_ = create_subscription<sensor_msgs::msg::Image>("mask_in", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_mask(msg); });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("cloud_in", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_cloud(msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom_in", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        robot_x_ = msg->pose.pose.position.x;
        robot_y_ = msg->pose.pose.position.y;
        has_odom_ = true;
      });
  }

 private:
  void on_mask(sensor_msgs::msg::Image::ConstSharedPtr msg) {
    if (msg->encoding != "mono8" || msg->step < msg->width ||
        msg->data.size() < static_cast<size_t>(msg->step) * msg->height) {
      RCLCPP_WARN(get_logger(), "Rejected invalid mono8 mask"); return;
    }
    masks_.push_back(msg);
    while (static_cast<int>(masks_.size()) > max_masks_) masks_.pop_front();
    match_pairs();
  }

  void on_cloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
    if (cloud->row_step != cloud->width * cloud->point_step) { reject("padded cloud rows"); return; }
    clouds_.push_back(cloud);
    while (static_cast<int>(clouds_.size()) > max_clouds_) {
      clouds_.pop_front();
      reject("unpaired cloud queue overflow");
    }
    match_pairs();
  }

  void match_pairs() {
    // A mask can arrive after its cloud because the streams are processed by
    // separate nodes. Keep both briefly instead of rejecting on cloud arrival.
    while (!clouds_.empty() && !masks_.empty()) {
      size_t best_cloud = 0, best_mask = 0;
      int64_t best_skew = slop_ns_ + 1;
      for (size_t c = 0; c < clouds_.size(); ++c) {
        const int64_t cloud_stamp = rclcpp::Time(clouds_[c]->header.stamp).nanoseconds();
        for (size_t m = 0; m < masks_.size(); ++m) {
          if (clouds_[c]->width != masks_[m]->width ||
              clouds_[c]->height != masks_[m]->height) continue;
          const int64_t skew = std::llabs(
            rclcpp::Time(masks_[m]->header.stamp).nanoseconds() - cloud_stamp);
          if (skew < best_skew) { best_skew = skew; best_cloud = c; best_mask = m; }
        }
      }
      if (best_skew > slop_ns_) break;
      auto cloud = clouds_[best_cloud];
      auto mask = masks_[best_mask];
      clouds_.erase(clouds_.begin() + best_cloud);
      masks_.erase(masks_.begin() + best_mask);
      publish_pair(*cloud, *mask);
    }
  }

  void publish_pair(const sensor_msgs::msg::PointCloud2& cloud, const sensor_msgs::msg::Image& mask) {
    geometry_msgs::msg::TransformStamped to_base;
    try {
      to_base = buffer_->lookupTransform("base_link", cloud.header.frame_id,
        rclcpp::Time(cloud.header.stamp), rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException& ex) {
      reject(std::string("obstacle cloud TF unavailable: ") + ex.what()); return;
    }
    const auto& q = to_base.transform.rotation;
    const tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    const tf2::Vector3 translation(to_base.transform.translation.x,
      to_base.transform.translation.y, to_base.transform.translation.z);
    auto fused_mask = mask;
    sensor_msgs::msg::PointCloud2 compact;
    compact.header = cloud.header;
    compact.header.frame_id = "base_link";
    compact.height = 1; compact.is_bigendian = false; compact.is_dense = false;
    compact.fields.resize(3);
    compact.fields[0].name = "x";
    compact.fields[0].offset = 0;
    compact.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    compact.fields[0].count = 1;

    compact.fields[1].name = "y";
    compact.fields[1].offset = 4;
    compact.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    compact.fields[1].count = 1;

    compact.fields[2].name = "z";
    compact.fields[2].offset = 8;
    compact.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    compact.fields[2].count = 1;
    compact.point_step = 12;
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
      const size_t count = static_cast<size_t>(cloud.width) * cloud.height;
      for (size_t i = 0; i < count; ++i, ++x, ++y, ++z) {
        const size_t mask_index = static_cast<size_t>(i / mask.width) * mask.step + i % mask.width;
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
        if (!enable_mask_filter_) fused_mask.data[mask_index] = 255;
        if (has_odom_) {
          const double range = std::hypot(*x - robot_x_, *y - robot_y_);
          if (*z >= elevated_min_z_ && *z <= elevated_max_z_ &&
              range >= elevated_min_range_ && range <= elevated_max_range_) {
            fused_mask.data[mask_index] = 255;
          }
        }
        if (fused_mask.data[mask_index] <= 127) continue;
        const auto point = tf2::quatRotate(rotation, tf2::Vector3(*x, *y, *z)) + translation;
        const float bx = static_cast<float>(point.x());
        const float by = static_cast<float>(point.y());
        const float bz = static_cast<float>(point.z());
        const auto* px = reinterpret_cast<const uint8_t*>(&bx);
        const auto* py = reinterpret_cast<const uint8_t*>(&by);
        const auto* pz = reinterpret_cast<const uint8_t*>(&bz);
        compact.data.insert(compact.data.end(), px, px + 4);
        compact.data.insert(compact.data.end(), py, py + 4);
        compact.data.insert(compact.data.end(), pz, pz + 4);
      }
    } catch (const std::runtime_error& ex) { reject(ex.what()); return; }
    compact.width = compact.data.size() / compact.point_step;
    compact.row_step = compact.width * compact.point_step;
    // MapperNode retains the latest mask and processes immediately on a cloud.
    // Publish the selected mask first so this cloud cannot consume the mask from
    // the preceding observation.  Both messages were already paired by stamp
    // and dimensions above.
    mask_pub_->publish(fused_mask);
    cloud_pub_->publish(cloud);
    obstacle_pub_->publish(std::move(compact));
  }

  void reject(const std::string& why) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Rejected observation: %s", why.c_str()); }
  int64_t slop_ns_; int max_masks_, max_clouds_;
  double elevated_min_z_, elevated_max_z_, elevated_min_range_, elevated_max_range_;
  double robot_x_ = 0.0, robot_y_ = 0.0;
  bool has_odom_ = false;
  bool enable_mask_filter_ = true;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> masks_;
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> clouds_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_, obstacle_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr mask_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr mask_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
};
int main(int argc, char** argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<ObservationSync>()); rclcpp::shutdown(); return 0; }
