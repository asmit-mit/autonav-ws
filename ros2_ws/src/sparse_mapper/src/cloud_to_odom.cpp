#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class CloudToOdom : public rclcpp::Node {
 public:
  CloudToOdom() : Node("cloud_to_odom") {
    target_frame_ = declare_parameter<std::string>("target_frame", "odom");
    buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud_out", rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "cloud_in", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_cloud(msg); });
  }

 private:
  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
    if (msg->row_step != msg->width * msg->point_step) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Padded PointCloud2 rows are not supported");
      return;
    }
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = buffer_->lookupTransform(target_frame_, msg->header.frame_id,
                                    rclcpp::Time(msg->header.stamp),
                                    rclcpp::Duration::from_seconds(0.1));
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Cloud TF unavailable: %s", ex.what());
      return;
    }
    auto out = *msg;  // Preserve width, height, fields, and point order.
    out.header.frame_id = target_frame_;
    const auto& q = tf.transform.rotation;
    const tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    const tf2::Vector3 translation(tf.transform.translation.x,
                                   tf.transform.translation.y,
                                   tf.transform.translation.z);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), iz(*msg, "z");
      sensor_msgs::PointCloud2Iterator<float> ox(out, "x"), oy(out, "y"), oz(out, "z");
      const size_t count = static_cast<size_t>(msg->width) * msg->height;
      for (size_t i = 0; i < count; ++i, ++ix, ++iy, ++iz, ++ox, ++oy, ++oz) {
        if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
        const auto point = tf2::quatRotate(rotation, tf2::Vector3(*ix, *iy, *iz)) + translation;
        *ox = static_cast<float>(point.x());
        *oy = static_cast<float>(point.y());
        *oz = static_cast<float>(point.z());
      }
    } catch (const std::runtime_error& ex) {
      RCLCPP_WARN(get_logger(), "Invalid cloud fields: %s", ex.what());
      return;
    }
    pub_->publish(std::move(out));
  }

  std::string target_frame_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudToOdom>());
  rclcpp::shutdown();
  return 0;
}
