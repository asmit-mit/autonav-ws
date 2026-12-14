"""Smoke-only copy of a PointCloud2 with its stamp replaced by /clock time.

This masks observation age and must not be used as a safety or paper baseline.
Publishes only when a new input arrives; it never replays a cached cloud.
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


class RetimeCloudSmoke(Node):
    def __init__(self):
        super().__init__('retime_cloud_smoke', parameter_overrides=[
            Parameter('use_sim_time', value=True)],
            automatically_declare_parameters_from_overrides=True)
        self.count = 0
        self.publisher = self.create_publisher(
            PointCloud2, '/evaluation/retimed_obstacle_cloud', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            PointCloud2, '/evaluation/masked_obstacle_cloud',
            self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, msg):
        now = self.get_clock().now()
        if now.nanoseconds <= 0:
            return
        original_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        original_age_s = (now.nanoseconds - original_ns) / 1e9
        out = PointCloud2()
        out.header.frame_id = msg.header.frame_id
        out.header.stamp = now.to_msg()
        out.height = msg.height
        out.width = msg.width
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = msg.row_step
        out.data = msg.data
        out.is_dense = msg.is_dense
        self.publisher.publish(out)
        self.count += 1
        if self.count == 1 or self.count % 30 == 0:
            self.get_logger().info(
                f'published={self.count} original_age_s={original_age_s:.3f} '
                f'points={msg.width * msg.height}')


def main():
    rclpy.init()
    node = RetimeCloudSmoke()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
