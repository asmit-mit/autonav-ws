"""Publish one synthetic organized cloud and verify the mapper output on Jazzy."""
import struct
import sys

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, PointField


class Smoke(Node):
    def __init__(self):
        super().__init__('mapping_smoke')
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.mask_pub = self.create_publisher(Image, '/lane_filter/mask', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/nav/point_cloud', 10)
        self.map_sub = self.create_subscription(OccupancyGrid, '/nav/global_map', self.check, 10)
        self.timer = self.create_timer(0.1, self.publish_input)
        self.passed = False

    def publish_input(self):
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(odom)

        mask = Image()
        mask.header.stamp = stamp
        mask.height = mask.width = mask.step = 1
        mask.encoding = 'mono8'
        mask.data = bytes([255])
        self.mask_pub.publish(mask)

        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = 'odom'
        cloud.height = cloud.width = 1
        cloud.fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32,
                                   count=1) for name, offset in [('x', 0), ('y', 4), ('z', 8)]]
        cloud.point_step = cloud.row_step = 12
        cloud.is_dense = True
        cloud.data = struct.pack('<fff', 0.0, 0.0, 0.0)
        self.cloud_pub.publish(cloud)

    def check(self, msg):
        if msg.info.width == 10 and msg.info.height == 10 and msg.data[55] == 100:
            self.passed = True


def main():
    rclpy.init()
    node = Smoke()
    deadline = node.get_clock().now().nanoseconds + 10_000_000_000
    try:
        while not node.passed and node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.passed:
            print('No occupied center cell received from ROS 2 mapper', file=sys.stderr)
            return 1
        print('ROS 2 mapper smoke test passed')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
