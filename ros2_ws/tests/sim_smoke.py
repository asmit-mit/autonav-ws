"""Verify the live Gazebo to mapper topic contract on a Jazzy machine."""
import os
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2


class SimSmoke(Node):
    def __init__(self):
        super().__init__('igvc_sim_smoke')
        self.seen = set()
        self.image_size = None
        self.cloud_size = None
        self.errors = []
        for name, msg_type, callback in [
            ('/clock', Clock, lambda _: self.seen.add('clock')),
            ('/odom', Odometry, lambda _: self.seen.add('odom')),
            ('/zed2i/zed_node/rgb/image_rect_color', Image, self.image),
            ('/zed2i/zed_node/point_cloud/cloud_registered', PointCloud2, self.cloud),
            ('/nav/point_cloud', PointCloud2, self.transformed),
            ('/nav/global_map', OccupancyGrid, self.map),
        ]:
            self.create_subscription(msg_type, name, callback, qos_profile_sensor_data)

    def image(self, msg):
        self.seen.add('image')
        self.image_size = (msg.width, msg.height)

    def cloud(self, msg):
        self.seen.add('cloud')
        self.cloud_size = (msg.width, msg.height)
        if not msg.height or not msg.width:
            self.errors.append('Camera cloud is empty')

    def transformed(self, msg):
        self.seen.add('transformed')
        if msg.header.frame_id != 'odom':
            self.errors.append(f'Transformed cloud frame is {msg.header.frame_id}')
        if self.cloud_size and (msg.width, msg.height) != self.cloud_size:
            self.errors.append('Cloud transform changed point organization')

    def map(self, msg):
        self.seen.add('map')
        if msg.header.frame_id != 'odom':
            self.errors.append(f'Map frame is {msg.header.frame_id}')


def main():
    rclpy.init()
    node = SimSmoke()
    required = {'clock', 'odom', 'image', 'cloud', 'transformed', 'map'}
    deadline = time.monotonic() + float(os.environ.get('IGVC_SMOKE_TIMEOUT', '600'))
    next_report = time.monotonic() + 30
    try:
        while time.monotonic() < deadline and not required <= node.seen:
            rclpy.spin_once(node, timeout_sec=0.5)
            if time.monotonic() >= next_report:
                print(f'Waiting for: {sorted(required - node.seen)}', flush=True)
                next_report = time.monotonic() + 30
        if node.image_size and node.cloud_size and node.image_size != node.cloud_size:
            node.errors.append(f'Image {node.image_size} != cloud {node.cloud_size}')
        missing = sorted(required - node.seen)
        if missing or node.errors:
            print(f'Missing: {missing}; errors: {node.errors}', file=sys.stderr)
            return 1
        print('IGVC Gazebo to mapper topic contract passed')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
