"""Capture one live camera frame and summarize its aligned point cloud."""
import json
import math
import os
from pathlib import Path
import struct
import sys
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2


def cloud_summary(msg):
    offsets = {field.name: field.offset for field in msg.fields if field.datatype == 7}
    if not {'x', 'y', 'z'} <= offsets.keys():
        raise ValueError('Point cloud needs float32 x, y, z fields')
    endian = '>' if msg.is_bigendian else '<'
    xyz = struct.Struct(endian + 'f')
    points = []
    rows = sorted({int(i * (msg.height - 1) / 14) for i in range(15)})
    cols = sorted({int(i * (msg.width - 1) / 19) for i in range(20)})
    for row in rows:
        for col in cols:
            base = row * msg.row_step + col * msg.point_step
            values = tuple(xyz.unpack_from(msg.data, base + offsets[key])[0]
                           for key in ('x', 'y', 'z'))
            if all(math.isfinite(value) for value in values):
                points.append(values)
    ranges = sorted(math.dist((0, 0, 0), point) for point in points)
    center_base = (msg.height // 2) * msg.row_step + (msg.width // 2) * msg.point_step
    center = [xyz.unpack_from(msg.data, center_base + offsets[key])[0]
              for key in ('x', 'y', 'z')]
    return {
        'frame': msg.header.frame_id,
        'size': [msg.width, msg.height],
        'finite_samples': len(points),
        'sample_count': len(rows) * len(cols),
        'range_median_m': ranges[len(ranges) // 2] if ranges else None,
        'center_xyz_m': [round(value, 3) if math.isfinite(value) else None
                         for value in center],
    }


class SceneInspect(Node):
    def __init__(self):
        super().__init__('igvc_scene_inspect')
        self.bridge = CvBridge()
        self.messages = {}
        for key, topic, kind in (
            ('image', '/zed2i/zed_node/rgb/image_rect_color', Image),
            ('mask', '/lane_filter/mask', Image),
            ('fused_mask', '/evaluation/mask', Image),
            ('camera_cloud', '/zed2i/zed_node/point_cloud/cloud_registered', PointCloud2),
            ('odom_cloud', '/nav/point_cloud', PointCloud2),
        ):
            self.create_subscription(kind, topic,
                                     lambda msg, name=key: self.messages.setdefault(name, msg),
                                     qos_profile_sensor_data)


def main():
    rclpy.init()
    node = SceneInspect()
    deadline = time.monotonic() + float(os.environ.get('IGVC_SCENE_TIMEOUT', '60'))
    try:
        while len(node.messages) < 5 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
        if len(node.messages) < 5:
            print(f'Missing scene topics: {sorted(set(("image", "mask", "fused_mask", "camera_cloud", "odom_cloud")) - node.messages.keys())}',
                  file=sys.stderr)
            return 1
        image = node.bridge.imgmsg_to_cv2(node.messages['image'], desired_encoding='bgr8')
        mask = node.bridge.imgmsg_to_cv2(node.messages['mask'], desired_encoding='mono8')
        fused_mask = node.bridge.imgmsg_to_cv2(node.messages['fused_mask'], desired_encoding='mono8')
        output = Path(os.environ.get('IGVC_SCENE_OUTPUT', 'ros2_ws/generated'))
        output.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(output / 'scene_camera.png'), image):
            raise RuntimeError('Could not save scene_camera.png')
        if not cv2.imwrite(str(output / 'scene_mask.png'), mask):
            raise RuntimeError('Could not save scene_mask.png')
        if not cv2.imwrite(str(output / 'scene_fused_mask.png'), fused_mask):
            raise RuntimeError('Could not save scene_fused_mask.png')
        report = {
            'camera_image': str(output / 'scene_camera.png'),
            'lane_mask': str(output / 'scene_mask.png'),
            'fused_mask': str(output / 'scene_fused_mask.png'),
            'image_brightness_stddev': round(float(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).std()), 2),
            'mask_white_fraction': round(float(np.count_nonzero(mask) / mask.size), 4),
            'fused_mask_white_fraction': round(float(np.count_nonzero(fused_mask) / fused_mask.size), 4),
            'camera_cloud': cloud_summary(node.messages['camera_cloud']),
            'odom_cloud': cloud_summary(node.messages['odom_cloud']),
        }
        print(json.dumps(report, indent=2))
        if not report['camera_cloud']['finite_samples']:
            print('Camera cloud has no finite sampled points', file=sys.stderr)
            return 1
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
