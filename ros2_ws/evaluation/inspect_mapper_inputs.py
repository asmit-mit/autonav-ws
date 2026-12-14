#!/usr/bin/env python3
"""Report how one synchronized mask/cloud pair passes the mapper input gates."""

import json
import math
import struct
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField


class Inspector(Node):
    def __init__(self):
        super().__init__('inspect_mapper_inputs')
        self.clouds = []
        self.masks = []
        self.odom = None
        self.map = None
        self.create_subscription(PointCloud2, '/evaluation/cloud', self._cloud, qos_profile_sensor_data)
        self.create_subscription(Image, '/evaluation/mask', self._mask, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/nav/global_map', self._map, map_qos)

    def _cloud(self, msg):
        self.clouds = (self.clouds + [msg])[-10:]

    def _mask(self, msg):
        self.masks = (self.masks + [msg])[-10:]

    def _odom(self, msg):
        self.odom = msg

    def _map(self, msg):
        self.map = msg


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def xyz_arrays(cloud):
    fields = {field.name: field for field in cloud.fields}
    if not {'x', 'y', 'z'} <= fields.keys():
        raise RuntimeError('cloud does not contain x/y/z')
    if any(fields[name].datatype != PointField.FLOAT32 for name in ('x', 'y', 'z')):
        raise RuntimeError('x/y/z must be float32')
    endian = '>' if cloud.is_bigendian else '<'
    count = cloud.width * cloud.height
    values = []
    for name in ('x', 'y', 'z'):
        offset = fields[name].offset
        values.append(np.fromiter(
            (struct.unpack_from(endian + 'f', cloud.data,
                                row * cloud.row_step + col * cloud.point_step + offset)[0]
             for row in range(cloud.height) for col in range(cloud.width)),
            dtype=np.float32, count=count))
    return values


def main():
    rclpy.init()
    node = Inspector()
    deadline = time.monotonic() + 30
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.clouds and node.masks and node.odom is not None and node.map is not None:
                cloud = node.clouds[-1]
                mask = min(node.masks, key=lambda candidate: abs(stamp_ns(candidate) - stamp_ns(cloud)))
                if abs(stamp_ns(mask) - stamp_ns(cloud)) <= 50_000_000:
                    break
        else:
            raise RuntimeError('timed out waiting for mapper inputs')

        labels = np.concatenate([
            np.frombuffer(mask.data, dtype=np.uint8,
                          count=mask.width, offset=row * mask.step)
            for row in range(mask.height)
        ])
        x, y, z = xyz_arrays(cloud)
        finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        positive = labels > 127
        robot_x = node.odom.pose.pose.position.x
        robot_y = node.odom.pose.pose.position.y
        # Keep this aligned with sparse_mapper/config/sim.yaml.
        in_height = z < 1.5
        in_range = np.hypot(x - robot_x, y - robot_y) <= 8.0
        accepted = finite & in_height & in_range

        info = node.map.info
        mx = np.floor((x[accepted] - info.origin.position.x) / info.resolution).astype(np.int64)
        my = np.floor((y[accepted] - info.origin.position.y) / info.resolution).astype(np.int64)
        valid = (mx >= 0) & (mx < info.width) & (my >= 0) & (my < info.height)
        indices = my[valid] * info.width + mx[valid]
        accepted_labels = positive[accepted][valid]
        unique, inverse = np.unique(indices, return_inverse=True)
        hits = np.bincount(inverse, weights=accepted_labels.astype(np.int64))
        totals = np.bincount(inverse)

        positive_z = z[finite & positive]
        positive_distance = np.hypot(x[finite & positive] - robot_x,
                                     y[finite & positive] - robot_y)
        low_positive_distance = np.hypot(x[finite & positive & in_height] - robot_x,
                                         y[finite & positive & in_height] - robot_y)
        report = {
            'stamp_skew_ms': abs(stamp_ns(mask) - stamp_ns(cloud)) / 1e6,
            'dimensions': [cloud.width, cloud.height],
            'mask_positive_pixels': int(np.count_nonzero(positive)),
            'positive_finite_points': int(np.count_nonzero(positive & finite)),
            'positive_passing_height': int(np.count_nonzero(positive & finite & in_height)),
            'positive_passing_all_gates': int(np.count_nonzero(positive & accepted)),
            'negative_passing_all_gates': int(np.count_nonzero(~positive & accepted)),
            'accepted_cells': int(unique.size),
            'cells_with_positive_evidence': int(np.count_nonzero(hits)),
            'cells_positive_only': int(np.count_nonzero(hits == totals)),
            'cells_positive_majority': int(np.count_nonzero(hits > totals / 2)),
            'positive_z_m': {
                'min': float(np.min(positive_z)) if positive_z.size else None,
                'median': float(np.median(positive_z)) if positive_z.size else None,
                'max': float(np.max(positive_z)) if positive_z.size else None,
            },
            'positive_range_m': {
                'min': float(np.min(positive_distance)) if positive_distance.size else None,
                'median': float(np.median(positive_distance)) if positive_distance.size else None,
                'max': float(np.max(positive_distance)) if positive_distance.size else None,
            },
            'low_positive_range_m': {
                'min': float(np.min(low_positive_distance)) if low_positive_distance.size else None,
                'median': float(np.median(low_positive_distance)) if low_positive_distance.size else None,
                'max': float(np.max(low_positive_distance)) if low_positive_distance.size else None,
            },
        }
        print(json.dumps(report, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
