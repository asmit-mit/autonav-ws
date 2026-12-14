#!/usr/bin/env python3
"""Capture a Nav2 OccupancyGrid costmap as PNG plus summary metadata."""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/global_costmap/obstacles')
    parser.add_argument('--output-dir', required=True, type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = Node('capture_costmap')
    messages = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, args.topic, messages.append, qos)
    deadline = time.monotonic() + 30
    try:
        while not messages and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
        if not messages:
            raise RuntimeError(f'no OccupancyGrid received on {args.topic}')
        msg = messages[-1]
        grid = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        image = np.full(grid.shape, 205, dtype=np.uint8)
        image[grid == 0] = 254
        image[grid > 0] = np.clip(254 - 2.54 * grid[grid > 0], 0, 254).astype(np.uint8)
        image = np.flipud(image)
        args.output_dir.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.output_dir / 'costmap.png'), image)
        metadata = {
            'topic': args.topic,
            'frame': msg.header.frame_id,
            'resolution_m': msg.info.resolution,
            'width': msg.info.width,
            'height': msg.info.height,
            'known_cells': int(np.count_nonzero(grid >= 0)),
            'nonzero_cost_cells': int(np.count_nonzero(grid > 0)),
            'lethal_cells': int(np.count_nonzero(grid >= 99)),
        }
        (args.output_dir / 'metadata.json').write_text(json.dumps(metadata, indent=2) + '\n')
        print(json.dumps(metadata, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
