#!/usr/bin/env python3
"""Drive briefly and verify that the live lane mask changes with the camera view."""

import argparse
import hashlib
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class MotionCheck(Node):
    def __init__(self):
        super().__init__('lane_filter_motion_check')
        self.bridge = CvBridge()
        self.frames = []
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Image, '/lane_filter/mask', self._on_mask,
                                 qos_profile_sensor_data)

    def _on_mask(self, message):
        mask = self.bridge.imgmsg_to_cv2(message, desired_encoding='mono8')
        self.frames.append((hashlib.sha256(mask.tobytes()).hexdigest(),
                            int(np.count_nonzero(mask)), mask.copy()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    node = MotionCheck()
    try:
        deadline = time.monotonic() + 20.0
        while not node.frames and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.frames:
            raise RuntimeError('no lane masks received')
        started_at = len(node.frames) - 1
        command = Twist()
        command.linear.x = 0.18
        command.angular.z = 0.10
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            node.velocity.publish(command)
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.05)
        node.velocity.publish(Twist())
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        samples = node.frames[started_at:]
        unique_masks = len({sample[0] for sample in samples})
        lane_counts = [sample[1] for sample in samples]
        passed = len(samples) >= 5 and unique_masks >= 3 and max(lane_counts) > 0
        args.output_dir.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.output_dir / 'mask_first.png'), samples[0][2])
        cv2.imwrite(str(args.output_dir / 'mask_last.png'), samples[-1][2])
        result = {'passed': passed, 'frames': len(samples),
                  'unique_masks': unique_masks,
                  'lane_pixels_min': min(lane_counts),
                  'lane_pixels_max': max(lane_counts),
                  'lane_pixels_last': lane_counts[-1]}
        (args.output_dir / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2))
        if not passed:
            raise SystemExit(1)
    finally:
        node.velocity.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
