#!/usr/bin/env python3
"""Drive the simulator with velocity commands and save the resulting occupancy map."""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class CaptureNode(Node):
    def __init__(self):
        super().__init__('drive_mapper_capture')
        self.map_message = None
        self.odom = None
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/nav/global_map', self._on_map, map_qos)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 10)

    def _on_map(self, message):
        self.map_message = message

    def _on_odom(self, message):
        self.odom = message

    def drive(self, linear, angular, duration):
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            command.linear.x = linear
            command.angular.z = angular
            self.velocity.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)
        self.velocity.publish(Twist())


def wait_for(node, predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not predicate():
        rclpy.spin_once(node, timeout_sec=0.2)
    return predicate()


def save_map(message, output_dir, start_pose, final_pose):
    width = message.info.width
    height = message.info.height
    occupancy = np.asarray(message.data, dtype=np.int16).reshape(height, width)
    image = np.full((height, width), 205, dtype=np.uint8)
    image[occupancy == 0] = 254
    image[occupancy >= 50] = 0
    image = np.flipud(image)
    known_y, known_x = np.where(occupancy >= 0)
    if known_x.size == 0:
        raise RuntimeError('received map contains no known cells')
    padding = 25
    left = max(0, int(known_x.min()) - padding)
    right = min(width, int(known_x.max()) + padding + 1)
    bottom = max(0, int(known_y.min()) - padding)
    top = min(height, int(known_y.max()) + padding + 1)
    image_top = height - top
    image_bottom = height - bottom
    cropped = image[image_top:image_bottom, left:right]
    output_dir.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output_dir / 'map.png'), cropped):
        raise RuntimeError('failed to write cropped PNG')
    if not cv2.imwrite(str(output_dir / 'map_full.png'), image):
        raise RuntimeError('failed to write full PNG')
    metadata = {
        'resolution_m': message.info.resolution,
        'full_width_cells': width,
        'full_height_cells': height,
        'crop': {'left': left, 'right': right, 'bottom': bottom, 'top': top},
        'known_cells': int(np.count_nonzero(occupancy >= 0)),
        'occupied_cells': int(np.count_nonzero(occupancy >= 50)),
        'free_cells': int(np.count_nonzero(occupancy == 0)),
        'start_pose': start_pose,
        'final_pose': final_pose,
    }
    (output_dir / 'metadata.json').write_text(json.dumps(metadata, indent=2) + '\n')
    return metadata


def pose_dict(odom):
    pose = odom.pose.pose
    return {'x': pose.position.x, 'y': pose.position.y,
            'qx': pose.orientation.x, 'qy': pose.orientation.y,
            'qz': pose.orientation.z, 'qw': pose.orientation.w}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--route', choices=('turning', 'straight-approach'), default='turning')
    args = parser.parse_args()
    rclpy.init()
    node = CaptureNode()
    try:
        if not wait_for(node, lambda: node.map_message is not None and node.odom is not None, 90.0):
            raise RuntimeError('map and odometry did not become available')
        start_pose = pose_dict(node.odom)
        if args.route == 'straight-approach':
            # The nearest visible course marking starts roughly 16 m from the
            # default spawn, outside the mapper's legacy 8 m range gate.
            route = [(0.50, 0.00, 24.0)]
        else:
            route = [
                (0.22, 0.00, 7.0),
                (0.08, 0.28, 5.5),
                (0.22, 0.00, 6.0),
                (0.08, 0.28, 5.5),
                (0.22, 0.00, 6.0),
            ]
        for linear, angular, duration in route:
            node.drive(linear, angular, duration)
        node.velocity.publish(Twist())
        wait_for(node, lambda: False, 2.0)
        metadata = save_map(node.map_message, args.output_dir, start_pose, pose_dict(node.odom))
        print(json.dumps(metadata, indent=2))
    finally:
        node.velocity.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
