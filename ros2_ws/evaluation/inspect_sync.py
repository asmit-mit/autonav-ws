#!/usr/bin/env python3
"""Measure timestamp skew between the mask and transformed cloud."""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def main():
    rclpy.init()
    node = Node("evaluation_sync_inspector")
    masks = []
    clouds = []
    node.create_subscription(Image, "/lane_filter/mask", lambda message: masks.append((stamp_ns(message), time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, "/nav/point_cloud", lambda message: clouds.append((stamp_ns(message), time.monotonic())), qos_profile_sensor_data)
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline and (len(masks) < 10 or len(clouds) < 10):
        rclpy.spin_once(node, timeout_sec=0.5)
    print(f"masks={len(masks)} clouds={len(clouds)}")
    if masks and clouds:
        skews = [min(abs(cloud[0] - mask[0]) for mask in masks) / 1_000_000 for cloud in clouds]
        delays = [cloud[1] - mask[1] for cloud in clouds for mask in masks if cloud[0] == mask[0]]
        print("nearest_skew_ms=" + ",".join(f"{skew:.1f}" for skew in skews))
        print("matching_cloud_arrival_delay_s=" + ",".join(f"{delay:.2f}" for delay in delays))
        print(f"mask_first_ns={masks[0][0]} cloud_first_ns={clouds[0][0]}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
