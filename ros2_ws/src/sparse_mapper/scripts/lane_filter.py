#!/usr/bin/env python3
"""ROS 2 equivalent of filterer/scripts/lane_filterer.py."""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class LaneFilter(Node):
    def __init__(self):
        super().__init__('lane_filter_node')
        defaults = dict(higher_h=179, higher_s=70, higher_v=255,
                        lower_h=0, lower_s=0, lower_v=200, target_v=140,
                        morph_kernel=3, dilate_iterations=1,
                        min_component_area=4, report_every_n_frames=30)
        self.values = {name: self.declare_parameter(name, value).value
                       for name, value in defaults.items()}
        self.frame_count = 0
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, 'mask', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            Image, 'image', self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
            h, s, v = cv2.split(hsv)
            mean = np.mean(v)
            if mean > 0:
                v = np.clip(v * (self.values['target_v'] / mean), 0, 255).astype(np.uint8)
            hsv = cv2.merge((h, s, v))
            lo = np.array([self.values['lower_h'], self.values['lower_s'],
                           self.values['lower_v']], dtype=np.uint8)
            hi = np.array([self.values['higher_h'], self.values['higher_s'],
                           self.values['higher_v']], dtype=np.uint8)
            mask = cv2.inRange(hsv, lo, hi)
            kernel_size = max(1, int(self.values['morph_kernel']))
            if kernel_size % 2 == 0:
                kernel_size += 1
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                (kernel_size, kernel_size))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
            cleaned = np.zeros_like(mask)
            minimum = max(1, int(self.values['min_component_area']))
            for label in range(1, count):
                if stats[label, cv2.CC_STAT_AREA] >= minimum:
                    cleaned[labels == label] = 255
            mask = cv2.dilate(cleaned, kernel,
                              iterations=max(0, int(self.values['dilate_iterations'])))
            output = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
            output.header = msg.header
            self.publisher.publish(output)
            self.frame_count += 1
            report_every = max(1, int(self.values['report_every_n_frames']))
            if self.frame_count % report_every == 0:
                white_fraction = np.count_nonzero(mask) / mask.size
                self.get_logger().info(
                    f'frame={self.frame_count} mean_v={mean:.1f} '
                    f'lane_pixels={np.count_nonzero(mask)} ({100.0 * white_fraction:.3f}%)')
        except (CvBridgeError, cv2.error) as ex:
            self.get_logger().error(f'Could not process image: {ex}')


def main():
    rclpy.init()
    node = LaneFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
