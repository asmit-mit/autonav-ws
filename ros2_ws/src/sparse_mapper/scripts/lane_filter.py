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
        defaults = dict(higher_h=180, higher_s=50, higher_v=255,
                        lower_h=0, lower_s=0, lower_v=200, target_v=140)
        self.values = {name: self.declare_parameter(name, value).value
                       for name, value in defaults.items()}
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
            adjusted = cv2.cvtColor(cv2.merge((h, s, v)), cv2.COLOR_HSV2BGR)
            hsv = cv2.cvtColor(adjusted, cv2.COLOR_BGR2HSV)
            lo = np.array([self.values['lower_h'], self.values['lower_s'],
                           self.values['lower_v']])
            hi = np.array([self.values['higher_h'], self.values['higher_s'],
                           self.values['higher_v']])
            mask = cv2.inRange(hsv, lo, hi)
            kernel = np.ones((3, 3), np.uint8)
            mask = cv2.dilate(cv2.erode(mask, kernel, iterations=1),
                              kernel, iterations=1)
            output = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
            output.header = msg.header
            self.publisher.publish(output)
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
