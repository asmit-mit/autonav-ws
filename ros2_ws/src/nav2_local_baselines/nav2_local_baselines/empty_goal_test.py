"""Verify that Nav2 drives the simulated robot two metres on an empty costmap."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node


class EmptyGoalTest(Node):
    def __init__(self):
        super().__init__('empty_goal_test')
        self.odom = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def _on_odom(self, message):
        self.odom = message


def spin_until(node, predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not predicate():
        rclpy.spin_once(node, timeout_sec=0.1)
    return predicate()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--distance', type=float, default=2.0)
    parser.add_argument('--timeout', type=float, default=45.0)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    node = EmptyGoalTest()
    if not spin_until(node, lambda: node.odom is not None, 15.0):
        raise RuntimeError('odometry did not appear')
    if not node.client.wait_for_server(timeout_sec=30.0):
        raise RuntimeError('navigate_to_pose did not appear')
    initial = node.odom.pose.pose
    yaw = 2.0 * math.atan2(initial.orientation.z, initial.orientation.w)
    goal_x = initial.position.x + args.distance * math.cos(yaw)
    goal_y = initial.position.y + args.distance * math.sin(yaw)
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'odom'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = goal_x
    goal.pose.pose.position.y = goal_y
    goal.pose.pose.orientation = initial.orientation
    sent = node.client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
    handle = sent.result()
    if handle is None or not handle.accepted:
        raise RuntimeError('goal was rejected')
    started = time.monotonic()
    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future, timeout_sec=args.timeout)
    elapsed = time.monotonic() - started
    if not result_future.done():
        handle.cancel_goal_async()
        status = 'timeout'
    else:
        status = 'succeeded' if result_future.result().status == GoalStatus.STATUS_SUCCEEDED else 'failed'
    final = node.odom.pose.pose
    displacement = math.hypot(final.position.x - initial.position.x, final.position.y - initial.position.y)
    goal_error = math.hypot(goal_x - final.position.x, goal_y - final.position.y)
    passed = status == 'succeeded' and displacement >= args.distance - 0.35 and goal_error <= 0.35
    record = {'status': status, 'passed': passed, 'elapsed_s': elapsed,
              'initial_x': initial.position.x, 'initial_y': initial.position.y,
              'goal_x': goal_x, 'goal_y': goal_y,
              'final_x': final.position.x, 'final_y': final.position.y,
              'displacement_m': displacement, 'goal_error_m': goal_error}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(record, indent=2) + '\n')
    print(json.dumps(record, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    if not passed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
