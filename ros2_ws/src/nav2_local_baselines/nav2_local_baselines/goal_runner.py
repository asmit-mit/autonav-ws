"""Send one or more frozen evaluation goals and write one CSV row per attempt."""
import argparse
import csv
import math
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node


class GoalRunner(Node):
    def __init__(self, timeout_s):
        super().__init__('evaluation_goal_runner')
        self.timeout_s = timeout_s
        self.last_odom = None
        self.create_subscription(Odometry, '/odom', lambda msg: setattr(self, 'last_odom', msg), 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def run_goal(self, goal):
        if not self.client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError('navigate_to_pose action server did not appear within 30 s')
        pose = PoseStamped(); pose.header.frame_id = 'odom'; pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = goal['x'], goal['y']
        pose.pose.orientation.z = math.sin(goal['yaw_rad'] / 2.0)
        pose.pose.orientation.w = math.cos(goal['yaw_rad'] / 2.0)
        request = NavigateToPose.Goal(); request.pose = pose
        started = time.monotonic(); future = self.client.send_goal_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            return 'planner_failure', time.monotonic() - started, None
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=self.timeout_s)
        elapsed = time.monotonic() - started
        if not result.done():
            handle.cancel_goal_async(); return 'timeout', elapsed, None
        status = result.result().status
        outcome = 'success' if status == GoalStatus.STATUS_SUCCEEDED else 'planner_failure'
        return outcome, elapsed, self.last_odom


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--goals', required=True); parser.add_argument('--method', required=True)
    parser.add_argument('--output', required=True); parser.add_argument('--timeout', type=float, default=180.0)
    args = parser.parse_args()
    route = yaml.safe_load(Path(args.goals).read_text())
    rclpy.init(); node = GoalRunner(args.timeout)
    output = Path(args.output); output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('w', newline='') as stream:
        fields = ['method', 'goal_id', 'attempted', 'success', 'timeout', 'collision', 'planner_failure', 'completion_time_s', 'final_position_error_m']
        writer = csv.DictWriter(stream, fieldnames=fields); writer.writeheader()
        for goal in route['goals']:
            outcome, elapsed, odom = node.run_goal(goal)
            error = ''
            if odom is not None:
                error = math.hypot(goal['x'] - odom.pose.pose.position.x, goal['y'] - odom.pose.pose.position.y)
            writer.writerow({'method': args.method, 'goal_id': goal['id'], 'attempted': 1,
                             'success': int(outcome == 'success'), 'timeout': int(outcome == 'timeout'),
                             'collision': '', 'planner_failure': int(outcome == 'planner_failure'),
                             'completion_time_s': f'{elapsed:.3f}', 'final_position_error_m': error})
            stream.flush()
    node.destroy_node(); rclpy.shutdown()
