"""Run one frozen route under a fixed simulation-time budget.

One accepted Nav2 action is one goal attempt. The route is never regenerated
from a method's map, so comparisons have the same target sequence.
"""

import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Contacts
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


FIELDS = [
    'method', 'goal_id', 'goal_index', 'request_sent', 'accepted', 'success',
    'outcome', 'start_sim_s', 'end_sim_s', 'elapsed_sim_s',
    'final_position_error_m', 'final_yaw_error_rad',
    'collision', 'contact_samples', 'contact_event_samples',
]


class MissionRunner(Node):
    def __init__(self, contact_source_verified=False):
        super().__init__('evaluation_mission_runner', parameter_overrides=[
            Parameter('use_sim_time', value=True)],
            automatically_declare_parameters_from_overrides=True)
        self.last_odom = None
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(Contacts, '/evaluation/robot_contacts',
                                 self._contacts, qos_profile_sensor_data)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_active = False
        self.contact_samples = 0
        self.contact_event_samples = 0
        self.contact_source_ready = False
        self.contact_source_verified = contact_source_verified

    def _odom(self, msg):
        self.last_odom = msg

    def _contacts(self, msg):
        if not self.goal_active:
            return
        self.contact_samples += 1
        if any('base_link_collision' in name
               for contact in msg.contacts
               for name in (contact.collision1.name, contact.collision2.name)):
            self.contact_event_samples += 1

    def sim_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def wait_ready(self, wall_timeout_s):
        if not self.client.wait_for_server(timeout_sec=wall_timeout_s):
            raise RuntimeError('navigate_to_pose action server unavailable')
        wall_deadline = time.monotonic() + wall_timeout_s
        while rclpy.ok() and time.monotonic() < wall_deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.sim_s() > 0 and self.last_odom is not None:
                return
        raise RuntimeError('simulation clock or odometry unavailable')

    def _wait(self, future, sim_deadline, wall_deadline):
        while rclpy.ok() and not future.done():
            if self.sim_s() >= sim_deadline:
                return 'sim_timeout'
            if time.monotonic() >= wall_deadline:
                return 'wall_timeout'
            rclpy.spin_once(self, timeout_sec=0.1)
        return 'done'

    def _error(self, goal):
        if self.last_odom is None:
            return None, None
        pose = self.last_odom.pose.pose
        position_error = math.hypot(goal['x'] - pose.position.x, goal['y'] - pose.position.y)
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        yaw_error = abs(math.atan2(math.sin(goal['yaw_rad'] - yaw),
                                   math.cos(goal['yaw_rad'] - yaw)))
        return position_error, yaw_error

    def run_goal(self, goal, index, method, budget_deadline, per_goal_timeout_s,
                 xy_tolerance_m, yaw_tolerance_rad, wall_watchdog_s):
        started = self.sim_s()
        row = dict.fromkeys(FIELDS, '')
        row.update(method=method, goal_id=goal['id'], goal_index=index,
                   request_sent=1, accepted=0, success=0,
                   outcome='unknown', start_sim_s=f'{started:.3f}')
        self.contact_samples = 0
        self.contact_event_samples = 0
        # Gazebo's contact bridge is event-driven: an empty goal produces no
        # messages. Require the source to be advertised at both boundaries.
        self.contact_source_ready = self.count_publishers('/evaluation/robot_contacts') > 0
        self.goal_active = True
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(goal['x'])
        pose.pose.position.y = float(goal['y'])
        yaw = float(goal['yaw_rad'])
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        request = NavigateToPose.Goal()
        request.pose = pose
        deadline = min(budget_deadline, started + per_goal_timeout_s)
        wall_deadline = time.monotonic() + wall_watchdog_s
        handle_future = self.client.send_goal_async(request)
        wait = self._wait(handle_future, deadline, wall_deadline)
        handle = handle_future.result() if wait == 'done' else None
        if handle is None:
            row['outcome'] = 'request_timeout'
        elif not handle.accepted:
            row['outcome'] = 'rejected'
        else:
            row['accepted'] = 1
            result_future = handle.get_result_async()
            wait = self._wait(result_future, deadline, wall_deadline)
            if wait != 'done':
                cancel_future = handle.cancel_goal_async()
                self._wait(cancel_future, self.sim_s() + 2.0,
                           time.monotonic() + 5.0)
                row['outcome'] = 'budget_exhausted' if self.sim_s() >= budget_deadline else wait
            else:
                status = result_future.result().status
                error, yaw_error = self._error(goal)
                row['final_position_error_m'] = '' if error is None else f'{error:.3f}'
                row['final_yaw_error_rad'] = '' if yaw_error is None else f'{yaw_error:.3f}'
                if (status == GoalStatus.STATUS_SUCCEEDED and error is not None and
                        error <= xy_tolerance_m and yaw_error <= yaw_tolerance_rad):
                    row['success'] = 1
                    row['outcome'] = 'success'
                elif status == GoalStatus.STATUS_SUCCEEDED:
                    row['outcome'] = 'pose_mismatch'
                else:
                    row['outcome'] = f'action_status_{status}'
        ended = self.sim_s()
        row['end_sim_s'] = f'{ended:.3f}'
        row['elapsed_sim_s'] = f'{ended - started:.3f}'
        self.goal_active = False
        row['contact_samples'] = self.contact_samples
        row['contact_event_samples'] = self.contact_event_samples
        if (self.contact_source_verified and self.contact_source_ready and
                self.count_publishers('/evaluation/robot_contacts') > 0):
            row['collision'] = int(self.contact_event_samples > 0)
        return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goals', required=True)
    parser.add_argument('--method', required=True, choices=(
        'proposed_sum', 'nav2_obstacle', 'nav2_voxel', 'nav2_obstacle_retimed_smoke'))
    parser.add_argument('--output', required=True, help='Per-goal CSV path')
    parser.add_argument('--summary', required=True, help='Mission JSON path')
    parser.add_argument('--budget-sim-s', type=float, default=600.0)
    parser.add_argument('--goal-timeout-s', type=float, default=180.0)
    parser.add_argument('--xy-tolerance-m', type=float, default=1.0)
    parser.add_argument('--yaw-tolerance-rad', type=float, default=1.0)
    parser.add_argument('--wall-watchdog-s', type=float, default=300.0)
    parser.add_argument('--contact-source-verified', action='store_true',
                        help='Set only after checking the Gazebo sensor publisher in this run')
    args = parser.parse_args()
    if min(args.budget_sim_s, args.goal_timeout_s, args.xy_tolerance_m,
           args.yaw_tolerance_rad,
           args.wall_watchdog_s) <= 0:
        parser.error('budgets and tolerance must be positive')
    route = yaml.safe_load(Path(args.goals).read_text())
    goals = route['goals']
    if not goals or len({goal['id'] for goal in goals}) != len(goals):
        parser.error('route must have nonempty, unique goal IDs')
    output = Path(args.output)
    summary_path = Path(args.summary)
    output.parent.mkdir(parents=True, exist_ok=True)
    summary_path.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = MissionRunner(contact_source_verified=args.contact_source_verified)
    rows = []
    try:
        node.wait_ready(min(args.wall_watchdog_s, 120.0))
        mission_start = node.sim_s()
        mission_deadline = mission_start + args.budget_sim_s
        with output.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            for index, goal in enumerate(goals):
                if node.sim_s() >= mission_deadline:
                    break
                row = node.run_goal(goal, index, args.method, mission_deadline,
                                    args.goal_timeout_s, args.xy_tolerance_m,
                                    args.yaw_tolerance_rad,
                                    args.wall_watchdog_s)
                writer.writerow(row)
                stream.flush()
                rows.append(row)
                # Later targets are not comparable after a failed leg.
                if row['outcome'] != 'success':
                    break
        summary = {
            'method': args.method, 'route': str(Path(args.goals).resolve()),
            'budget_sim_s': args.budget_sim_s,
            'elapsed_sim_s': round(node.sim_s() - mission_start, 3),
            'route_goal_count': len(goals),
            'requests_sent': len(rows),
            'accepted_attempts': sum(int(row['accepted']) for row in rows),
            'goals_completed': sum(int(row['success']) for row in rows),
            'goals_with_contact_data': sum(row['collision'] != '' for row in rows),
            'goals_with_body_contact': sum(row['collision'] == 1 for row in rows),
            'route_completed': len(rows) == len(goals) and all(int(row['success']) for row in rows),
            'terminal_outcome': rows[-1]['outcome'] if rows else 'budget_exhausted_before_first_goal',
        }
        summary_path.write_text(json.dumps(summary, indent=2) + '\n')
        print(json.dumps(summary, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
