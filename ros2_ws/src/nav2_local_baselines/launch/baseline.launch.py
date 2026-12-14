"""Launch Nav2 using one frozen costmap configuration for a primary method."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _start(context):
    method = LaunchConfiguration('method').perform(context)
    if method not in ('proposed_sum', 'nav2_obstacle', 'nav2_voxel', 'empty', 'nav2_obstacle_retimed_smoke'):
        raise RuntimeError('invalid baseline method')
    config = Path(get_package_share_directory('nav2_local_baselines')) / 'config' / {
        'proposed_sum': 'proposed.yaml', 'nav2_obstacle': 'obstacle_odom.yaml',
        'nav2_voxel': 'voxel.yaml', 'empty': 'empty.yaml',
        'nav2_obstacle_retimed_smoke': 'obstacle_retimed_smoke.yaml'}[method]
    nav = Path(get_package_share_directory('nav2_bringup')) / 'launch' / 'navigation_launch.py'
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav)), launch_arguments={
        'use_sim_time': 'True', 'autostart': 'True', 'params_file': str(config)}.items())]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('method'), OpaqueFunction(function=_start)])
