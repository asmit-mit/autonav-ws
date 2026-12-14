"""ROS bridge, robot spawn, cloud transform, and mapper for a running Gazebo world."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    generated = Path(LaunchConfiguration('generated_root').perform(context))
    robot = generated / 'robot.urdf'
    if not robot.is_file():
        raise RuntimeError('Prepare assets with bash ros2_ws/scripts/run_sim.sh')
    bridge = Path(get_package_share_directory('igvc_sim_jazzy')) / 'config/bridge.yaml'
    mapping = Path(get_package_share_directory('sparse_mapper')) / 'launch/mapping.launch.py'
    observations = Path(get_package_share_directory('sparse_mapper')) / 'launch/observations.launch.py'
    mode = LaunchConfiguration('mapping_mode').perform(context)
    if mode not in ('none', 'proposed', 'observations'):
        raise RuntimeError("mapping_mode must be 'none', 'proposed', or 'observations'")
    nodes = [
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='igvc_bridge', parameters=[{'config_file': str(bridge)}],
             output='screen'),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-file', str(robot), '-name', 'solo',
                        '-x', '0', '-y', '-23', '-z', '0.3'],
             output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot.read_text(),
                          'use_sim_time': True}], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             output='screen'),
        Node(package='sparse_mapper', executable='cloud_to_odom',
             parameters=[{'use_sim_time': True, 'target_frame': 'odom'}],
             remappings=[('cloud_in', '/zed2i/zed_node/point_cloud/cloud_registered'),
                         ('cloud_out', '/nav/point_cloud')], output='screen'),
    ]
    if mode != 'none':
        args = {'enable_mask_filter': LaunchConfiguration('enable_mask_filter')}
        if mode == 'proposed':
            args.update(average_per_cell=LaunchConfiguration('average_per_cell'),
                        enable_relocation=LaunchConfiguration('enable_relocation'))
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(mapping if mode == 'proposed' else observations)),
            launch_arguments=args.items()))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('generated_root'),
        DeclareLaunchArgument('mapping_mode', default_value='proposed'),
        DeclareLaunchArgument('enable_mask_filter', default_value='true'),
        DeclareLaunchArgument('average_per_cell', default_value='false'),
        DeclareLaunchArgument('enable_relocation', default_value='true'),
        OpaqueFunction(function=start),
    ])
