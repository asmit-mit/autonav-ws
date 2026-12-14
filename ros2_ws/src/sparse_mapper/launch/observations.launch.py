from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('sparse_mapper'), 'config', 'sim.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('enable_mask_filter', default_value='true'),
        Node(package='sparse_mapper', executable='lane_filter.py', name='lane_filter_node',
             parameters=[params, {'use_sim_time': True}],
             remappings=[('image', '/zed2i/zed_node/rgb/image_rect_color'), ('mask', '/lane_filter/mask')]),
        Node(package='sparse_mapper', executable='observation_sync', name='observation_sync',
             parameters=[{'use_sim_time': True, 'max_skew_ms': 50.0, 'mask_queue_size': 10,
                          'cloud_queue_size': 10,
                          'enable_mask_filter': ParameterValue(LaunchConfiguration('enable_mask_filter'), value_type=bool),
                          'elevated_min_z': 0.1, 'elevated_max_z': 1.5,
                          'elevated_min_range': 0.75, 'elevated_max_range': 8.0}],
             remappings=[('cloud_in', '/nav/point_cloud'), ('mask_in', '/lane_filter/mask'),
                         ('odom_in', '/odom'),
                         ('cloud_out', '/evaluation/cloud'), ('mask_out', '/evaluation/mask'),
                         ('masked_obstacle_cloud', '/evaluation/masked_obstacle_cloud')]),
    ])
