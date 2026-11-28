from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('sparse_mapper'), 'config', 'sim.yaml'])
    return LaunchDescription([
        Node(package='sparse_mapper', executable='lane_filter.py',
             name='lane_filter_node', parameters=[params, {'use_sim_time': True}],
             remappings=[('image', '/zed2i/zed_node/rgb/image_rect_color'),
                         ('mask', '/lane_filter/mask')]),
        Node(package='sparse_mapper', executable='mapper_node',
             name='mapper_node', parameters=[params],
             remappings=[('cloud', '/nav/point_cloud'), ('odom', '/odom'),
                         ('mask', '/lane_filter/mask'),
                         ('map_modify', '/nav/needs_modify'),
                         ('map', '/nav/global_map')]),
    ])
