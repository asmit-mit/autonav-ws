from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('sparse_mapper'), 'config', 'sim.yaml'])
    observations = PathJoinSubstitution([FindPackageShare('sparse_mapper'), 'launch', 'observations.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('enable_mask_filter', default_value='true'),
        DeclareLaunchArgument('average_per_cell', default_value='false'),
        DeclareLaunchArgument('enable_relocation', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(observations),
                                 launch_arguments={'enable_mask_filter': LaunchConfiguration('enable_mask_filter')}.items()),
        Node(package='sparse_mapper', executable='mapper_node',
             name='mapper_node', parameters=[params, {
                 'average_per_cell': ParameterValue(LaunchConfiguration('average_per_cell'), value_type=bool),
                 'enable_relocation': ParameterValue(LaunchConfiguration('enable_relocation'), value_type=bool)}],
             remappings=[('cloud', '/evaluation/cloud'), ('odom', '/odom'),
                         ('mask', '/evaluation/mask'),
                         ('map_modify', '/nav/needs_modify'),
                         ('map', '/nav/global_map')]),
    ])
