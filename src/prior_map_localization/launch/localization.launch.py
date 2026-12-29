import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    config_path = os.path.join(
        get_package_share_directory('prior_map_localization'),
        'config',
        'localization.yaml'
    )

    prior_map_localization_node = Node(
        package='prior_map_localization',
        executable='prior_map_localization_node',
        name='prior_map_localization_node',
        namespace='/',
        output='screen',
        parameters=[config_path, {
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'tracking_recovery': ParameterValue(LaunchConfiguration('tracking_recovery'), value_type=bool),
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('tracking_recovery', default_value='false'),
        prior_map_localization_node
    ])
