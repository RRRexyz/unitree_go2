import os

from launch import LaunchDescription
from launch_ros.actions import Node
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
        output='screen',
        parameters=[config_path]
    )

    return LaunchDescription([
        prior_map_localization_node
    ])