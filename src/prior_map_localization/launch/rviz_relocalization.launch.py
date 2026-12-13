from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    config = Path(get_package_share_directory('prior_map_localization')) / 'config'
    with (config / 'localization.yaml').open(encoding='utf-8') as file:
        localization = yaml.safe_load(file)['prior_map_localization_node']['ros__parameters']

    return LaunchDescription([
        Node(
            package='prior_map_localization',
            executable='prior_map_display',
            parameters=[{
                'prior_map_path': localization['prior_map_path'],
                'map_frame': localization['map_frame'],
            }],
            output='screen',
            on_exit=[Shutdown()],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(config / 'relocalization.rviz'), '-f', localization['map_frame']],
            output={'both': 'log'},
            on_exit=[Shutdown()],
        ),
    ])
