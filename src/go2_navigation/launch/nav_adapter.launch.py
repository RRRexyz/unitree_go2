from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('go2_navigation')) / 'config'
    root = Path.cwd()
    alignment = LaunchConfiguration('map_alignment')
    return LaunchDescription([
        DeclareLaunchArgument('map_alignment', default_value=str(root / 'data/go2/nav_map/alignment.yaml')),
        DeclareLaunchArgument('prior_map_pcd', default_value=str(root / 'src/FAST_LIO/PCD/map.pcd')),
        DeclareLaunchArgument('adapter_params', default_value=str(config / 'adapter.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('tracking_recovery', default_value='false'),
        DeclareLaunchArgument('preview_map', default_value='false', description='Publish the Stage B occupancy grid preview'),
        Node(
            package='go2_navigation', executable='nav_adapter', name='nav_adapter', output='screen',
            parameters=[LaunchConfiguration('adapter_params'), {
                'alignment_file': ParameterValue(alignment, value_type=str),
                'prior_map_pcd': ParameterValue(LaunchConfiguration('prior_map_pcd'), value_type=str),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'tracking_recovery': ParameterValue(LaunchConfiguration('tracking_recovery'), value_type=bool),
            }],
        ),
        Node(
            package='go2_navigation', executable='nav_map_preview', name='nav_map_preview', output='screen',
            condition=IfCondition(LaunchConfiguration('preview_map')),
            parameters=[{'alignment_file': ParameterValue(alignment, value_type=str),
                         'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
        ),
    ])
