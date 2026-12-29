from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_node(context):
    parameters = {
        'setting_path': ParameterValue(LaunchConfiguration('setting_path'), value_type=str),
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        'tracking_recovery': ParameterValue(LaunchConfiguration('tracking_recovery'), value_type=bool),
    }
    for name, value_type in (
        ('btc_db_file', str), ('map_pcd_file', str), ('dry_run', bool), ('method', int), ('icp_rate_hz', float),
    ):
        argument = LaunchConfiguration(name)
        if argument.perform(context):
            parameters[name] = ParameterValue(argument, value_type=value_type)
    return [Node(
        package='btc_desc',
        executable='btc_relocalization_node',
        name='btc_relocalization_node',
        # Foxy gives node-specific YAML keys precedence over wildcard overrides.
        namespace='/',
        parameters=[LaunchConfiguration('params_file'), parameters],
        output='screen',
    )]


def generate_launch_description():
    config = Path(get_package_share_directory('btc_desc')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(config / 'relocalization.yaml')),
        DeclareLaunchArgument('setting_path', default_value=str(config / 'config_outdoor.yaml')),
        DeclareLaunchArgument('btc_db_file', default_value='', description='Override the YAML database path'),
        DeclareLaunchArgument('map_pcd_file', default_value='', description='Override the YAML map path'),
        DeclareLaunchArgument('dry_run', default_value='', description='Override the YAML dry_run setting'),
        DeclareLaunchArgument('method', default_value='', description='Override the YAML method (4 or 5)'),
        DeclareLaunchArgument('icp_rate_hz', default_value='', description='Override the rate of ICP submissions'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('tracking_recovery', default_value='false'),
        OpaqueFunction(function=start_node),
    ])
