"""Replay a LiDAR/IMU bag through the Go2 localization and Nav2 pipeline."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, filename, **arguments):
    source = Path(get_package_share_directory(package)) / "launch" / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(source)), launch_arguments=arguments.items()
    )


def check_replay_mode(context):
    if LaunchConfiguration("use_sim_time").perform(context).lower() != "true":
        raise ValueError("The bag replay entry point requires use_sim_time:=true")
    if LaunchConfiguration("motion_enabled").perform(context).lower() != "false":
        raise ValueError("Bag replay supports motion_enabled:=false")


def generate_launch_description():
    root = Path.cwd()
    config = Path(get_package_share_directory("go2_navigation")) / "config"
    sim_time = LaunchConfiguration("use_sim_time")
    recovery = LaunchConfiguration("tracking_recovery")
    return LaunchDescription([
        DeclareLaunchArgument("bag_file", default_value=str(root / "data/go2/t2.db3")),
        DeclareLaunchArgument("relocalization_params", default_value=str(
            root / "src/btc_desc/config/relocalization_t1.yaml"
        )),
        DeclareLaunchArgument("relocalization_icp_rate_hz", default_value=""),
        DeclareLaunchArgument("map_alignment", default_value=str(root / "data/go2/nav_map/alignment.yaml")),
        DeclareLaunchArgument("map_yaml", default_value=""),
        DeclareLaunchArgument("nav2_params", default_value=str(config / "nav2_foxy.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("motion_enabled", default_value="false"),
        DeclareLaunchArgument("replay_rate", default_value="1.0"),
        DeclareLaunchArgument("start_paused", default_value="false"),
        DeclareLaunchArgument("tracking_recovery", default_value="false"),
        DeclareLaunchArgument("simulated_motion", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=check_replay_mode),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        include("prior_map_localization", "localization.launch.py", use_sim_time=sim_time,
                tracking_recovery=recovery),
        GroupAction([
            include("fast_lio", "mapping.launch.py",
                    config_file="mid360_localization.yaml", rviz="false", use_sim_time=sim_time,
                    imu_queue_depth="200", pointcloud_queue_depth="20", tracking_recovery=recovery),
        ]),
        include("btc_desc", "btc_relocalization.launch.py",
                params_file=LaunchConfiguration("relocalization_params"), use_sim_time=sim_time,
                tracking_recovery=recovery, icp_rate_hz=LaunchConfiguration("relocalization_icp_rate_hz")),
        include("go2_navigation", "navigation.launch.py",
                map_alignment=LaunchConfiguration("map_alignment"),
                map_yaml=LaunchConfiguration("map_yaml"),
                nav2_params=LaunchConfiguration("nav2_params"),
                tracking_recovery=recovery, simulated_motion=LaunchConfiguration("simulated_motion"),
                use_sim_time=sim_time, rviz=LaunchConfiguration("rviz")),
        Node(
            package="go2_navigation", executable="replay_with_clock", output="screen",
            parameters=[{
                "bag_file": ParameterValue(LaunchConfiguration("bag_file"), value_type=str),
                "rate": ParameterValue(LaunchConfiguration("replay_rate"), value_type=float),
                "start_paused": ParameterValue(LaunchConfiguration("start_paused"), value_type=bool),
            }],
        ),
    ])
