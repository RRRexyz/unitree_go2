"""Run the Stage D localization and simulated motion pipeline in an isolated ROS domain."""

from pathlib import Path

from typing import Dict, Union

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory("go2_navigation"))
    root = Path.cwd()
    defaults = {
        "bag_file": str(root / "data/go2/t1.db3"),
        "map_alignment": str(root / "data/go2/nav_map_patched/alignment.yaml"),
        "replay_rate": "1.0",
        "relocalization_icp_rate_hz": "3.0",
        "start_paused": "false",
        "rviz": "false",
    }
    arguments: Dict[str, Union[LaunchConfiguration, str]] = {
        key: LaunchConfiguration(key) for key in defaults
    }
    arguments.update(tracking_recovery="true", simulated_motion="true", use_sim_time="true", motion_enabled="false")
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/navigation_replay.launch.py")),
            launch_arguments=arguments.items(),
        ),
    ])
