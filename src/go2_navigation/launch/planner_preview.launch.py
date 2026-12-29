"""Show one recorded robot pose and request global plans through Foxy RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go2_navigation.planner_preview_scene import MAP_FRAME, load_preview_scene


def start_preview(context):
    config = Path(get_package_share_directory("go2_navigation")) / "config"
    alignment = LaunchConfiguration("map_alignment").perform(context)
    snapshot = LaunchConfiguration("snapshot").perform(context)
    scene = load_preview_scene(alignment, snapshot)
    clock = {"use_sim_time": False}
    return [
        Node(
            package="go2_navigation", executable="planner_preview", output="screen",
            parameters=[clock, {"map_alignment": alignment, "snapshot": snapshot}],
        ),
        Node(
            package="nav2_map_server", executable="map_server", name="map_server", output="screen",
            parameters=[clock, {"yaml_filename": str(scene.map_yaml),
                               "frame_id": MAP_FRAME, "topic_name": "/map"}],
        ),
        Node(
            package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
            parameters=[str(config / "planner_preview_nav2.yaml")],
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_planner_preview", output="screen",
            parameters=[clock, {"autostart": True, "node_names": ["map_server", "planner_server"]}],
        ),
        Node(
            package="rviz2", executable="rviz2", name="rviz2", output="screen",
            arguments=["-d", str(config / "planner_preview.rviz")],
            parameters=[clock], condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]


def generate_launch_description():
    config = Path(get_package_share_directory("go2_navigation")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("map_alignment", default_value=str(Path.cwd() / "data/go2/nav_map_patched/alignment.yaml")),
        DeclareLaunchArgument("snapshot", default_value=str(config / "planner_preview_pose.yaml")),
        DeclareLaunchArgument("rviz", default_value="true"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        OpaqueFunction(function=start_preview),
    ])
