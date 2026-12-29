"""Load the aligned map and start Foxy Nav2 when navigation inputs are ready."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

from go2_navigation.map_io import read_aligned_grid


def start_navigation(context):
    launch_dir = Path(get_package_share_directory("go2_navigation")) / "launch"
    config_dir = launch_dir.parent / "config"
    alignment_file = Path(LaunchConfiguration("map_alignment").perform(context)).resolve()
    _, _, alignment = read_aligned_grid(alignment_file)
    aligned_yaml = (alignment_file.parent / alignment["map_grid"]["yaml"]).resolve()
    requested_yaml = LaunchConfiguration("map_yaml").perform(context)
    if requested_yaml and Path(requested_yaml).resolve() != aligned_yaml:
        raise ValueError("map_yaml must refer to the verified map in map_alignment")

    use_sim_time = LaunchConfiguration("use_sim_time")
    time_params = {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}
    recovery = LaunchConfiguration("tracking_recovery")
    simulated_motion = LaunchConfiguration("simulated_motion")
    simulation = simulated_motion.perform(context).lower() == "true"
    if simulation and (use_sim_time.perform(context).lower() != "true" or recovery.perform(context).lower() != "true"):
        raise ValueError("Simulated motion requires the recovery pipeline and the replay clock")
    prior_map = LaunchConfiguration("prior_map_pcd")
    show_rviz = IfCondition(LaunchConfiguration("rviz"))
    upstream = Path(get_package_share_directory("nav2_bringup")) / "launch/navigation_launch.py"
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / "nav_adapter.launch.py")),
            launch_arguments={
                "map_alignment": str(alignment_file),
                "adapter_params": LaunchConfiguration("adapter_params"),
                "prior_map_pcd": prior_map,
                "use_sim_time": use_sim_time,
                "tracking_recovery": recovery,
                "preview_map": "false",
            }.items(),
        ),
        Node(
            package="nav2_map_server", executable="map_server", name="map_server", output="screen",
            parameters=[time_params, {
                "yaml_filename": str(aligned_yaml), "frame_id": "map_nav", "topic_name": "/map",
            }],
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_map", output="screen",
            parameters=[time_params, {"autostart": False, "node_names": ["map_server"]}],
        ),
        GroupAction([
            SetRemap(src="cmd_vel", dst="/cmd_vel_nav"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(upstream)),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "autostart": "false",
                    "params_file": LaunchConfiguration("nav2_params"),
                    "default_bt_xml_filename": str(config_dir / "navigate_flat.xml"),
                    "map_subscribe_transient_local": "true",
                }.items(),
            ),
        ]),
        Node(
            package="go2_navigation", executable="navigation_gate", output="screen",
            parameters=[time_params, {"replay_mode": ParameterValue(use_sim_time, value_type=bool),
                                      "tracking_recovery": ParameterValue(recovery, value_type=bool)}],
        ),
        Node(
            package="prior_map_localization", executable="prior_map_display", output="screen",
            parameters=[time_params, {"prior_map_path": ParameterValue(prior_map, value_type=str)}],
            condition=show_rviz,
        ),
        Node(
            package="rviz2", executable="rviz2",
            arguments=["-d", str(config_dir / "navigation.rviz")],
            parameters=[time_params], condition=show_rviz,
        ),
    ]
    if simulation:
        actions.insert(0, SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"))
        actions.extend([
            Node(package="go2_navigation", executable="nav_supervisor", parameters=[time_params], output="screen"),
            Node(package="go2_navigation", executable="mock_motion_receiver", parameters=[time_params], output="screen"),
        ])
    return actions


def generate_launch_description():
    config = Path(get_package_share_directory("go2_navigation")) / "config"
    root = Path.cwd()
    return LaunchDescription([
        DeclareLaunchArgument("map_alignment", default_value=str(root / "data/go2/nav_map/alignment.yaml")),
        DeclareLaunchArgument("map_yaml", default_value="", description="Defaults to the aligned map YAML"),
        DeclareLaunchArgument("prior_map_pcd", default_value=str(root / "src/FAST_LIO/PCD/map.pcd")),
        DeclareLaunchArgument("adapter_params", default_value=str(config / "adapter.yaml")),
        DeclareLaunchArgument("nav2_params", default_value=str(config / "nav2_foxy.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("tracking_recovery", default_value="false"),
        DeclareLaunchArgument("simulated_motion", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=start_navigation),
    ])
