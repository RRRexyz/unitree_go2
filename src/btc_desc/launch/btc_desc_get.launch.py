"""启动 BTC 描述子提取节点（建库阶段）。

建库流程：读取位姿文件 + 逐帧 PCD，提取 BTC 描述子并落盘成 btc_db.bin。

用法：
    ros2 launch btc_desc btc_desc_get.launch.py
    ros2 launch btc_desc btc_desc_get.launch.py data_root:=/path/to/btc_input
    ros2 launch btc_desc btc_desc_get.launch.py data_root:=/path/to/btc_input force_rebuild:=true

data_root 下按约定组织数据集：
    <data_root>/campus1/velodyne/*.pcd   建图序列的点云
    <data_root>/campus1/pose.txt         建图序列的位姿
    <data_root>/campus1/btc_db.bin       描述子数据库（由本节点生成）
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('btc_desc')

    data_root = LaunchConfiguration('data_root')
    # force_rebuild 是布尔参数，必须用 ParameterValue 声明类型：
    # 直接用 LaunchConfiguration 的话，Foxy 会把它当成字符串传给节点，
    # 与 declare_parameter<bool> 的类型不匹配。
    force_rebuild = ParameterValue(LaunchConfiguration('force_rebuild'), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument(
            'data_root',
            default_value='/home/rex/project/rosbag_extract/btc_input',
            description='数据集根目录，下面按 <序列名>/velodyne、<序列名>/pose.txt 组织',
        ),
        DeclareLaunchArgument(
            'force_rebuild',
            default_value='false',
            description='描述子数据库已存在时是否丢弃重新提取',
        ),
        # 统一日志格式。Foxy 的 rcutils 不支持 ROS1 那种日期时间格式，
        # {time} 只能是浮点秒数（可用 {time:.3f} 控制精度）。
        SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT', '[{severity}] [{time}] [{name}]: {message}'),
        Node(
            package='btc_desc',
            executable='btc_desc_get_node',
            name='btc_desc_get',
            output='screen',
            parameters=[{
                'cloud_overlap_thr': 0.5,
                'setting_path': os.path.join(pkg_share, 'config', 'config_outdoor.yaml'),
                'pcds_dir': PathJoinSubstitution([data_root, 'campus1', 'velodyne']),
                'pose_file': PathJoinSubstitution([data_root, 'campus1', 'pose.txt']),
                'btc_db_file': PathJoinSubstitution([data_root, 'campus1', 'btc_db.bin']),
                'force_rebuild': force_rebuild,
            }],
        ),
    ])
