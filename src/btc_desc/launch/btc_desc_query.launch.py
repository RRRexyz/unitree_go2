"""启动 BTC 描述子回环查询节点。

查询流程：加载建图阶段生成的描述子数据库，逐帧提取新序列的描述子并在库里检索回环，
结果写到 CSV。

用法：
    ros2 launch btc_desc btc_desc_query.launch.py
    ros2 launch btc_desc btc_desc_query.launch.py data_root:=/path/to/btc_input
    # 查询帧没有位姿（当重定位粗匹配用）：按点云序号推导帧数、一律用恒等位姿，
    # 此时输出的 tx ty tz yaw 就是查询帧在 map 系下的位姿
    ros2 launch btc_desc btc_desc_query.launch.py no_pose:=true
    # 跨序列重定位（查询帧和建库不共享时间轴）时关掉帧号差过滤：
    ros2 launch btc_desc btc_desc_query.launch.py no_pose:=true skip_near_num:=0

data_root 下按约定组织数据集：
    <data_root>/campus1_db/btc_db.bin        建图阶段生成的描述子数据库（可用 btc_desc_get 建）
    <data_root>/campus1_query/velodyne/*.pcd 待查询序列的点云
    <data_root>/campus1_query/pose.txt       待查询序列的位姿
    <data_root>/campus1_query/loop_result.csv 回环结果（由本节点生成）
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
    no_pose = LaunchConfiguration('no_pose')
    skip_near_num = LaunchConfiguration('skip_near_num')

    return LaunchDescription([
        DeclareLaunchArgument(
            'data_root',
            default_value='/home/rex/project/rosbag_extract/btc_input',
            description='数据集根目录，下面按 <序列名>_db、<序列名>_query 组织',
        ),
        DeclareLaunchArgument(
            'no_pose',
            default_value='true',
            description='查询帧没有位姿时置为 true：按点云最大序号推导帧数并用恒等位姿，忽略 query_pose_file',
        ),
        DeclareLaunchArgument(
            'skip_near_num',
            default_value='-1',
            description='候选过滤的帧号间隔，-1 表示沿用算法参数文件；跨序列重定位时置 0 关掉过滤',
        ),
        SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT', '[{severity}] [{time}] [{name}]: {message}'),
        Node(
            package='btc_desc',
            executable='btc_desc_query_node',
            name='btc_desc_query',
            output='screen',
            parameters=[{
                'setting_path': os.path.join(pkg_share, 'config', 'config_outdoor.yaml'),
                'btc_db_file': PathJoinSubstitution([data_root, 'campus1_db', 'btc_db.bin']),
                'query_pcds_dir': PathJoinSubstitution([data_root, 'campus1_query', 'velodyne']),
                'query_pose_file': PathJoinSubstitution([data_root, 'campus1_query', 'pose.txt']),
                'output_csv': PathJoinSubstitution([data_root, 'campus1_query', 'loop_result.csv']),
                'no_pose': ParameterValue(no_pose, value_type=bool),
                'skip_near_num': ParameterValue(skip_near_num, value_type=int),
            }],
        ),
    ])
