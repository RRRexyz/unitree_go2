"""位姿工具：读外参、读里程计、四元数与时间戳匹配。"""

# pyright: reportAttributeAccessIssue=false
import math
from pathlib import Path

import numpy as np
import yaml

from .bag_reader import BagReader

# FAST-LIO2 官方 config/mid360.yaml 里给的 lidar->IMU 外参，作为没给 --extrinsic
# 时的默认值：点云按 p_imu = R * p_lidar + T 变换，与 FAST-LIO 的
# p_global = rot_i * (offset_R_L_I * p_lidar + offset_T_L_I) + pos_i 同向。
MID360_EXTRINSIC_R = np.array([[1.0, 0.0, 0.0],
                               [0.0, 1.0, 0.0],
                               [0.0, 0.0, 1.0]])
MID360_EXTRINSIC_T = np.array([-0.011, -0.02329, 0.04412])


def default_extrinsic():
    """返回 MID360 典型外参 ``(R_i_l, t_i_l)`` 的副本。"""
    return MID360_EXTRINSIC_R.copy(), MID360_EXTRINSIC_T.copy()


def load_extrinsic(path):
    """从 yaml 读 lidar 到 IMU 的外参 ``(R_i_l, t_i_l)``。

    支持三种写法，外参块放在哪一层都能找到：

    * ``campus.yaml``：``li_extrinsic: {R_i_l: [[...]], t_i_l: [...]}``
    * FAST-LIO 扁平写法：``extrinsic_R: [9 个数]``、``extrinsic_T: [3 个数]``
    * FAST-LIO 原始配置：上面两组键嵌在 ``/**/mapping: ros__parameters:`` 下
      （如 ``config/mid360.yaml``）
    """
    with open(Path(path).expanduser(), 'r', encoding='utf-8') as file:
        data = yaml.safe_load(file) or {}
    block = _find_extrinsic_block(path, data)
    if 'li_extrinsic' in block:
        inner = block['li_extrinsic'] or {}
        rotation = np.asarray(inner['R_i_l'], dtype=np.float64)
        translation = np.asarray(inner['t_i_l'], dtype=np.float64).reshape(3)
    else:
        rotation = np.asarray(block['extrinsic_R'], dtype=np.float64).reshape(3, 3)
        translation = np.asarray(block['extrinsic_T'], dtype=np.float64).reshape(3)
    if rotation.shape != (3, 3):
        raise ValueError(f'{path} 的外参旋转不是 3x3：{rotation.shape}')
    return rotation, translation


def _find_extrinsic_block(path, data):
    """递归找出唯一的外参块，找不到或有多个候选就报错。"""
    blocks = list(_iter_extrinsic_blocks(data))
    if not blocks:
        raise KeyError(f'{path} 里找不到 li_extrinsic 或 extrinsic_R/extrinsic_T')
    if len(blocks) > 1:
        where = '、'.join('.'.join(keys) or '<顶层>' for keys, _ in blocks)
        raise ValueError(f'{path} 里有 {len(blocks)} 处外参（{where}），'
                         '请只留一处，或换成单独的扁平 yaml')
    return blocks[0][1]


def _iter_extrinsic_blocks(node, prefix=()):
    """深度优先遍历 yaml，产出 ``(键路径, 外参块)``。"""
    if isinstance(node, dict):
        if 'li_extrinsic' in node or ('extrinsic_R' in node and 'extrinsic_T' in node):
            yield prefix, node
            return
        for key, value in node.items():
            yield from _iter_extrinsic_blocks(value, prefix + (str(key),))
    elif isinstance(node, list):
        for index, value in enumerate(node):
            yield from _iter_extrinsic_blocks(value, prefix + (f'[{index}]',))


def load_odometry(bag_uri, topic):
    """读 odom 话题，返回 ``(stamp_ns, xyz, quat_xyzw)``，按时间排序。

    时间戳取 header.stamp；少数 bag 的 header 没填，则退回 bag 的记录时刻。
    """
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    stamps, positions, quaternions = [], [], []
    with BagReader(bag_uri) as bag:
        type_name = bag.type_of(topic)
        if type_name != 'nav_msgs/msg/Odometry':
            raise ValueError(f'话题 {topic} 的类型是 {type_name}，不是 nav_msgs/msg/Odometry')
        for bag_stamp, blob in bag.iter_messages(topic):
            msg = deserialize_message(blob, Odometry)
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if stamp_ns == 0:
                stamp_ns = bag_stamp
            position = msg.pose.pose.position
            orientation = msg.pose.pose.orientation
            stamps.append(stamp_ns)
            positions.append((position.x, position.y, position.z))
            quaternions.append(normalize_quat(
                (orientation.x, orientation.y, orientation.z, orientation.w)))
    if not stamps:
        raise ValueError(f'话题 {topic} 里没有消息')
    stamps = np.asarray(stamps, dtype=np.int64)
    order = np.argsort(stamps, kind='stable')
    return (stamps[order],
            np.asarray(positions, dtype=np.float64)[order],
            np.asarray(quaternions, dtype=np.float64)[order])


def nearest_index(stamps, stamp):
    """返回有序时间戳数组里离 ``stamp`` 最近的下标，空数组返回 -1。"""
    count = len(stamps)
    if count == 0:
        return -1
    index = int(np.searchsorted(stamps, stamp))
    if index <= 0:
        return 0
    if index >= count:
        return count - 1
    before = stamps[index - 1]
    after = stamps[index]
    return index - 1 if stamp - before <= after - stamp else index


def normalize_quat(quaternion):
    """归一化四元数 ``(x, y, z, w)``，零四元数退化为单位四元数。"""
    quaternion = np.asarray(quaternion, dtype=np.float64)
    norm = np.linalg.norm(quaternion)
    if norm < 1e-9:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return quaternion / norm


def quat_multiply(lhs, rhs):
    """四元数乘法，参数顺序都是 ``(x, y, z, w)``。"""
    ax, ay, az, aw = lhs
    bx, by, bz, bw = rhs
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_to_matrix(quaternion):
    """四元数 ``(x, y, z, w)`` 转 3x3 旋转矩阵。"""
    x, y, z, w = normalize_quat(quaternion)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_from_matrix(rotation):
    """3x3 旋转矩阵转四元数 ``(x, y, z, w)``。"""
    rotation = np.asarray(rotation, dtype=np.float64)
    trace = rotation[0, 0] + rotation[1, 1] + rotation[2, 2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quaternion = np.array([
            (rotation[2, 1] - rotation[1, 2]) / scale,
            (rotation[0, 2] - rotation[2, 0]) / scale,
            (rotation[1, 0] - rotation[0, 1]) / scale,
            0.25 * scale,
        ])
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        quaternion = np.array([
            0.25 * scale,
            (rotation[0, 1] + rotation[1, 0]) / scale,
            (rotation[0, 2] + rotation[2, 0]) / scale,
            (rotation[2, 1] - rotation[1, 2]) / scale,
        ])
    elif rotation[1, 1] > rotation[2, 2]:
        scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        quaternion = np.array([
            (rotation[0, 1] + rotation[1, 0]) / scale,
            0.25 * scale,
            (rotation[1, 2] + rotation[2, 1]) / scale,
            (rotation[0, 2] - rotation[2, 0]) / scale,
        ])
    else:
        scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        quaternion = np.array([
            (rotation[0, 2] + rotation[2, 0]) / scale,
            (rotation[1, 2] + rotation[2, 1]) / scale,
            0.25 * scale,
            (rotation[1, 0] - rotation[0, 1]) / scale,
        ])
    return normalize_quat(quaternion)
