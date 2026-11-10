"""解析 Livox CustomMsg 的 CDR 字节。

``rclpy.deserialize_message`` 会把每个点构造成 Python 对象（24k 点约 140 ms/帧），
这里直接按 CDR 布局切 numpy 视图，一帧不到 1 ms。

CustomMsg 定义（livox_ros_driver2/msg/CustomMsg.msg）::

    std_msgs/Header header
    uint64 timebase
    uint32 point_num
    uint8  lidar_id
    uint8[3] rsvd
    CustomPoint[] points
"""

# pyright: reportAttributeAccessIssue=false
import struct
from dataclasses import dataclass

import numpy as np

# CDR 封装头：0x0001 表示小端，后两字节是选项（这里恒为 0）
_ENCAPSULATION = b'\x00\x01\x00\x00'
# 每个点占 20 字节：offset_time + xyz + 3 个 uint8，再补 1 字节对齐
_POINT_STRIDE = 20
_POINT_DTYPE = np.dtype([
    ('offset_time', '<u4'),
    ('x', '<f4'),
    ('y', '<f4'),
    ('z', '<f4'),
    ('reflectivity', 'u1'),
    ('tag', 'u1'),
    ('line', 'u1'),
    ('pad', 'u1'),
])


@dataclass
class LivoxCloud:
    """一帧 Livox 点云。"""

    stamp_ns: int
    timebase: int
    lidar_id: int
    xyz: np.ndarray  # (N, 3) float32，lidar 系


def _align(offset, alignment):
    """把绝对下标对齐到 CDR 的 body 基准（封装头之后算起）。"""
    body = offset - 4
    return (body + alignment - 1) // alignment * alignment + 4


def parse_custom_msg(blob):
    """把一帧 CustomMsg 的 CDR 字节解析成 :class:`LivoxCloud`。"""
    if blob[:4] != _ENCAPSULATION:
        raise ValueError('不是小端 CDR 编码，无法解析 CustomMsg')
    offset = 4
    sec, nsec = struct.unpack_from('<iI', blob, offset)
    offset += 8
    frame_id_len = struct.unpack_from('<I', blob, offset)[0]
    offset += 4 + frame_id_len
    offset = _align(offset, 8)  # uint64 timebase
    timebase = struct.unpack_from('<Q', blob, offset)[0]
    offset += 8
    point_num = struct.unpack_from('<I', blob, offset)[0]
    offset += 4
    lidar_id = blob[offset]
    offset += 1 + 3  # uint8[3] rsvd
    offset = _align(offset, 4)  # points 序列的长度前缀
    seq_len = struct.unpack_from('<I', blob, offset)[0]
    offset += 4
    if seq_len != point_num:
        raise ValueError(f'points 长度 {seq_len} 与 point_num {point_num} 不一致')
    needed = offset + seq_len * _POINT_STRIDE
    if len(blob) < needed:
        # CDR 里最后一个点的尾部对齐字节可能被省略
        blob = blob + bytes(needed - len(blob))
    points = np.frombuffer(blob, dtype=_POINT_DTYPE, count=point_num, offset=offset)
    xyz = np.empty((point_num, 3), dtype=np.float32)
    xyz[:, 0] = points['x']
    xyz[:, 1] = points['y']
    xyz[:, 2] = points['z']
    return LivoxCloud(
        stamp_ns=sec * 1_000_000_000 + nsec,
        timebase=int(timebase),
        lidar_id=int(lidar_id),
        xyz=xyz,
    )
