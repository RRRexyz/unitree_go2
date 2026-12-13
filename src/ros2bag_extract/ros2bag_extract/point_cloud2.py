"""从 sensor_msgs/PointCloud2 的 CDR 消息中读取时间戳和 XYZ。"""

from dataclasses import dataclass

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, PointField


_FIELD_TYPES = {
    PointField.INT8: 'i1',
    PointField.UINT8: 'u1',
    PointField.INT16: 'i2',
    PointField.UINT16: 'u2',
    PointField.INT32: 'i4',
    PointField.UINT32: 'u4',
    PointField.FLOAT32: 'f4',
    PointField.FLOAT64: 'f8',
}


@dataclass
class PointCloud:
    """一帧点云，坐标保持在消息原始坐标系中。"""

    stamp_ns: int
    xyz: np.ndarray  # (N, 3) float32


def parse_point_cloud2(blob):
    """反序列化 PointCloud2，按字段描述批量读取坐标。"""
    try:
        msg = deserialize_message(blob, PointCloud2)
    except RuntimeError as error:
        raise ValueError(f'PointCloud2 反序列化失败：{error}') from error

    stamp = msg.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if not msg.width or not msg.height:
        return PointCloud(stamp_ns, np.empty((0, 3), dtype=np.float32))
    if not msg.point_step or msg.row_step < msg.width * msg.point_step:
        raise ValueError('PointCloud2 的 point_step 或 row_step 与点云宽度不符')
    if len(msg.data) != msg.row_step * msg.height:
        raise ValueError('PointCloud2 的 data 长度与 row_step * height 不符')

    fields = {field.name: field for field in msg.fields}
    byte_order = '>' if msg.is_bigendian else '<'
    xyz = np.empty((msg.height, msg.width, 3), dtype=np.float32)
    for column, name in enumerate('xyz'):
        field = fields.get(name)
        if field is None:
            raise ValueError(f'PointCloud2 缺少坐标字段 {name}')
        if field.count != 1 or field.datatype not in _FIELD_TYPES:
            raise ValueError(f'PointCloud2 坐标字段 {name} 必须是数值标量，'
                             f'datatype={field.datatype}, count={field.count}')
        dtype = np.dtype(byte_order + _FIELD_TYPES[field.datatype])
        if field.offset + dtype.itemsize > msg.point_step:
            raise ValueError(f'PointCloud2 坐标字段 {name} 超出 point_step')
        # 每个坐标单独建视图，跳过附加字段和每行末尾的填充字节。
        xyz[:, :, column] = np.ndarray(
            (msg.height, msg.width), dtype=dtype, buffer=msg.data,
            offset=field.offset, strides=(msg.row_step, msg.point_step))
    return PointCloud(stamp_ns, xyz.reshape(-1, 3))
