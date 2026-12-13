"""用 ROS 2 序列化的点云验证字段布局、时间对齐和三个命令入口。"""

from array import array
from contextlib import closing
import sqlite3
import struct

from nav_msgs.msg import Odometry
import numpy as np
import pytest
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage, PointCloud2, PointField

from ros2bag_extract.extract import main_export, main_extract, main_quicktest
from ros2bag_extract.point_cloud2 import parse_point_cloud2


def _field(name, offset, datatype=PointField.FLOAT32):
    return PointField(name=name, offset=offset, datatype=datatype, count=1)


def _cloud():
    # Livox PointCloud2：每点 26 字节，包含附加字段和未对齐的 timestamp。
    points = [(1, 2, 3), (0, 0, 0), (float('nan'), 1, 1), (10, 0, 0)]
    data = b''.join(struct.pack('<ffffBBd', *p, 4, 5, 6, 7) for p in points)
    return PointCloud2(
        height=1, width=len(points), point_step=26, row_step=len(data),
        fields=[_field('x', 0), _field('y', 4), _field('z', 8),
                _field('intensity', 12), _field('tag', 16, PointField.UINT8),
                _field('line', 17, PointField.UINT8), _field('timestamp', 18, PointField.FLOAT64)],
        data=array('B', data))


def test_organized_cloud():
    """字段顺序、偏移、行尾填充和点数据字节序均由消息指定。"""
    rows = [struct.pack('>fhd2xfhd2x4x', 3, 1, 2, 6, 4, 5),
            struct.pack('>fhd2xfhd2x4x', 9, 7, 8, 12, 10, 11)]
    msg = PointCloud2(
        height=2, width=2, point_step=16, row_step=36, is_bigendian=True,
        fields=[_field('y', 6, PointField.FLOAT64), _field('z', 0),
                _field('x', 4, PointField.INT16)],
        data=array('B', b''.join(rows)))
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456
    cloud = parse_point_cloud2(serialize_message(msg))
    assert cloud.stamp_ns == 123000000456
    assert cloud.xyz.dtype == np.float32
    np.testing.assert_array_equal(cloud.xyz, np.arange(1, 13).reshape(4, 3))


def test_empty_cloud():
    cloud = parse_point_cloud2(serialize_message(PointCloud2(height=1, width=0)))
    assert cloud.xyz.shape == (0, 3)


@pytest.mark.parametrize('problem', ['missing', 'count', 'datatype', 'offset', 'row', 'data'])
def test_invalid_layout(problem):
    msg = _cloud()
    if problem == 'missing':
        msg.fields.pop(2)
    elif problem == 'count':
        msg.fields[0].count = 2
    elif problem == 'datatype':
        msg.fields[1].datatype = 99
    elif problem == 'offset':
        msg.fields[2].offset = 25
    elif problem == 'row':
        msg.row_step -= 1
    else:
        msg.data.pop()
    with pytest.raises(ValueError, match='PointCloud2'):
        parse_point_cloud2(serialize_message(msg))


@pytest.fixture
def bag(tmp_path):
    path = tmp_path / 'data.db3'
    with closing(sqlite3.connect(str(path))) as db:
        db.execute('CREATE TABLE topics (id INTEGER, name TEXT, type TEXT)')
        db.execute('CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, '
                   'timestamp INTEGER, data BLOB)')
        db.executemany('INSERT INTO topics VALUES (?, ?, ?)', [
            (1, '/points', 'sensor_msgs/msg/PointCloud2'),
            (2, '/Odometry', 'nav_msgs/msg/Odometry'),
            (3, '/camera/image/compressed', 'sensor_msgs/msg/CompressedImage')])
        cloud = _cloud()
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.0
        image = CompressedImage(format='jpeg', data=array('B', b'\xff\xd8\xff\xff\xd9'))
        for sec in (10, 11):
            for topic, msg in enumerate((cloud, odom, image), start=1):
                msg.header.stamp.sec = sec
                # 点云记录时间晚 100 ms，只有按 header.stamp 匹配才能成功。
                stamp = sec * 10**9 + (10**8 if topic == 1 else 0)
                db.execute('INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)',
                           (topic, stamp, serialize_message(msg)))
        db.commit()
    return path


@pytest.mark.parametrize('command', [main_extract, main_quicktest, main_export])
def test_point_cloud2_commands(bag, tmp_path, command):
    # 旧版在类型检查前就创建了输出目录。
    result = tmp_path / 'data'
    (result / 'velodyne').mkdir(parents=True)
    if command == main_export:
        (result / 'image').mkdir()
    assert command(['--bag', str(bag), '--lidar-topic', '/points', '--max-range', '5',
                    '--out', str(tmp_path)]) == 0
    pcd = (result / 'velodyne' / '000000.pcd').read_bytes()
    assert pcd.split(b'DATA binary\n')[1] == struct.pack('<fff', 1, 2, 3)
    if command == main_export:
        rows = (result / 'index.csv').read_text().splitlines()
        assert rows[1] == '0,10.000000,10.000000,0.000,1'
        assert (result / 'image' / '000001.jpg').read_bytes() == b'\xff\xd8\xff\xff\xd9'
    else:
        assert (result / 'pose.txt').read_text().startswith('10.000000 ')
        if command == main_quicktest:
            assert (tmp_path / 'data_query' / 'pose.txt').read_text().startswith('11.000000 ')


def test_existing_cloud_is_preserved(bag, tmp_path):
    existing = tmp_path / 'data' / 'velodyne' / '000000.pcd'
    existing.parent.mkdir(parents=True)
    existing.write_bytes(b'existing')
    assert main_extract(['--bag', str(bag), '--lidar-topic', '/points',
                         '--out', str(tmp_path)]) == 1
    assert existing.read_bytes() == b'existing'


def test_unsupported_lidar_type(bag, tmp_path, capsys):
    assert main_extract(['--bag', str(bag), '--lidar-topic', '/Odometry',
                         '--out', str(tmp_path)]) == 1
    error = capsys.readouterr().err
    assert 'livox_ros_driver2/msg/CustomMsg' in error
    assert 'sensor_msgs/msg/PointCloud2' in error
    assert not (tmp_path / 'data').exists()
