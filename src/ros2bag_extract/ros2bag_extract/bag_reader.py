"""只读打开 ROS 2 sqlite3 bag，不依赖 rosbag2_py / metadata.yaml。

ROS 2 的 sqlite3 存储把消息放在 messages 表里：
``(id, topic_id, timestamp, data)``，timestamp 是纳秒时间戳（记录时刻），
data 是 CDR 序列化后的消息字节。
"""

import sqlite3
from pathlib import Path


class BagReader:
    """一个只读的 bag 句柄。

    参数可以是 ``.db3`` 文件，也可以是包含单个 ``.db3`` 的目录。
    """

    def __init__(self, uri):
        path = Path(uri).expanduser()
        if path.is_dir():
            db_files = sorted(path.glob('*.db3'))
            if not db_files:
                raise FileNotFoundError(f'目录里没有 .db3 文件：{path}')
            if len(db_files) > 1:
                raise ValueError(f'目录里有多个 .db3，暂不支持自动拆分：{path}')
            path = db_files[0]
        if not path.is_file():
            raise FileNotFoundError(f'找不到 bag 文件：{path}')
        self.path = path
        self._con = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
        self._topics = {}
        for topic_id, name, type_name in self._con.execute(
                'SELECT id, name, type FROM topics'):
            self._topics[name] = (int(topic_id), type_name)

    @property
    def topics(self):
        """话题名到 (topic_id, 消息类型) 的映射。"""
        return dict(self._topics)

    def has_topic(self, name):
        """判断 bag 里是否有这个话题。"""
        return name in self._topics

    def type_of(self, name):
        """返回话题的消息类型字符串，如 ``livox_ros_driver2/msg/CustomMsg``。"""
        return self._topic_id_and_type(name)[1]

    def serialization_format(self, name):
        """返回话题记录时使用的序列化格式。"""
        topic_id = self._topic_id_and_type(name)[0]
        return self._con.execute(
            'SELECT serialization_format FROM topics WHERE id=?', (topic_id,)).fetchone()[0]

    def count(self, name):
        """返回话题的消息条数。"""
        topic_id = self._topic_id_and_type(name)[0]
        row = self._con.execute(
            'SELECT COUNT(*) FROM messages WHERE topic_id=?', (topic_id,)).fetchone()
        return int(row[0])

    def iter_messages(self, name):
        """按时间顺序迭代 ``(timestamp_ns, blob)``。"""
        topic_id = self._topic_id_and_type(name)[0]
        cursor = self._con.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topic_id,))
        for timestamp, data in cursor:
            yield int(timestamp), data

    def iter_index(self, name):
        """按时间顺序迭代 ``(message_id, timestamp_ns)``，不读消息内容。

        只扫描索引列的整数，适合先建时间索引、再按需 ``fetch()`` 取个别消息，
        避免把整路大数据（比如几 GB 的压缩图像）都读进内存。
        """
        topic_id = self._topic_id_and_type(name)[0]
        cursor = self._con.execute(
            'SELECT id, timestamp FROM messages WHERE topic_id=? '
            'ORDER BY timestamp, id', (topic_id,))
        for message_id, timestamp in cursor:
            yield int(message_id), int(timestamp)

    def fetch(self, message_id):
        """按 ``messages.id`` 取回一条消息的原始字节。"""
        row = self._con.execute(
            'SELECT data FROM messages WHERE id=?', (int(message_id),)).fetchone()
        if row is None:
            raise KeyError(f'bag 里没有 id={message_id} 的消息')
        return row[0]

    def close(self):
        """关闭底层连接。"""
        self._con.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _topic_id_and_type(self, name):
        if name not in self._topics:
            raise KeyError(f'bag 里没有话题 {name}，现有话题：{sorted(self._topics)}')
        return self._topics[name]
