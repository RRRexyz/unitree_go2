#!/usr/bin/env python3
"""Build a stationary t1 replay with separate LiDAR, IMU and simultaneous outages."""

import argparse
import json
from pathlib import Path
import sqlite3
import tempfile

import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, PointCloud2, PointField

from ros2bag_extract.bag_reader import BagReader


NANOSECONDS = 10**9
DURATION_S = 84
TOPICS = {"/livox/lidar": PointCloud2, "/livox/imu": Imu}
FAULTS = (
    (15.0, 15.45, ("/livox/lidar",)),
    (31.0, 31.16, ("/livox/imu",)),
    (48.0, 51.2, tuple(TOPICS)),
)


def ns(stamp):
    return stamp.sec * NANOSECONDS + stamp.nanosec


def stationary_source(path):
    lidar, imu = [], []
    with BagReader(path) as bag:
        first = deserialize_message(next(bag.iter_messages("/livox/lidar"))[1], PointCloud2)
        outline = ns(first.header.stamp)
        stop = None
        for storage, raw in bag.iter_messages("/livox/lidar"):
            msg = deserialize_message(raw, PointCloud2)
            stamp = ns(msg.header.stamp)
            if stamp < outline + 4_600_000_000:
                continue
            if stamp >= outline + 9_050_000_000:
                stop = stamp
                break
            lidar.append((storage, stamp, msg))
        assert len(lidar) >= 40 and stop is not None
        start = lidar[0][1]
        for storage, raw in bag.iter_messages("/livox/imu"):
            msg = deserialize_message(raw, Imu)
            stamp = ns(msg.header.stamp)
            if start <= stamp < stop:
                imu.append((storage, stamp, msg))
            elif stamp >= stop:
                break
        assert len(imu) >= 800
    return dict(zip(TOPICS, (lidar, imu))), stop - start


def point_times(msg, data):
    field = next(f for f in msg.fields if f.name == "timestamp")
    assert field.datatype == PointField.FLOAT64 and field.count == 1
    return np.ndarray(
        (msg.height, msg.width), dtype=">f8" if msg.is_bigendian else "<f8",
        buffer=data, offset=field.offset, strides=(msg.row_step, msg.point_step),
    )


def make(source, destination):
    source_data, period = stationary_source(source)
    first = min(items[0][0] for items in source_data.values())
    specs = []
    skipped = {topic: 0 for topic in TOPICS}
    for cycle in range(DURATION_S * NANOSECONDS // period + 1):
        offset = cycle * period
        for index, topic in enumerate(TOPICS, 1):
            for storage, stamp, msg in source_data[topic]:
                elapsed = (storage + offset - first) / NANOSECONDS
                if elapsed >= DURATION_S:
                    continue
                if any(start <= elapsed < end and topic in streams for start, end, streams in FAULTS):
                    skipped[topic] += 1
                    continue
                specs.append((storage + offset, index, stamp, offset, msg))
    specs.sort(key=lambda item: (item[0], item[1]))
    intervals, counts = {}, {}
    for index, topic in enumerate(TOPICS, 1):
        stamps = [stamp + offset for _, stream, stamp, offset, _ in specs if stream == index]
        counts[topic] = len(stamps)
        limit = 0.30 if topic == "/livox/lidar" else 0.05
        assert all(left < right for left, right in zip(stamps, stamps[1:]))
        intervals[topic] = [
            {"left_header_ns": left, "right_header_ns": right, "gap_s": (right - left) / NANOSECONDS}
            for left, right in zip(stamps, stamps[1:]) if right - left > limit * NANOSECONDS
        ]
        assert len(intervals[topic]) == 2, (topic, intervals[topic])

    clouds = {id(msg): point_times(msg, msg.data).copy() for _, _, msg in source_data["/livox/lidar"]}
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        raise FileExistsError(destination)
    with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
        database = Path(temp) / destination.name
        with sqlite3.connect(str(database)) as db:
            db.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT)")
            db.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
            db.executemany("INSERT INTO topics VALUES (?, ?, ?, 'cdr')",
                           [(i, topic, "sensor_msgs/msg/" + kind.__name__)
                            for i, (topic, kind) in enumerate(TOPICS.items(), 1)])
            for storage, stream, stamp, offset, msg in specs:
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp + offset, NANOSECONDS)
                if stream == 1:
                    payload = bytearray(msg.data)
                    point_times(msg, payload)[...] = clouds[id(msg)] + offset
                    msg.data = payload
                db.execute("INSERT INTO messages(topic_id,timestamp,data) VALUES (?,?,?)",
                           (stream, storage, sqlite3.Binary(serialize_message(msg))))
            db.execute("CREATE INDEX timestamp_idx ON messages(timestamp)")
        database.replace(destination)
    manifest = {
        "source": str(source), "output": str(destination), "first_storage_ns": first,
        "stationary_period_ns": period, "duration_s": DURATION_S,
        "faults": [{"start_s": start, "end_s": end, "topics": streams} for start, end, streams in FAULTS],
        "published_samples": counts, "removed_samples": skipped, "measurement_gaps": intervals,
    }
    destination.with_suffix(".json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path("data/go2/t1.db3"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    make(args.source, args.output)
