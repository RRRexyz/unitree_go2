#!/usr/bin/env python3
"""Verify seed versioning and correction faults in the actual Foxy map localizer."""

import argparse
import json
import os
from pathlib import Path
import struct
from time import monotonic, time_ns

import rclpy
from fast_lio.msg import TrackingStatus as LioTracking
from nav_msgs.msg import Odometry
from prior_map_localization.msg import TrackingStatus as MapTracking
from prior_map_localization.srv import Reinitialize
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField

from check_stage_c_replay import LATCHED, launch_case, ns
from check_stage_d_motion import message_time


POINTS = [
    (3.2 * x + 0.14 * y, 3.2 * y + 0.11 * z, 3.2 * z + 0.17 * x)
    for x in range(-2, 3) for y in range(-2, 3) for z in range(3)
]


def write_map(path):
    points = "\n".join(" ".join(f"{coordinate:.4f}" for coordinate in point) for point in POINTS)
    path.write_text("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                    f"WIDTH {len(POINTS)}\nHEIGHT 1\nPOINTS {len(POINTS)}\nDATA ascii\n{points}\n")


class Observer(Node):
    def __init__(self):
        super().__init__("stage_d_map_tracking_fixture")
        self.first_ns = time_ns()
        self.next_frame = 0.0
        self.stamps = []
        self.sequence = 0
        self.scan = None
        self.state = MapTracking()
        self.events = []
        self.poses = []
        self.lio = self.create_publisher(LioTracking, "/fast_lio/tracking_status", LATCHED)
        self.odom = self.create_publisher(Odometry, "/fixture/odom", 10)
        self.cloud = self.create_publisher(PointCloud2, "/fixture/cloud", 10)
        self.seed = self.create_client(Reinitialize, "/prior_map_localization/reinitialize")
        self.create_subscription(MapTracking, "/prior_map_localization/tracking_status", self.status, LATCHED)
        self.create_subscription(Odometry, "/localization", self.pose, 10)

    def status(self, msg):
        self.state = msg
        self.events.append({key: getattr(msg, key) for key in (
            "epoch", "generation", "state", "reason", "first_valid_ns", "latest_pose_ns",
            "last_correction_ns", "request_id", "fitness", "rmse_m", "consecutive_failures",
        )})

    def pose(self, msg):
        self.poses.append((monotonic(), ns(msg.header.stamp), msg.pose.pose.position.x))

    def wait(self, condition, timeout):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            if monotonic() >= self.next_frame:
                self.next_frame = monotonic() + 0.05
                self.publish_frame()
            rclpy.spin_once(self, timeout_sec=0.01)
            if condition():
                return True
        return False

    def publish_frame(self):
        stamp = time_ns()
        self.stamps.append(stamp)
        self.sequence += 1
        self.lio.publish(LioTracking(session_id="map_tracking_fixture", epoch=1, sequence=self.sequence,
                                     state=LioTracking.TRACKING, first_valid_ns=self.first_ns, last_valid_ns=stamp))
        odometry = Odometry()
        odometry.header.stamp = message_time(stamp)
        odometry.header.frame_id, odometry.child_frame_id = "camera_init", "body"
        odometry.pose.pose.orientation.w = 1.0
        self.odom.publish(odometry)
        if self.scan is not None:
            self.scan.header = odometry.header
            self.cloud.publish(self.scan)

    def set_scan(self, points):
        size = len(points)
        self.scan = PointCloud2(height=1, width=size, is_dense=True, point_step=12, row_step=12 * size,
                               fields=[PointField(name=key, offset=4 * axis, datatype=PointField.FLOAT32, count=1)
                                       for axis, key in enumerate(("x", "y", "z"))],
                               data=b"".join(struct.pack("<fff", *point) for point in points))

    def request(self, request_id):
        floor = max(self.state.first_valid_ns, time_ns())
        assert self.wait(lambda: len(self.stamps) >= 4 and self.stamps[-3] >= floor, 3)
        state = self.state
        request = Reinitialize.Request(session_id=state.session_id, epoch=state.epoch,
                                       instance_id=state.instance_id, generation=state.generation,
                                       request_id=request_id, fitness=1.0, rmse_m=0.02)
        request.seed.header.stamp = message_time(self.stamps[-3])
        request.seed.header.frame_id = "map"
        request.seed.pose.pose.orientation.w = 1.0
        return request

    def send(self, request):
        result = self.seed.call_async(request)
        assert self.wait(result.done, 3)
        return result.result()


def run(output):
    output.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "164")
    os.environ["ROS_LOG_DIR"] = str(output / "ros")
    pcd = output / "fixture.pcd"
    write_map(pcd)
    rclpy.init()
    observer = Observer()
    try:
        rclpy.spin_once(observer, timeout_sec=0.6)
        assert len(observer.get_node_names()) == 1, "Use an unused local ROS domain"
        command = ["ros2", "run", "prior_map_localization", "prior_map_localization_node", "--ros-args",
                   "-p", "tracking_recovery:=true", "-p", f"prior_map_path:={pcd}",
                   "-p", "odometry_topic:=/fixture/odom", "-p", "pointcloud_topic:=/fixture/cloud"]
        with launch_case(command, output / "localizer.log") as process:
            assert observer.wait(lambda: observer.seed.service_is_ready()
                                 and observer.state.state == MapTracking.WAIT_SEED, 6)
            observer.set_scan([(0, 0, 0)])
            requested = observer.request(1)
            delayed_stamp = time_ns() + 250_000_000
            requested.seed.header.stamp = message_time(delayed_stamp)
            waiting = observer.send(requested)
            assert not waiting.accepted and waiting.reason == "ODOMETRY_NOT_BRACKETED"
            assert observer.wait(lambda: observer.stamps[-3] >= delayed_stamp, 2)
            seeded_at = monotonic()
            accepted = observer.send(requested)
            duplicate = observer.send(requested)
            assert accepted.accepted and not accepted.duplicate, accepted.reason
            assert duplicate.accepted and duplicate.duplicate and duplicate.applied_ns == accepted.applied_ns, duplicate.reason
            assert observer.wait(lambda: observer.state.consecutive_failures > 0, 4)
            assert observer.wait(lambda: observer.state.reason == "GLOBAL_CORRECTION_TIMEOUT", 7)
            timeout_s = monotonic() - seeded_at
            assert 5.7 <= timeout_s <= 6.6 and observer.state.state == MapTracking.WAIT_SEED
            assert observer.state.epoch == requested.epoch and observer.state.generation > requested.generation
            assert observer.send(requested).reason == "WRONG_GENERATION"
            muted_at = monotonic()
            observer.wait(lambda: False, 0.35)
            assert not any(when >= muted_at + 0.1 for when, _, _ in observer.poses)

            observer.set_scan(POINTS)
            second = observer.send(observer.request(2))
            assert second.accepted and not second.duplicate
            assert observer.wait(lambda: observer.state.last_correction_ns > second.applied_ns, 4)
            fit = observer.state.fitness
            assert fit > 0.95
            observer.set_scan([(x + 1.1, y, z) for x, y, z in POINTS])
            assert observer.wait(lambda: observer.state.reason == "GLOBAL_CORRECTION_JUMP", 4)
            assert observer.state.state == MapTracking.WAIT_SEED and observer.state.generation > second.generation
            assert all(abs(x) < 0.35 for _, _, x in observer.poses), "A registration jump leaked to /localization"
            assert process.poll() is None
            report = {"delayed_odometry_retry_applied": True, "duplicate_seed_idempotent": True, "old_seed_rejected": True,
                      "failed_matching_timeout_s": timeout_s, "same_epoch_new_seed": True,
                      "independent_correction_fitness": fit, "1_1_m_correction_rejected": True}
            (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
            print(json.dumps(report, indent=2), flush=True)
    finally:
        (output / "tracking_events.json").write_text(json.dumps(observer.events, indent=2) + "\n")
        (output / "poses.json").write_text(json.dumps(observer.poses, indent=2) + "\n")
        observer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    run(parser.parse_args().output_dir.resolve())
