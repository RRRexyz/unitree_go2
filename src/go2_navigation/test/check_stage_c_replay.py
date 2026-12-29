#!/usr/bin/env python3
"""Record and verify Foxy Nav2 navigation while replaying the original t2 bag."""

import argparse
from collections import deque
from contextlib import contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic
from typing import NamedTuple

import cv2  # ty: ignore[import-not-found]
import numpy as np
from numpy import cos, floor, isfinite, sin  # ty: ignore[missing-module-member]
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from tf2_py import TransformException  # ty: ignore[missing-module-member]
from tf2_ros import Buffer, TransformListener

from go2_navigation.map_io import read_aligned_grid
from ros2bag_extract.bag_reader import BagReader


ROOT = Path(__file__).resolve().parents[3]
LIFECYCLE_NODES = (
    "map_server", "controller_server", "planner_server", "recoveries_server",
    "bt_navigator", "waypoint_follower",
)
TIME_NODES = LIFECYCLE_NODES + (
    "prior_map_localization_node", "laser_mapping", "btc_relocalization_node", "nav_adapter",
    "navigation_gate", "lifecycle_manager_navigation", "lifecycle_manager_map",
    "local_costmap/local_costmap", "global_costmap/global_costmap",
)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def yaw(rotation):
    return math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                      1 - 2 * (rotation.y**2 + rotation.z**2))


def grid_array(message):
    return np.asarray(message.data, dtype="int8").reshape(message.info.height, message.info.width)


def cells(points, origin, resolution, shape):
    columns, rows = floor((np.asarray(points) - origin) / resolution).astype(int).T
    valid = (rows >= 0) & (rows < shape[0]) & (columns >= 0) & (columns < shape[1])
    return valid, (rows[valid], columns[valid])


def sample_path(points, step=0.05):
    samples = [points[0:1]]
    for start, end in zip(points[:-1], points[1:]):
        count = max(1, math.ceil(np.linalg.norm(end - start) / step))
        samples.append(np.linspace(start, end, count + 1)[1:])
    return np.concatenate(samples)


@contextmanager
def launch_case(command, log_path):
    with log_path.open("w") as stream:
        process = subprocess.Popen(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


class Recorder(Node):
    def __init__(self):
        super().__init__("stage_c_observer", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.tf = Buffer(cache_time=Duration(seconds=8))
        self.tf_listener = TransformListener(self.tf, self)
        self.clock = []
        self.commands = []
        self.paths = []
        self.local_plans = []
        self.latest = {}
        self.scans = deque(maxlen=40)
        self.odom_age = []
        self.scan_age = []
        self.lio_poses = []
        self.diagnostics = []
        self.raw_samples = {}
        self.ready_events = []
        self.goal = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.pause = self.create_client(SetBool, "/replay_with_clock/pause")
        self.state_clients = {
            name: self.create_client(GetState, f"/{name}/get_state") for name in LIFECYCLE_NODES
        }
        self.parameter_clients = {
            name: self.create_client(GetParameters, f"/{name}/get_parameters") for name in TIME_NODES
        }
        for topic, msg_type in (
            ("/map", OccupancyGrid),
            ("/global_costmap/costmap", OccupancyGrid),
            ("/local_costmap/costmap", OccupancyGrid),
            ("/local_costmap/costmap_raw", Costmap),
            ("/replay_with_clock/state", String),
        ):
            self.create_subscription(msg_type, topic, lambda msg, key=topic: self.latest.update({key: msg}),
                                     LATCHED)
        self.create_subscription(Clock, "/clock", lambda msg: self.clock.append(ns(msg.clock)), 20)
        self.create_subscription(Bool, "/go2_navigation/ready", self.on_ready, LATCHED)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom_nav", self.on_odom, 20)
        self.create_subscription(Odometry, "/Odometry", self.on_lio, 20)
        self.create_subscription(DiagnosticArray, "/nav_adapter/status", self.on_diagnostics, 10)
        self.create_subscription(DiagnosticArray, "/btc_relocalization_node/status", self.on_btc_status, 10)
        self.create_subscription(Twist, "/cmd_vel_nav", self.on_command, 50)
        self.create_subscription(PathMsg, "/plan", lambda msg: self.paths.append((monotonic(), msg)), 20)
        self.create_subscription(PathMsg, "/local_plan",
                                 lambda msg: self.local_plans.append((monotonic(), msg)), 20)
        self.raw_subscriptions = {
            topic: self.create_subscription(msg_type, topic,
                                            lambda msg, key=topic: self.on_raw(key, msg),
                                            qos_profile_sensor_data, raw=True)
            for topic, msg_type in (("/livox/lidar", PointCloud2), ("/livox/imu", Imu))
        }

    def on_raw(self, topic, data):
        self.raw_samples[topic] = hashlib.sha256(data).hexdigest()
        self.destroy_subscription(self.raw_subscriptions.pop(topic))

    def on_ready(self, message):
        self.latest["ready"] = message.data
        self.ready_events.append((monotonic(), self.clock[-1] if self.clock else 0, message.data))

    def on_scan(self, message):
        self.scans.append(message)
        if self.clock:
            self.scan_age.append((self.clock[-1] - ns(message.header.stamp)) / 1e9)

    def on_odom(self, message):
        self.latest["odom"] = message
        if self.clock:
            self.odom_age.append((self.clock[-1] - ns(message.header.stamp)) / 1e9)

    def on_lio(self, message):
        position = message.pose.pose.position
        self.lio_poses.append((ns(message.header.stamp), position.x, position.y, position.z))

    def on_diagnostics(self, message):
        for status in message.status:
            if status.name != "nav_adapter":
                continue
            values = {entry.key: entry.value for entry in status.values}
            self.diagnostics.append((ns(message.header.stamp), status.message, values))

    def on_btc_status(self, message):
        for status in message.status:
            values = {entry.key: entry.value for entry in status.values}
            self.latest["btc_reason"] = values.get("reason")

    def on_command(self, message):
        self.commands.append((monotonic(), self.clock[-1] if self.clock else 0,
                              message.linear.x, message.linear.y, message.angular.z))

    def current_pose(self):
        try:
            return self.tf.lookup_transform("map_nav", "base_footprint", Time()).transform
        except TransformException:
            return None


def until(node, predicate, timeout, process):
    deadline = monotonic() + timeout
    while monotonic() < deadline and process.poll() is None:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
    return False


def choose_goal(node, static, origin, resolution, clearance):
    pose = node.current_pose()
    odom = node.latest.get("odom")
    if pose is None or odom is None or not node.latest.get("ready"):
        return None
    velocity = odom.twist.twist.linear
    if abs(velocity.x) > 1.05 or abs(velocity.y) > 0.60:
        return None
    start = np.array([pose.translation.x, pose.translation.y])
    heading = yaw(pose.rotation)
    for distance, bearing in ((1.35, 0), (1.35, 0.40), (1.35, -0.40), (1.70, 0)):
        target = start + distance * np.array([math.cos(heading + bearing), math.sin(heading + bearing)])
        route = sample_path(np.stack((start, target)))
        inside, index = cells(route, origin, resolution, static.shape)
        if not inside.all() or not (clearance[index] >= 0.60).all():
            continue
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = "map_nav"
        msg.pose.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = map(float, target)
        msg.pose.pose.orientation.z = math.sin(heading / 2)
        msg.pose.pose.orientation.w = math.cos(heading / 2)
        return msg
    return None


class ScanMatch(NamedTuple):
    close: int
    endpoints: np.ndarray
    grid: np.ndarray
    origin: list
    age_s: float


def scan_alignment(node, local_map):
    if not node.scans or local_map is None:
        return None
    metadata = local_map.metadata
    origin = [metadata.origin.position.x, metadata.origin.position.y]
    grid = np.asarray(local_map.data, dtype="uint8").reshape(metadata.size_y, metadata.size_x)
    lethal = grid == 254
    if not lethal.any():
        return None
    distance = cv2.distanceTransform((~lethal).astype("uint8"), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    stamp = ns(local_map.header.stamp)
    best = None
    for scan in reversed(node.scans):
        # The published grid can include several earlier updates. Transform
        # each eligible observation at its own measurement time.
        age_s = (stamp - ns(scan.header.stamp)) / 1e9
        if age_s < 0:
            continue
        if age_s > 0.7:
            break
        try:
            transform = node.tf.lookup_transform(local_map.header.frame_id, scan.header.frame_id,
                                                 Time.from_msg(scan.header.stamp)).transform
        except TransformException:
            continue
        ranges = np.asarray(scan.ranges)
        valid = isfinite(ranges) & (ranges < 2.5)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + yaw(transform.rotation)
        points = np.column_stack((cos(angles[valid]), sin(angles[valid]))) * ranges[valid, None]
        points += [transform.translation.x, transform.translation.y]
        in_window, index = cells(points, origin, metadata.resolution, grid.shape)
        close = int(np.count_nonzero(distance[index] * metadata.resolution <= 0.15))
        if best is None or close > best.close:
            best = ScanMatch(close, points[in_window], grid, origin, age_s)
    return best


def verify(args, node, process):
    static, config, _ = read_aligned_grid(args.alignment)
    origin = config["origin"][:2]
    resolution = config["resolution"]
    clearance = cv2.distanceTransform((static == 0).astype("uint8"), cv2.DIST_L2,
                                      cv2.DIST_MASK_PRECISE) * resolution
    assert until(node, lambda: node.pause.service_is_ready() and "/map" in node.latest
                 and len(node.clock) > 10, 40, process), "Clock, pause service or map server unavailable"
    assert len(set(node.clock)) == 1, "The initial pause advanced the clock"
    with BagReader(args.bag) as bag:
        expected_raw = {
            topic: hashlib.sha256(next(bag.iter_messages(topic))[1]).hexdigest()
            for topic in ("/livox/lidar", "/livox/imu")
        }
        first_ns = min(next(bag.iter_index(topic))[1] for topic in expected_raw)
        last_ns = max(stamp for topic in expected_raw for _, stamp in bag.iter_index(topic))
        counts = {topic: bag.count(topic) for topic in expected_raw}
    assert node.clock[0] == first_ns, "Initial clock differs from bag storage time"
    assert until(node, lambda: ns(node.latest["/map"].header.stamp) == first_ns, 10, process), (
        f"Map stamp {ns(node.latest['/map'].header.stamp)} differs from the bag clock {first_ns}"
    )
    map_message = node.latest["/map"]
    assert map_message.header.frame_id == "map_nav"
    assert np.array_equal(grid_array(map_message), static), "Nav2 map differs from Stage B"
    assert np.allclose([map_message.info.origin.position.x, map_message.info.origin.position.y], origin)
    assert abs(map_message.info.resolution - resolution) < 1e-6
    assert until(node, lambda: node.latest.get("btc_reason") == "WAIT_SYNC", 40, process), (
        "BTC did not discover the prior localization subscriber"
    )

    resumed = node.pause.call_async(SetBool.Request(data=False))
    assert until(node, resumed.done, 5, process) and resumed.result().success
    print("Verified initial paused clock and exact /map. Starting t2 playback.", flush=True)
    started = monotonic()
    status_queries, time_queries = {}, {}
    attempts = []
    pending_goal = active_goal = goal_result = None
    successful = best_scan = None
    goal_time = last_attempt = 0.0
    next_sample = 0.0
    matched_grids = set()
    last_sampled_stamp = 0
    while monotonic() - started < 120 / args.rate + 50 and process.poll() is None:
        rclpy.spin_once(node, timeout_sec=0.02)
        state = node.latest.get("/replay_with_clock/state")
        if state is not None and state.data == "finished":
            break
        now = monotonic()
        for name, client in node.parameter_clients.items():
            if name not in time_queries and client.service_is_ready():
                time_queries[name] = client.call_async(GetParameters.Request(names=["use_sim_time"]))
        if node.latest.get("ready"):
            for name, client in node.state_clients.items():
                if name not in status_queries and client.service_is_ready():
                    status_queries[name] = client.call_async(GetState.Request())
        # The Foxy OccupancyGrid publisher sets a zero header stamp. The raw
        # costmap publisher reports the actual ROS publication time.
        local_map = node.latest.get("/local_costmap/costmap_raw")
        if now >= next_sample and local_map is not None:
            stamp = ns(local_map.header.stamp)
            if stamp != last_sampled_stamp:
                sample = scan_alignment(node, local_map)
                if sample is not None:
                    last_sampled_stamp = stamp
                    if sample.close > 5:
                        matched_grids.add(stamp)
                    if best_scan is None or sample.close > best_scan.close:
                        if best_scan is None or best_scan.close <= 5 < sample.close:
                            print(f"Local costmap matched {sample.close} of {len(sample.endpoints)} "
                                  f"scan endpoints ({sample.age_s:.3f} s before publication)", flush=True)
                        best_scan = sample
            next_sample = now + 0.35

        if pending_goal is not None and pending_goal.done():
            handle = pending_goal.result()
            pending_goal = None
            if handle.accepted:
                active_goal = handle
                goal_result = handle.get_result_async()
        if active_goal is not None:
            assert goal_result is not None
            plans = [msg for arrival, msg in node.paths if arrival >= goal_time and len(msg.poses) > 1]
            speeds = [entry for entry in node.commands if entry[0] >= goal_time
                      and np.linalg.norm(entry[2:]) > 0.005]
            for plan in plans:
                xy = np.array([(p.pose.position.x, p.pose.position.y) for p in plan.poses])
                inside, index = cells(sample_path(xy), origin, resolution, static.shape)
                if plan.header.frame_id == "map_nav" and inside.all() and (static[index] == 0).all() and speeds:
                    successful = (goal_time, xy, speeds[0])
                    np.save(args.output_dir / "plan_xy.npy", xy)
                    print(f"Validated {len(xy)} NavFn poses and DWB command {speeds[0][2:]}", flush=True)
                    break
            if successful or goal_result.done() or now - goal_time > 3.5:
                if not goal_result.done():
                    active_goal.cancel_goal_async()
                active_goal = None
        if (successful is None and active_goal is None and pending_goal is None
                and now - last_attempt > 4.5 and node.goal.server_is_ready()):
            goal = choose_goal(node, static, origin, resolution, clearance)
            if goal is not None:
                goal_time = last_attempt = now
                target = [goal.pose.pose.position.x, goal.pose.pose.position.y]
                attempts.append(target)
                print(f"Sending short goal {target}", flush=True)
                pending_goal = node.goal.send_goal_async(goal)
    (args.output_dir / "adapter_status.json").write_text(json.dumps(node.diagnostics, indent=2) + "\n")
    np.savez_compressed(
        args.output_dir / "lio_poses.npz",
        stamp_ns=[entry[0] for entry in node.lio_poses],
        position=[entry[1:] for entry in node.lio_poses],
    )
    assert process.poll() is None, "Replay launch exited before verification"
    assert node.latest["/replay_with_clock/state"].data == "finished", "t2 did not reach EOF"
    frozen = node.clock[-1]
    until(node, lambda: False, 1.3, process)
    assert node.clock[-1] == last_ns == frozen
    assert all(a <= b for a, b in zip(node.clock, node.clock[1:]))
    assert not node.latest.get("ready"), "Navigation stayed ready after recording ended"
    ready_status = [(stamp, values) for stamp, _, values in node.diagnostics
                    if values["ready_for_replay"] == "true"]
    assert ready_status, "Adapter did not provide healthy measurements"
    for stream, limit_ns in (("local", 300_000_000), ("scan", 300_000_000), ("global", 500_000_000)):
        assert all(stamp - int(values[f"{stream}_stamp_ns"]) <= limit_ns
                   for stamp, values in ready_status), f"Adapter accepted old {stream} measurements"
    launch_log = (args.output_dir / "launch.log").read_text()
    assert "process has died" not in launch_log, "A node crashed during playback"
    assert node.raw_samples == expected_raw, "Published original CDR samples differed from bag"
    assert successful is not None, f"No confirmed short navigation goal ({attempts})"
    assert best_scan is not None and len(matched_grids) >= 2, (
        f"Local costmap matched sufficiently in {len(matched_grids)} grids "
        f"(best endpoints: {best_scan.close if best_scan is not None else 0})"
    )
    assert node.count_publishers("/cmd_vel") == 0 and node.count_publishers("/cmd_vel_safe") == 0
    assert node.count_publishers("/cmd_vel_nav") > 0
    assert "Replay published" in launch_log
    assert all(f"'{topic}': {count}" in launch_log for topic, count in counts.items())
    active = {name: future.result().current_state.label for name, future in status_queries.items()
              if future.done()}
    assert set(active) == set(LIFECYCLE_NODES) and set(active.values()) == {"active"}, active
    sim_time = {name: future.result().values[0].bool_value for name, future in time_queries.items()
                if future.done()}
    assert set(sim_time) == set(TIME_NODES) and all(sim_time.values()), sim_time
    velocities = np.asarray(node.commands, dtype=float)[:, 2:]
    low, high = velocities.min(axis=0), velocities.max(axis=0)
    assert isfinite(velocities).all()
    assert (low >= [-0.1501, -0.1001, -0.4001]).all()
    assert (high <= [0.2001, 0.1001, 0.4001]).all()
    assert np.linalg.norm(velocities[:, :2], axis=1).max() <= 0.2001
    global_map = node.latest["/global_costmap/costmap"]
    global_grid = grid_array(global_map)
    assert global_map.header.frame_id == "map_nav" and global_grid.shape == static.shape
    np.savez_compressed(
        args.output_dir / "navigation_data.npz", commands=node.commands, global_costmap=global_grid,
        local_costmap=best_scan.grid, local_origin=best_scan.origin, local_scan_endpoints=best_scan.endpoints,
        global_origin=[global_map.info.origin.position.x, global_map.info.origin.position.y],
        global_resolution=global_map.info.resolution, local_resolution=0.05,
    )
    unknown_as_free = int(np.count_nonzero((static == -1) & (global_grid == 0)))
    assert unknown_as_free == 0, f"Global costmap made {unknown_as_free} static unknown cells free"
    report = {
        "replay_rate": args.rate,
        "map_cells": static.size, "map_counts": {str(v): int((static == v).sum()) for v in (-1, 0, 100)},
        "active_lifecycle": active, "use_sim_time": sim_time, "bag_messages": counts,
        "clock_first_ns": first_ns, "clock_frozen_at_eof_ns": frozen,
        "scan_frames": len(node.scan_age), "odom_frames": len(node.odom_age), "lio_frames": len(node.lio_poses),
        "scan_age_s_p50_p95_max": np.percentile(node.scan_age, [50, 95, 100]).tolist(),
        "odom_age_s_p50_p95_max": np.percentile(node.odom_age, [50, 95, 100]).tolist(),
        "attempted_goals": attempts, "plan_poses": len(successful[1]),
        "first_valid_twist": list(successful[2][2:]), "velocity_min": low.tolist(),
        "velocity_max": high.tolist(), "commands": len(velocities),
        "local_grids_with_scan_match": len(matched_grids),
        "best_local_scan_match": {"close_to_lethal_cells": best_scan.close, "endpoints": len(best_scan.endpoints),
                                  "measurement_age_s": best_scan.age_s},
        "global_unknown_cells": int((global_grid == -1).sum()),
        "static_unknown_cells_read_as_free": unknown_as_free,
        "fresh_adapter_diagnostics": len(ready_status),
        "ready_events": node.ready_events,
    }
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--alignment", type=Path, default=ROOT / "data/go2/nav_map/alignment.yaml")
    parser.add_argument("--bag", type=Path, default=ROOT / "data/go2/t2.db3")
    parser.add_argument("--rate", type=float, default=1.0)
    args = parser.parse_args()
    args.output_dir = args.output_dir.resolve()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "132")
    os.environ["ROS_LOG_DIR"] = str(args.output_dir / "ros")
    os.environ.setdefault("OMP_NUM_THREADS", "2")
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin_once(node, timeout_sec=1.0)
        if len(node.get_node_names()) > 1:
            raise RuntimeError("Use an unused local ROS domain")
        command = ["ros2", "launch", "go2_navigation", "navigation_replay.launch.py",
                   "start_paused:=true", f"bag_file:={args.bag.resolve()}",
                   f"map_alignment:={args.alignment.resolve()}", f"replay_rate:={args.rate}"]
        with launch_case(command, args.output_dir / "launch.log") as process:
            verify(args, node, process)
    finally:
        node.goal.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
