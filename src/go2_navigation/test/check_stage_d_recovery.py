#!/usr/bin/env python3
"""Verify the patched-map recovery pipeline with the original t1 or injected outages."""

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
from time import monotonic
from typing import Any, Dict, Tuple

import cv2  # ty: ignore[import-not-found]
import numpy as np
from numpy import isfinite  # ty: ignore[missing-module-member]
import rclpy
from builtin_interfaces.msg import Time as ClockStamp
from diagnostic_msgs.msg import DiagnosticArray
from fast_lio.msg import TrackingStatus as LioTracking
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from prior_map_localization.msg import TrackingStatus as MapTracking
from prior_map_localization.srv import Reinitialize
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import SetBool
from tf2_py import TransformException  # ty: ignore[missing-module-member]

from check_stage_c_replay import ROOT, LATCHED, Recorder, choose_goal, grid_array, launch_case, ns, until
from go2_navigation.map_io import read_aligned_grid
from go2_navigation.motion import STOPPED, planar_twist
from make_recovery_bag import point_times
from ros2bag_extract.bag_reader import BagReader


class Observer(Recorder):
    def __init__(self):
        super().__init__()
        self.lio_status: list = []
        self.map_status: list = []
        self.localizations = []
        self.motion = []
        self.safe = []
        self.tf_matches = []
        self.pending_tf = deque(maxlen=50)
        self.create_subscription(LioTracking, "/fast_lio/tracking_status", self.record_lio, LATCHED)
        self.create_subscription(MapTracking, "/prior_map_localization/tracking_status", self.record_map, LATCHED)
        self.create_subscription(Odometry, "/localization", self.record_pose, 20)
        self.create_subscription(Twist, "/cmd_vel_safe", self.record_command, 20)
        self.create_subscription(DiagnosticArray, "/nav_supervisor/status", self.record_motion, 20)
        self.arm = self.create_client(SetBool, "/nav_supervisor/arm")
        self.seed = self.create_client(Reinitialize, "/prior_map_localization/reinitialize")

    def recorded_clock(self):
        return self.clock[-1] if self.clock else 0

    def record_lio(self, message):
        self.lio_status.append({
            "wall": monotonic(), "clock_ns": self.recorded_clock(),
            **{key: getattr(message, key) for key in (
                "session_id", "epoch", "sequence", "state", "reason", "first_valid_ns",
                "last_valid_ns", "last_lidar_ns", "last_imu_ns", "max_imu_step_ns", "constraints",
            )},
        })

    def record_map(self, message):
        self.map_status.append({
            "wall": monotonic(), "clock_ns": self.recorded_clock(),
            **{key: getattr(message, key) for key in (
                "session_id", "epoch", "instance_id", "generation", "state", "reason", "first_valid_ns",
                "latest_pose_ns", "last_correction_ns", "request_id", "fitness", "rmse_m", "consecutive_failures",
            )},
        })

    def record_pose(self, message):
        self.localizations.append((monotonic(), self.recorded_clock(), ns(message.header.stamp)))
        self.pending_tf.append(message)

    def record_command(self, message):
        self.safe.append((monotonic(), self.recorded_clock(), planar_twist(message)))

    def record_motion(self, message):
        for status in message.status:
            if status.name == "nav_supervisor":
                self.motion.append((monotonic(), self.recorded_clock(), status.message,
                                    {entry.key: entry.value for entry in status.values}))

    def check_tf(self):
        if not self.pending_tf:
            return
        pose = self.pending_tf[0]
        try:
            sample = self.tf.lookup_transform("map", "body", Time.from_msg(pose.header.stamp)).transform
        except TransformException:
            if self.recorded_clock() - ns(pose.header.stamp) > 700_000_000:
                self.pending_tf.popleft()
            return
        self.pending_tf.popleft()
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        t, r = sample.translation, sample.rotation
        dot = abs(q.x*r.x + q.y*r.y + q.z*r.z + q.w*r.w)
        self.tf_matches.append((ns(pose.header.stamp), math.dist((p.x,p.y,p.z), (t.x,t.y,t.z)),
                                math.degrees(2*math.acos(min(1.0, dot)))))


def bag_timing(bag_path):
    ends = set()
    with BagReader(bag_path) as bag:
        topics = ("/livox/lidar", "/livox/imu")
        first = min(next(bag.iter_index(topic))[1] for topic in topics)
        last = max(stamp for topic in topics for _, stamp in bag.iter_index(topic))
        for _, data in bag.iter_messages("/livox/lidar"):
            msg = deserialize_message(data, PointCloud2)
            times = point_times(msg, msg.data)
            ends.add(int(times.max()))
    return first, last, ends


def analyze(args, node, first, last, frame_ends):
    lost = [item for previous, item in zip([None] + node.lio_status, node.lio_status)
            if item["state"] == LioTracking.LOST and (
                previous is None or (item["epoch"], item["reason"]) != (previous["epoch"], previous["reason"]))]
    recovered: Dict[int, Dict[str, Any]] = {}
    for item in node.lio_status:
        if item["state"] == LioTracking.TRACKING:
            recovered.setdefault(item["epoch"], item)
            assert 0 < item["max_imu_step_ns"] <= 50_000_000
    seeds: Dict[Tuple[str, int], Dict[str, Any]] = {}
    for item in node.map_status:
        if item["state"] == MapTracking.TRACKING and item["request_id"] and item["latest_pose_ns"]:
            seeds.setdefault((item["instance_id"], item["generation"]), item)
    by_epoch: Dict[int, Dict[str, Any]] = {}
    for item in seeds.values():
        by_epoch.setdefault(item["epoch"], item)
    assert len({item["session_id"] for item in recovered.values()}) == 1, "FAST-LIO restarted its process"
    assert len({item["instance_id"] for item in node.map_status}) == 1, "Global localization restarted its process"
    assert lost, "No tracking failure was observed"

    lidar_stamps = [item[0] for item in node.lio_poses]
    assert lidar_stamps and all(a < b for a, b in zip(lidar_stamps, lidar_stamps[1:]))
    assert all(stamp in frame_ends for stamp in lidar_stamps), "Odometry does not use the measured scan end"
    position = np.asarray([item[1:] for item in node.lio_poses])
    jumps = np.linalg.norm(np.diff(position, axis=0), axis=1)
    assert isfinite(position).all() and jumps.max() <= 0.751
    global_stamps = [item[2] for item in node.localizations]
    assert all(a < b for a, b in zip(global_stamps, global_stamps[1:])), (
        "Global localization replayed an old stamp"
    )
    if global_stamps:
        assert node.tf_matches and max(item[1] for item in node.tf_matches) < 0.001
        assert max(item[2] for item in node.tf_matches) < 0.01

    failures: list = []
    verified_corrections = []
    for (instance, generation), seed in seeds.items():
        corrections = [row for row in node.map_status if row["instance_id"] == instance
                       and row["generation"] == generation and row["state"] == MapTracking.TRACKING
                       and row["last_correction_ns"] > seed["last_correction_ns"]
                       and row["fitness"] > 0.95 and 0.0 <= row["rmse_m"] < 0.25]
        if corrections:
            verified_corrections.append(corrections[0])
    if args.fault_manifest:
        manifest = json.loads(args.fault_manifest.read_text())
        for i, fault in enumerate(manifest["faults"]):
            lower = first + int((fault["start_s"] - 0.3) * 1e9)
            upper = first + int((fault["end_s"] + 1.5) * 1e9)
            next_start = (manifest["faults"][i+1]["start_s"] if i+1 < len(manifest["faults"]) else manifest["duration_s"])
            episode = next((row for row in lost if lower <= row["clock_ns"] <= upper), None)
            assert episode is not None, f"Missing failure for {fault}"
            assert any(seed["clock_ns"] < lower for seed in seeds.values()), f"No navigation anchor before {fault}"
            assert episode["epoch"] in recovered and episode["epoch"] in by_epoch, (
                f"Missing real re-localization after {fault}: {episode}"
            )
            seed = by_epoch[episode["epoch"]]
            assert seed["clock_ns"] < first + next_start * 1e9
            recovery = recovered[episode["epoch"]]
            assert seed["latest_pose_ns"] >= recovery["first_valid_ns"] > episode["last_valid_ns"]
            assert any(episode["wall"] - 0.25 <= when < seed["wall"] and not ready
                       for when, _, ready in node.ready_events), "Nav2 gate remained open during tracking loss"
            assert not any(episode["last_valid_ns"] < stamp < recovery["first_valid_ns"] for stamp in lidar_stamps)
            # A few already queued pre-loss messages may arrive after the status event.
            assert not any(when > episode["wall"] + 0.25 and stamp < seed["first_valid_ns"]
                           for when, _, stamp in node.localizations)
            for count, (when, _, speed) in enumerate(node.safe):
                if episode["wall"] + 0.12 <= when < seed["wall"]:
                    assert speed == STOPPED, (fault, count, speed)
            failures.append({
                **fault, "loss": episode, "local_recovery": recovery, "global_recovery": seed,
                "local_wait_after_gap_s": (recovery["clock_ns"] - first) / 1e9 - fault["end_s"],
                "global_wait_after_gap_s": (seed["clock_ns"] - first) / 1e9 - fault["end_s"],
            })
        assert len({item["loss"]["epoch"] for item in failures}) == len(failures)
        assert len(by_epoch) >= len(failures) + 1
        assert len(verified_corrections) >= len(failures) + 1, "Missing independent map corrections after seeding"
        assert all(sum(item["latest_pose_ns"] <= stamp < next_ns for stamp in global_stamps) >= 10
                   for item, next_ns in zip(list(seeds.values()),
                                            [x["first_valid_ns"] for x in list(seeds.values())[1:]] + [last + 1]))
    else:
        gap_marker = next((row for row in lost if 15.8 < (row["clock_ns"] - first) / 1e9 < 21.0), None)
        assert gap_marker, "The known physical gap was not detected"
        faults_after = [row for row in lost if row["epoch"] == gap_marker["epoch"]]
        main_gap = faults_after[0]
        initial_seed = any(item["clock_ns"] < main_gap["clock_ns"] for item in seeds.values())
        later_seed = by_epoch.get(main_gap["epoch"])
        later_poses = sum(stamp >= later_seed["latest_pose_ns"] for stamp in global_stamps) if later_seed else 0
        resumed_at = math.inf
        if later_seed:
            # The seed status is emitted before the first new pose. The heartbeat
            # advertising that pose can arrive a cycle later on its own topic.
            applied = next(row for row in node.map_status if row["instance_id"] == later_seed["instance_id"]
                           and row["generation"] == later_seed["generation"]
                           and row["request_id"] == later_seed["request_id"] and row["state"] == MapTracking.TRACKING)
            resumed_at = applied["wall"]
            assert all(stamp >= later_seed["first_valid_ns"] for when, _, stamp in node.localizations
                       if when > main_gap["wall"] + 0.25), "An old map pose escaped the epoch boundary"
        assert not any(main_gap["wall"] + 0.25 < when < resumed_at - 0.15 for when, _, _ in node.localizations)
        assert all(speed == STOPPED for when, _, speed in node.safe
                   if main_gap["wall"] + 0.12 < when < resumed_at)
        failures.append({"main_recorded_gap": main_gap, "same_epoch_faults": faults_after,
                         "initial_seed_before_gap": initial_seed, "later_global_seed": later_seed,
                         "later_global_poses": later_poses})

    return {
        "clock_duration_s": (last - first) / 1e9,
        "local_tracking_epochs": list(recovered),
        "global_seeds": list(seeds.values()), "verified_corrections": verified_corrections, "faults": failures,
        "local_frames": len(lidar_stamps), "global_frames": len(global_stamps),
        "max_adjacent_local_jump_m": float(jumps.max()),
        "max_imu_step_s": max(item["max_imu_step_ns"] for item in node.lio_status) / 1e9,
        "tf_comparisons": len(node.tf_matches),
        "max_tf_translation_m": max((item[1] for item in node.tf_matches), default=None),
        "max_tf_rotation_deg": max((item[2] for item in node.tf_matches), default=None),
        "nonzero_safe_commands": sum(speed not in (STOPPED, None) for _, _, speed in node.safe),
    }


def verify_clock_rollback(node, final_clock, process):
    publisher = node.create_publisher(Clock, "/clock", 1)
    assert until(node, lambda: publisher.get_subscription_count() > 2, 2, process)
    sec, nanosec = divmod(final_clock - 10**9, 10**9)
    rolled_back_at = monotonic()
    while monotonic() - rolled_back_at < 0.7:
        publisher.publish(Clock(clock=ClockStamp(sec=sec, nanosec=nanosec)))
        rclpy.spin_once(node, timeout_sec=0.02)
        if node.lio_status[-1]["reason"] == "CLOCK_REWOUND":
            break
    node.destroy_publisher(publisher)
    assert node.lio_status[-1]["reason"] == "CLOCK_REWOUND"
    until(node, lambda: False, 0.35, process)
    assert node.lio_status[-1]["reason"] == "CLOCK_REWOUND"
    assert all(speed == STOPPED for when, _, speed in node.safe if when >= rolled_back_at)
    return True


def run(args):
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "161")
    os.environ["ROS_LOG_DIR"] = str(output / "ros")
    os.environ.setdefault("OMP_NUM_THREADS", "2")
    first, last, frame_ends = bag_timing(args.bag)
    static, config, manifest = read_aligned_grid(args.alignment)
    clearance = cv2.distanceTransform((static == 0).astype("uint8"), cv2.DIST_L2,
                                      cv2.DIST_MASK_PRECISE) * config["resolution"]
    command = ["ros2", "launch", "go2_navigation", "navigation_recovery_replay.launch.py",
               "start_paused:=true", f"bag_file:={args.bag.resolve()}",
               f"relocalization_icp_rate_hz:={args.icp_rate_hz}",
               f"map_alignment:={args.alignment.resolve()}"]
    rclpy.init()
    node = Observer()
    try:
        rclpy.spin_once(node, timeout_sec=0.8)
        if len(node.get_node_names()) > 1:
            raise RuntimeError("Use an unused local ROS domain")
        with launch_case(command, output / "launch.log") as process:
            assert until(node, lambda: node.latest.get("btc_reason") == "WAIT_TRACKING_GENERATION"
                         and "/map" in node.latest and node.pause.service_is_ready(), 45, process)
            assert np.array_equal(grid_array(node.latest["/map"]), static)
            assert until(node, lambda: node.arm.service_is_ready(), 8, process)
            arm = node.arm.call_async(SetBool.Request(data=True))
            assert until(node, arm.done, 5, process) and arm.result().success
            resumed = node.pause.call_async(SetBool.Request(data=False))
            assert until(node, resumed.done, 5, process) and resumed.result().success
            print("Verified patched map and armed only the independent mock receiver. Replaying.", flush=True)
            deadline = monotonic() + (last - first) / 1e9 + 55
            attempted = set()
            stale_reply = None
            previous_seed = None
            while monotonic() < deadline and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.02)
                node.check_tf()
                replay_state = node.latest.get("/replay_with_clock/state")
                if replay_state is not None and replay_state.data == "finished":
                    break
                state = node.map_status[-1] if node.map_status else None
                if state and state["request_id"] and state["latest_pose_ns"] and state["state"] == MapTracking.TRACKING:
                    if previous_seed is None:
                        previous_seed = state
                    elif stale_reply is None and state["epoch"] > previous_seed["epoch"] and node.seed.service_is_ready():
                        stale = Reinitialize.Request(
                            session_id=previous_seed["session_id"], epoch=previous_seed["epoch"],
                            instance_id=previous_seed["instance_id"], generation=previous_seed["generation"],
                            request_id=previous_seed["request_id"],
                        )
                        stale_reply = node.seed.call_async(stale)
                    ready = node.motion and node.motion[-1][3].get("ready") == "true"
                    epoch = state["epoch"]
                    if ready and epoch not in attempted and node.goal.server_is_ready():
                        goal = choose_goal(node, static, config["origin"][:2], config["resolution"], clearance)
                        if goal is not None:
                            attempted.add(epoch)
                            node.goal.send_goal_async(goal)
                            print(f"Sent short Nav2 goal in epoch {epoch}", flush=True)
            assert process.poll() is None and node.latest["/replay_with_clock/state"].data == "finished"
            settle_until = monotonic() + 1.2
            while monotonic() < settle_until:
                rclpy.spin_once(node, timeout_sec=0.02)
                node.check_tf()
            assert node.clock[-1] == last and not node.latest.get("ready")
            assert "process has died" not in (output / "launch.log").read_text()
            assert all(values is not None for _, _, values in node.safe)
            assert node.count_publishers("/cmd_vel_safe") == 1
            report = analyze(args, node, first, last, frame_ends)
            if args.fault_manifest:
                assert stale_reply is not None and stale_reply.done() and not stale_reply.result().accepted
                assert (output / "launch.log").read_text().count("Lifecycle request completed: navigation pause") >= 3
                assert report["nonzero_safe_commands"] > 0, "No actual Nav2 commands reached the safety gate"
            report["stale_seed_rejected"] = bool(stale_reply is not None and stale_reply.done()
                                                 and not stale_reply.result().accepted)
            report["patch_image_sha256"] = manifest["map_grid"]["image_sha256"]
            report["icp_rate_hz"] = args.icp_rate_hz
            report["goal_attempted_epochs"] = sorted(attempted)
            report["clock_rollback_latched_lio"] = verify_clock_rollback(node, last, process)
            (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
            print(json.dumps(report, indent=2), flush=True)
            if not args.fault_manifest:
                assert report["faults"][0]["initial_seed_before_gap"], (
                    "The known gap occurred before an initial trusted map seed"
                )
    finally:
        for name, data in (("lio_status", node.lio_status), ("map_status", node.map_status),
                           ("motion_status", node.motion), ("safe_commands", node.safe),
                           ("local_poses", node.lio_poses), ("global_pose_stamps", node.localizations),
                           ("tf_checks", node.tf_matches), ("navigation_readiness", node.ready_events)):
            (output / f"{name}.json").write_text(json.dumps(data, indent=2) + "\n")
        node.goal.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--bag", type=Path, default=ROOT / "data/go2/t1.db3")
    parser.add_argument("--alignment", type=Path, default=ROOT / "data/go2/nav_map_patched/alignment.yaml")
    parser.add_argument("--fault-manifest", type=Path)
    parser.add_argument("--icp-rate-hz", type=float, default=3.0)
    run(parser.parse_args())
