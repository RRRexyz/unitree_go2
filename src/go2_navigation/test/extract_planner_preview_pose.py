#!/usr/bin/env python3
"""Extract the planner start pose from a Stage B capture and the original t2 IMU."""

import argparse
import json
import math
from pathlib import Path

import cv2  # ty: ignore[import-not-found]
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

from check_stage_b_replay import ROOT, planar, pose_tuple, transform
from go2_navigation.map_io import atomic_write, read_aligned_grid, sha256
from go2_navigation.planner_preview_scene import MAP_FRAME, ROBOT_FRAME
from ros2bag_extract.bag_reader import BagReader


PREFERRED_STAMP_NS = 1796891766611423254
STATIONARY_NS = 500_000_000


def read_stationary_window(bag_path):
    samples = []
    with BagReader(bag_path) as bag:
        imu = list(bag.iter_index("/livox/imu"))
        first = min(imu[0][1], next(bag.iter_index("/livox/lidar"))[1])
        for message_id, storage in reversed(imu):
            if imu[-1][1] - storage > 2 * STATIONARY_NS:
                break
            message = deserialize_message(bag.fetch(message_id), Imu)
            stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            g, a = message.angular_velocity, message.linear_acceleration
            samples.append((stamp, math.hypot(g.x, g.y, g.z), math.hypot(a.x, a.y, a.z)))

    end_ns = max(sample[0] for sample in samples)
    begin_ns = end_ns - STATIONARY_NS
    window = sorted(sample for sample in samples if sample[0] >= begin_ns)
    max_gap_ns = max((b[0] - a[0] for a, b in zip(window, window[1:])), default=0)
    if len(window) < 80 or max_gap_ns > 50_000_000:
        raise ValueError("The bag tail lacks continuous stationary IMU coverage")
    gyro, accel = np.asarray([sample[1:] for sample in window]).T
    gyro_p95 = float(np.percentile(gyro, 95))
    accel_norm = float(accel.mean())
    accel_rel_std = float(accel.std()) / accel_norm if accel_norm > 0 else math.inf
    if not (gyro_p95 < 0.05 and abs(accel_norm - 1.0) < 0.08 and accel_rel_std < 0.03):
        raise ValueError("The last 0.5 seconds of IMU measurements are not stationary")
    return first, {"begin_ns": begin_ns, "end_ns": end_ns, "imu_samples": len(window),
                   "max_imu_gap_ns": max_gap_ns, "gyro_p95_rad_s": gyro_p95,
                   "acceleration_norm_relative_std": accel_rel_std}


def reference_goal(start, yaw, grid, config):
    resolution = config["resolution"]
    origin = np.asarray(config["origin"][:2])
    clearance = cv2.distanceTransform((grid == 0).astype("uint8"), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    for offset in (0.0, 0.4, -0.4, 0.8, -0.8, math.pi):
        heading = yaw + offset
        goal = start + 1.4 * np.asarray([math.cos(heading), math.sin(heading)])
        points = np.linspace(start, goal, 30)
        i, j = ((points - origin) / resolution).astype(int).T
        if (points >= origin).all() and (i < grid.shape[1]).all() and (j < grid.shape[0]).all():
            if float(clearance[j, i].min()) * resolution >= 0.60:
                return [float(goal[0]), float(goal[1]), math.atan2(math.sin(heading), math.cos(heading))]
    raise ValueError("No preview goal with 0.60 m of map clearance near the recorded pose")


def extract(args):
    first, stationary = read_stationary_window(args.bag)
    grid, config, alignment = read_aligned_grid(args.map_alignment)
    transforms = json.loads((args.capture / "replay_poses.json").read_text())["nav_tf"]
    fixed = alignment["T_map_nav_map"]
    expected = transform((fixed["translation"], fixed["quaternion_xyzw"]))
    if not np.allclose(transform(transforms["map_nav->map"]["0"]), expected, atol=1e-8, rtol=0):
        raise ValueError("The captured pose uses a different map alignment")

    statuses = json.loads((args.capture / "adapter_status.json").read_text())
    ready = {int(row["global_stamp_ns"]) for row in statuses if row["ready_for_replay"] == "true"}
    local = transforms["odom_nav->base_footprint"]
    corrections = transforms["map_nav->odom_nav"]
    window = {key for key in local if stationary["begin_ns"] <= int(key) <= stationary["end_ns"]}
    candidates = [key for key in window & corrections.keys()
                  if any(abs(int(key) - stamp) <= 250_000_000 for stamp in ready)]
    if len(window) < 3 or not candidates:
        raise ValueError("The stationary window has no confirmed, time-matched navigation pose")

    key = min(candidates, key=lambda stamp: (abs(int(stamp) - args.stamp_ns), int(stamp)))
    local_xy = np.asarray([local[stamp][0][:2] for stamp in window])
    drift = float(np.linalg.norm(local_xy - local[key][0][:2], axis=1).max())
    if drift > 0.03:
        raise ValueError("The local pose moved more than 0.03 m in the stationary window")
    stationary["max_local_displacement_m"] = drift
    matrix = planar(transform(corrections[key]) @ transform(local[key]))
    position, quat = pose_tuple(matrix)
    heading = math.atan2(matrix[1, 0], matrix[0, 0])
    bag = args.bag.resolve()
    bag_path = bag.relative_to(ROOT) if ROOT in bag.parents else bag
    payload = {
        "schema_version": 1,
        "source": {"bag": str(bag_path), "bag_sha256": sha256(bag),
                   "first_storage_ns": first, "pose_measurement_ns": int(key),
                   "stationary_window": stationary},
        "map_image_sha256": alignment["map_grid"]["image_sha256"],
        "pose": {"frame_id": MAP_FRAME, "child_frame_id": ROBOT_FRAME,
                 "translation": list(map(float, position)), "quaternion_xyzw": list(map(float, quat))},
        "reference_goal_xy_yaw": reference_goal(matrix[:2, 3], heading, grid, config),
    }
    atomic_write(args.output, yaml.safe_dump(payload, sort_keys=False).encode("utf-8"))
    print(f"Saved the pose at {(int(key) - first) / 1e9:.3f} s to {args.output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path, required=True, help="Stage B replay output directory")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--bag", type=Path, default=ROOT / "data/go2/t2.db3")
    parser.add_argument("--map-alignment", type=Path, default=ROOT / "data/go2/nav_map_patched/alignment.yaml")
    parser.add_argument("--stamp-ns", type=int, default=PREFERRED_STAMP_NS)
    extract(parser.parse_args())
