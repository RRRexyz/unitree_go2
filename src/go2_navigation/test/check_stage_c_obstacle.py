#!/usr/bin/env python3
"""Test Nav2 marking, controlled clearing and stale-scan pause in an isolated scene."""

import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
from time import monotonic, monotonic_ns

import numpy as np
from numpy import cos, sin  # ty: ignore[missing-module-member]
import rclpy
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Vector3Stamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, PointCloud2, PointField

from check_adapter_synthetic import header, planar, pose_message
from check_stage_b_replay import transform
from check_stage_c_replay import Recorder, ROOT, cells, grid_array, launch_case
from go2_navigation.map_io import read_aligned_grid


class Scene:
    """A stationary robot and a removable low obstruction at a known range."""

    def __init__(self, node, map_transform, imu_height):
        self.clock = node.create_publisher(Clock, "/clock", 1)
        self.local = node.create_publisher(Odometry, "/Odometry", 20)
        self.global_pose = node.create_publisher(Odometry, "/localization", 20)
        self.cloud = node.create_publisher(PointCloud2, "/cloud_registered_body", 20)
        self.gravity = node.create_publisher(Vector3Stamped, "/lio/gravity", 20)
        self.extrinsic = node.create_publisher(TransformStamped, "/lio/lidar_in_body", 20)
        self.clear_scan = node.create_publisher(LaserScan, "/stage_c/verified_clear_scan", 10)
        self.x, self.y = 25.0, -32.6
        self.local_pose = np.eye(4)
        self.global_matrix = np.linalg.inv(map_transform) @ planar(self.x, self.y, 0.0, imu_height)
        angles = np.linspace(-math.pi, math.pi, 180, endpoint=False)
        self.floor = np.column_stack((2.0 * cos(angles), 2.0 * sin(angles),
                                      np.full(len(angles), -imu_height)))
        self.obstacle_range = 0.75
        self.obstacle = False
        self.scan_enabled = True
        self.clear = False
        self.verified_ray = None
        self.start = monotonic_ns()
        self.last_frame = 0
        self.clock_offset = 0

    def tick(self):
        stamp = 100 * 10**9 + (monotonic_ns() - self.start)
        sec, nanosec = divmod(stamp + self.clock_offset, 10**9)
        self.clock.publish(Clock(clock=Time(sec=sec, nanosec=nanosec)))
        if stamp - self.last_frame < 100_000_000:
            return
        self.last_frame = stamp
        self.local.publish(pose_message(self.local_pose, stamp, "camera_init"))
        self.global_pose.publish(pose_message(self.global_matrix, stamp, "map"))
        gravity = Vector3Stamped()
        header(gravity, stamp, "camera_init")
        gravity.vector.z = -9.81
        self.gravity.publish(gravity)
        if self.scan_enabled:
            extrinsic = TransformStamped()
            header(extrinsic, stamp, "body")
            extrinsic.child_frame_id = "livox_frame"
            extrinsic.transform.rotation.w = 1.0
            self.extrinsic.publish(extrinsic)
            points = self.floor
            if self.obstacle:
                points = np.vstack((points, [[self.obstacle_range, 0.0, -0.1]]))
            cloud = PointCloud2(width=len(points), height=1, is_dense=True, point_step=12,
                                row_step=12 * len(points))
            header(cloud, stamp, "body")
            cloud.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                            for i, name in enumerate("xyz")]
            cloud.data = points.astype("<f4").tobytes()
            self.cloud.publish(cloud)
        if self.clear and self.verified_ray is not None:
            header(self.verified_ray, stamp, "scan_nav")
            self.clear_scan.publish(self.verified_ray)


def run(args):
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    source_config = ROOT / "src/go2_navigation/config"
    adapter = yaml.safe_load((source_config / "adapter.yaml").read_text())
    params = adapter["nav_adapter"]["ros__parameters"]
    params["body_in_imu_translation"] = [0.0, 0.0, 0.0]
    params["body_in_imu_quaternion_xyzw"] = [0.0, 0.0, 0.0, 1.0]
    params["ground"]["estimate"] = False
    params["scan"]["filter_self"] = False
    adapter_file = output / "synthetic_adapter.yaml"
    adapter_file.write_text(yaml.safe_dump(adapter))
    nav = yaml.safe_load((source_config / "nav2_foxy.yaml").read_text())
    obstacles = nav["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]
    obstacles["observation_sources"] = "scan verified_clear"
    ray_source = deepcopy(obstacles["scan"])
    ray_source.update(topic="/stage_c/verified_clear_scan", marking=False, clearing=True,
                      expected_update_rate=0.0)
    obstacles["verified_clear"] = ray_source
    nav_file = output / "synthetic_nav2.yaml"
    nav_file.write_text(yaml.safe_dump(nav))
    static, map_config, manifest = read_aligned_grid(args.alignment)
    calibration = manifest["T_map_nav_map"]
    map_transform = transform((calibration["translation"], calibration["quaternion_xyzw"]))
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "133")
    os.environ["ROS_LOG_DIR"] = str(output / "ros")
    rclpy.init()
    node = Recorder()
    scene = Scene(node, map_transform, params["initial_imu_height_m"])

    def wait(predicate, seconds):
        end = monotonic() + seconds
        while monotonic() < end and process.poll() is None:
            scene.tick()
            rclpy.spin_once(node, timeout_sec=0.01)
            if predicate():
                return True
        return False

    def obstacle_cost():
        local = node.latest.get("/local_costmap/costmap")
        if local is None:
            return -1
        grid = grid_array(local)
        info = local.info
        origin = [info.origin.position.x, info.origin.position.y]
        _, index = cells([[scene.obstacle_range, 0.0]], origin, info.resolution, grid.shape)
        if not len(index[0]):
            return -1
        row, col = index[0][0], index[1][0]
        return int(grid[max(0, row-1):row+2, max(0, col-1):col+2].max())

    command = ["ros2", "launch", "go2_navigation", "navigation.launch.py", "use_sim_time:=true",
               f"map_alignment:={args.alignment.resolve()}", f"adapter_params:={adapter_file}",
               f"nav2_params:={nav_file}"]
    try:
        rclpy.spin_once(node, timeout_sec=0.6)
        if len(node.get_node_names()) > 1:
            raise RuntimeError("Use an unused local ROS domain")
        with launch_case(command, output / "launch.log") as process:
            assert wait(lambda: node.latest.get("ready") and obstacle_cost() == 0, 35), "Nav2 not ready"
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map_nav"
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = scene.x + 1.35, scene.y
            goal.pose.pose.orientation.w = 1.0
            print("Checking a straight baseline trajectory", flush=True)
            response = node.goal.send_goal_async(goal)
            assert wait(response.done, 4) and response.result().accepted
            handle = response.result()
            assert wait(lambda: any(command[2] > 0.08 for command in node.commands), 5), "No baseline motion"
            baseline = max(command[2] for command in node.commands)

            scene.obstacle = True
            assert wait(lambda: obstacle_cost() == 100, 3), "Dynamic obstacle was not marked"
            marked_scan = next((scan for scan in reversed(node.scans)
                                if any(math.isfinite(value) for value in scan.ranges)), None)
            assert marked_scan is not None, "Missing the original obstacle beam"
            # Trace the exact beam that marked the obstacle, including its bin
            # rounding at the costmap cell boundary. The fixture knows this
            # segment becomes free once the obstacle has been removed.
            scene.verified_ray = deepcopy(marked_scan)
            scene.verified_ray.ranges = [
                value + 0.70 if math.isfinite(value) else float("inf")
                for value in marked_scan.ranges
            ]
            marked = monotonic()
            print("Obstacle marked. Checking the local command response.", flush=True)
            assert wait(lambda: any(row[0] > marked and
                                    (row[2] < baseline - 0.04 or abs(row[3]) > 0.03 or abs(row[4]) > 0.06)
                                    for row in node.commands), 5), "No command response after marking"
            changed = next(row for row in node.commands if row[0] > marked and
                           (row[2] < baseline - 0.04 or abs(row[3]) > 0.03 or abs(row[4]) > 0.06))
            cancel = handle.cancel_goal_async()
            wait(cancel.done, 3)
            scene.obstacle = False
            wait(lambda: False, 1.1)
            assert obstacle_cost() == 100, "A missing return cleared the obstacle"
            scene.clear = True
            assert wait(lambda: obstacle_cost() == 0, 4), "Verified finite ray did not clear the mark"
            assert node.latest.get("ready"), "Clearing coincided with a lifecycle pause"
            scene.clear = False
            print("Verified finite ray cleared local obstacle. Checking a footprint over unknown space.", flush=True)
            resolution = map_config["resolution"]
            margin = math.ceil(0.5 / resolution) + 1
            unknown = np.argwhere(static[margin:-margin, margin:-margin] == -1)
            assert len(unknown), "Test map requires an unknown cell in its interior"
            row, col = unknown[0] + margin
            x, y = np.asarray(map_config["origin"][:2]) + (np.array([col, row]) + 0.5) * resolution
            scene.global_matrix = (
                np.linalg.inv(map_transform) @ planar(x, y, 0.0, params["initial_imu_height_m"])
            )

            def footprint_at_unknown():
                pose = node.current_pose()
                return pose is not None and math.hypot(pose.translation.x - x, pose.translation.y - y) < 0.01

            assert wait(footprint_at_unknown, 3), "Missing synthetic global pose over the unknown cell"
            global_before = node.latest["/global_costmap/costmap"]
            assert wait(lambda: node.latest["/global_costmap/costmap"] is not global_before, 3)
            global_grid = grid_array(node.latest["/global_costmap/costmap"])
            assert global_grid[row, col] == -1, "The robot footprint cleared a static unknown cell"
            assert node.latest.get("ready"), "The unknown-space check coincided with a lifecycle pause"
            print("Withholding the scan.", flush=True)
            scene.scan_enabled = False
            lost_at = monotonic()
            assert wait(lambda: node.latest.get("ready") is False, 2), "Lost scan did not block readiness"
            watchdog_s = monotonic() - lost_at
            end = monotonic() + 5
            while monotonic() < end:
                state = node.state_clients["controller_server"].call_async(GetState.Request())
                if wait(state.done, 1) and state.result().current_state.label == "inactive":
                    break
            else:
                raise AssertionError("Controller lifecycle did not pause")
            published_map = grid_array(node.latest["/map"])
            assert np.array_equal(published_map, static)
            global_grid = grid_array(node.latest["/global_costmap/costmap"])
            assert global_grid.shape == static.shape
            assert not ((static == -1) & (global_grid == 0)).any()
            scene.scan_enabled = True
            assert wait(lambda: node.latest.get("ready"), 6), "Fresh scan did not restore readiness"
            scene.clock_offset = 800_000_000
            print("Checking measurements that arrive regularly but are late on the ROS clock.", flush=True)

            def delayed_stream_blocked():
                if not node.diagnostics or node.latest.get("ready") is not False:
                    return False
                stamp, reason, values = node.diagnostics[-1]
                return (reason == "STALE_LOCAL_ODOMETRY" and float(values["local_age_s"]) < 0.20
                        and stamp - int(values["local_stamp_ns"]) > 300_000_000)

            assert wait(delayed_stream_blocked, 3), "Replay clock did not block late measurements"
            result = {
                "obstacle_marked": True, "baseline_vx_mps": baseline, "changed_twist": list(changed[2:]),
                "mark_persisted_without_return": True, "verified_finite_ray_cleared": True,
                "unknown_under_robot_footprint_preserved": True,
                "scan_loss_blocked_readiness_s": watchdog_s, "controller_paused": True,
                "late_measurements_blocked": True,
                "static_map_unknown_cells": int(np.count_nonzero(published_map == -1)),
                "unknown_cells_read_as_free": 0,
            }
            (output / "report.json").write_text(json.dumps(result, indent=2) + "\n")
            print(json.dumps(result, indent=2), flush=True)
    finally:
        node.goal.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--alignment", type=Path, default=ROOT / "data/go2/nav_map/alignment.yaml")
    run(parser.parse_args())
