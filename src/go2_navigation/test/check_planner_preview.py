#!/usr/bin/env python3
"""Verify the planner preview through its ROS topics or the actual RViz goal tool."""

import argparse
import json
import math
import os
from pathlib import Path

import cv2  # ty: ignore[import-not-found]
import numpy as np
from numpy import isfinite  # ty: ignore[missing-module-member]
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Path as PathMessage
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from check_stage_c_replay import LATCHED, ROOT, cells, grid_array, launch_case, sample_path, until
from go2_navigation.planner_preview import PATH_READY, READY
from go2_navigation.planner_preview_scene import MAP_FRAME, ROBOT_FRAME, load_preview_scene


GOAL_TOPIC = "/planner_preview/goal"


class Observer(Node):
    def __init__(self):
        super().__init__("planner_preview_check")
        self.latest = {}
        self.targets = []
        self.native_paths = []
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        for topic, cls in (("/map", OccupancyGrid), ("/global_costmap/costmap_raw", Costmap),
                           ("/planner_preview/path", PathMessage), ("/planner_preview/robot_pose", PoseStamped),
                           ("/planner_preview/status", String)):
            self.create_subscription(cls, topic, lambda msg, name=topic: self.latest.update({name: msg}), LATCHED)
        self.create_subscription(PoseStamped, GOAL_TOPIC, self.targets.append, 10)
        self.create_subscription(PathMessage, "/plan", self.native_paths.append, 10)

    def robot_transform(self):
        tf = self.tf.lookup_transform(MAP_FRAME, ROBOT_FRAME, Time()).transform
        t, r = tf.translation, tf.rotation
        return (t.x, t.y, t.z, r.x, r.y, r.z, r.w)


def goal_message(node, point, frame=MAP_FRAME):
    x, y, yaw = point
    message = PoseStamped()
    message.header.frame_id = frame
    message.header.stamp = node.get_clock().now().to_msg()
    message.pose.position.x = float(x)
    message.pose.position.y = float(y)
    message.pose.orientation.z = math.sin(yaw / 2.0)
    message.pose.orientation.w = math.cos(yaw / 2.0)
    return message


def path_metrics(path, target, scene, costmap):
    xy = np.asarray([[sample.pose.position.x, sample.pose.position.y] for sample in path.poses])
    assert path.header.frame_id == MAP_FRAME and len(xy) >= 2 and isfinite(xy).all()
    assert math.dist(xy[0], scene.position[:2]) <= 0.15
    assert math.dist(xy[-1], target) <= 0.10
    samples = sample_path(xy, step=0.05)
    inside, indexes = cells(samples, scene.origin, scene.resolution, scene.grid.shape)
    assert inside.all() and (scene.grid[indexes] == 0).all(), "Path crossed unknown or occupied static cells"
    cost = np.asarray(costmap.data).reshape(scene.grid.shape)
    assert (cost[indexes] < 253).all(), "Path crossed an inscribed, lethal or unknown costmap cell"
    return {"target_xy_m": list(map(float, target)), "pose_count": len(xy),
            "sample_count": len(samples), "length_m": float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
            "points_xy_m": xy.tolist()}


def check_ready(node, scene, wait):
    assert wait(lambda: node.latest.get("/planner_preview/status", String()).data == READY, 20)
    assert wait(lambda: all(key in node.latest for key in ("/map", "/planner_preview/robot_pose",
                                                           "/global_costmap/costmap_raw"))
                and node.tf.can_transform(MAP_FRAME, ROBOT_FRAME, Time()), 5)
    map_message = node.latest["/map"]
    assert np.array_equal(grid_array(map_message), scene.grid)
    info = map_message.info
    assert scene.matches_geometry(map_message.header.frame_id, info.width, info.height, info.resolution, info.origin)
    pose = node.latest["/planner_preview/robot_pose"]
    p, q = pose.pose.position, pose.pose.orientation
    assert pose.header.frame_id == MAP_FRAME
    assert (p.x, p.y, p.z, q.x, q.y, q.z, q.w) == node.robot_transform()
    assert node.robot_transform() == (*scene.position, *scene.orientation)


def headless_cases(node, scene, wait, hold_seconds):
    pub = node.create_publisher(PoseStamped, GOAL_TOPIC, 10)
    assert wait(lambda: pub.get_subscription_count() >= 2, 5)
    metrics = []

    def plan(point):
        pub.publish(goal_message(node, point))
        metrics.append(wait_for_plan(node, scene, wait, point[:2]))

    def reject(point, reason, frame=MAP_FRAME):
        previous = node.latest["/planner_preview/path"]
        pub.publish(goal_message(node, point, frame))
        assert wait(lambda: node.latest["/planner_preview/status"].data == reason
                    and node.latest["/planner_preview/path"] is not previous
                    and not node.latest["/planner_preview/path"].poses, 6), reason

    plan(scene.reference_goal)
    second = (scene.reference_goal[0] + 0.4, scene.reference_goal[1] + 0.6, scene.reference_goal[2])
    pub.publish(goal_message(node, scene.reference_goal))
    plan(second)
    reject(scene.reference_goal, f"Goal frame must be {MAP_FRAME}", "odom_nav")
    reject((scene.origin[0] - 1, scene.origin[1], 0), "Goal is outside the map")
    reject((1e308, scene.origin[1], 0), "Goal is outside the map")

    def center(j, i):
        # An interior quarter-cell agrees with both grid indexing and Foxy NavFn rounding.
        return (scene.origin[0] + (i + 0.25) * scene.resolution,
                scene.origin[1] + (j + 0.25) * scene.resolution, 0.0)

    for value, cause in ((-1, "Goal is in unknown space"), (100, "Goal is occupied")):
        reject(center(*np.argwhere(scene.grid == value)[0]), cause)

    costmap = node.latest["/global_costmap/costmap_raw"]
    cost = np.asarray(costmap.data).reshape(scene.grid.shape)
    traversable = ((scene.grid == 0) & (cost < 253)).astype("uint8")
    _, labels = cv2.connectedComponents(traversable, connectivity=8)
    _, start = cells([scene.position[:2]], scene.origin, scene.resolution, scene.grid.shape)
    unreachable = np.argwhere((labels > 0) & (labels != labels[start][0]))
    assert len(unreachable), "The preview costmap has no disconnected free region"
    reject(center(*unreachable[len(unreachable) // 2]), "Nav2 could not find a path")
    if hold_seconds:
        print(f"Holding the fixed pose for {hold_seconds:g} seconds.", flush=True)
        wait(lambda: False, hold_seconds)
        assert node.robot_transform() == (*scene.position, *scene.orientation)
    plan(scene.reference_goal)
    return metrics


def wait_for_plan(node, scene, wait, xy):
    def current_plan():
        path = node.latest.get("/planner_preview/path")
        if path is None or not path.poses or node.latest["/planner_preview/status"].data != PATH_READY:
            return False
        end = path.poses[-1].pose.position
        return math.dist((end.x, end.y), xy) <= 0.1 and path in node.native_paths

    assert wait(current_plan, 7), "No matching path from the live Nav2 planner"
    return path_metrics(node.latest["/planner_preview/path"], xy, scene, node.latest["/global_costmap/costmap_raw"])


def rviz_cases(node, scene, wait, hold_seconds):
    results = []
    for index in range(2):
        previous = len(node.targets)
        print(f"RViz ready for target {index + 1}. Select 2D Goal Pose and drag in a free area.", flush=True)
        assert wait(lambda: len(node.targets) > previous, 45), "No goal received from RViz"
        assert [info.node_name for info in node.get_publishers_info_by_topic(GOAL_TOPIC)] == ["rviz2"]
        p = node.targets[-1].pose.position
        results.append(wait_for_plan(node, scene, wait, (p.x, p.y)))
        print(f"RViz target {index + 1} produced a {results[-1]['length_m']:.2f} m global path.", flush=True)
        assert node.robot_transform() == (*scene.position, *scene.orientation)
    assert math.dist(results[0]["target_xy_m"], results[1]["target_xy_m"]) > 0.15
    if hold_seconds:
        wait(lambda: False, hold_seconds)
    return results


def run(args):
    args.output_dir.mkdir(parents=True, exist_ok=True)
    scene = load_preview_scene(args.map_alignment, args.snapshot)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "170")
    os.environ["ROS_LOG_DIR"] = str(args.output_dir.resolve() / "ros")
    command = ["ros2", "launch", "go2_navigation", "planner_preview.launch.py",
               f"map_alignment:={args.map_alignment.resolve()}", f"snapshot:={args.snapshot.resolve()}",
               f"rviz:={str(args.rviz).lower()}"]
    rclpy.init()
    node = Observer()
    try:
        rclpy.spin_once(node, timeout_sec=0.8)
        assert len(node.get_node_names()) == 1, "Use an unused local ROS domain"
        with launch_case(command, args.output_dir / "launch.log") as process:
            def wait(predicate, seconds):
                return until(node, predicate, seconds, process)

            check_ready(node, scene, wait)
            before = node.robot_transform()
            cases = rviz_cases if args.rviz else headless_cases
            plans = cases(node, scene, wait, args.hold_seconds)
            after = node.robot_transform()
            assert before == after and process.poll() is None
            velocity_publishers = {topic: node.count_publishers(topic)
                                   for topic in ("/cmd_vel", "/cmd_vel_nav", "/cmd_vel_safe")}
            assert not any(velocity_publishers.values())
            source = yaml.safe_load(args.snapshot.read_text())
            summary = {"rviz_goal_tool": args.rviz, "source_measurement_ns": source["source"]["pose_measurement_ns"],
                       "map_image_sha256": source["map_image_sha256"], "fixed_pose": before,
                       "hold_seconds": args.hold_seconds, "velocity_publishers": velocity_publishers,
                       "plans": plans}
            data = json.dumps(summary, indent=2) + "\n"
            (args.output_dir / "report.json").write_text(data)
            print(f"Verified {len(plans)} Nav2 paths and an unchanged fixed robot pose.", flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--map-alignment", type=Path, default=ROOT / "data/go2/nav_map_patched/alignment.yaml")
    parser.add_argument("--snapshot", type=Path, default=ROOT / "src/go2_navigation/config/planner_preview_pose.yaml")
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--hold-seconds", type=float, default=0.0)
    run(parser.parse_args())
