#!/usr/bin/env python3
"""Exercise the supervisor and independent mock receiver on an isolated ROS graph."""

import argparse
from contextlib import ExitStack, contextmanager
import json
import math
import os
from pathlib import Path
import subprocess
import time

import rclpy
from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray
from fast_lio.msg import TrackingStatus as LioTracking
from geometry_msgs.msg import Twist
from nav2_msgs.msg import Costmap
from prior_map_localization.msg import TrackingStatus as MapTracking
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from unique_identifier_msgs.msg import UUID

from go2_navigation.motion import STOPPED, planar_twist, twist


LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def message_time(stamp):
    sec, nanosec = divmod(stamp, 10**9)
    return Time(sec=sec, nanosec=nanosec)


@contextmanager
def worker(executable, output):
    binary = Path(get_package_prefix("go2_navigation")) / "lib/go2_navigation" / executable
    with (output / (executable + ".log")).open("w") as log:
        process = subprocess.Popen([str(binary), "--ros-args", "-p", "use_sim_time:=true"],
                                   stdout=log, stderr=subprocess.STDOUT)
        try:
            yield process
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


class Fixture(Node):
    def __init__(self):
        super().__init__("stage_d_motion_fixture")
        self.boot = time.monotonic_ns()
        self.stamp = 0
        self.clock_offset_ns = 0
        self.frozen = False
        self.seq = 0
        self.local_epoch = 0
        self.local_healthy = True
        self.global_generation = 1
        self.global_healthy = True
        self.parent_goal = None
        self.child_goal = None
        self.parent_status = GoalStatus.STATUS_EXECUTING
        self.next_id = 0
        self.command = None
        self.last_input = None
        self.next_frame = 0.0
        self.next_command = 0.0
        self.latest = {}
        self.events = []
        self.safe = []
        self.clock = self.create_publisher(Clock, "/clock", 1)
        self.ready = self.create_publisher(Bool, "/go2_navigation/ready", LATCHED)
        self.lio = self.create_publisher(LioTracking, "/fast_lio/tracking_status", LATCHED)
        self.prior = self.create_publisher(MapTracking, "/prior_map_localization/tracking_status", LATCHED)
        self.local = self.create_publisher(Costmap, "/local_costmap/costmap_raw", LATCHED)
        self.global_map = self.create_publisher(Costmap, "/global_costmap/costmap_raw", LATCHED)
        self.navigate = self.create_publisher(GoalStatusArray, "/navigate_to_pose/_action/status", LATCHED)
        self.follow = self.create_publisher(GoalStatusArray, "/follow_path/_action/status", LATCHED)
        self.commands = self.create_publisher(Twist, "/cmd_vel_nav", 1)
        self.arm = self.create_client(SetBool, "/nav_supervisor/arm")
        self.create_subscription(Twist, "/cmd_vel_safe", self.on_safe, 20)
        self.create_subscription(DiagnosticArray, "/nav_supervisor/status", self.on_status, 20)
        self.create_subscription(DiagnosticArray, "/mock_motion_receiver/status", self.on_status, 20)

    def on_safe(self, message):
        self.safe.append((time.monotonic(), planar_twist(message)))

    def on_status(self, message):
        for status in message.status:
            values = {item.key: item.value for item in status.values}
            self.latest[status.name] = status.message, values
            self.events.append((time.monotonic(), status.name, status.message, values))

    def new_goal(self):
        def info():
            self.next_id += 1
            return GoalInfo(goal_id=UUID(uuid=list(self.next_id.to_bytes(16, "big"))),
                            stamp=message_time(self.stamp))
        self.parent_goal = info()
        self.child_goal = info()
        self.parent_status = GoalStatus.STATUS_EXECUTING
        self.next_frame = 0.0

    def tick(self):
        now = time.monotonic()
        if not self.frozen:
            self.stamp = 200 * 10**9 + time.monotonic_ns() - self.boot + self.clock_offset_ns
        stamp = message_time(self.stamp)
        self.clock.publish(Clock(clock=stamp))
        if now >= self.next_frame:
            self.next_frame = now + 0.06
            self.seq += 1
            self.ready.publish(Bool(data=True))
            self.lio.publish(LioTracking(session_id="motion_fixture", epoch=self.local_epoch, sequence=self.seq,
                                         state=LioTracking.TRACKING if self.local_healthy else LioTracking.LOST,
                                         reason="TRACKING" if self.local_healthy else "LOCAL_ESTIMATE_JUMP",
                                         first_valid_ns=200 * 10**9,
                                         last_valid_ns=self.stamp))
            state = MapTracking.TRACKING if self.global_healthy else MapTracking.WAIT_SEED
            self.prior.publish(MapTracking(session_id="motion_fixture", epoch=self.local_epoch, instance_id="prior_fixture",
                                           generation=self.global_generation, sequence=self.seq, state=state,
                                           reason="TRACKING" if self.global_healthy else "GLOBAL_CORRECTION_TIMEOUT",
                                           first_valid_ns=200 * 10**9, latest_pose_ns=self.stamp,
                                           last_correction_ns=self.stamp, request_id=self.global_generation))
            local = Costmap()
            local.header.stamp, local.header.frame_id = stamp, "odom_nav"
            local.metadata.size_x = local.metadata.size_y = 1
            self.local.publish(local)
            global_grid = Costmap()
            global_grid.header.stamp, global_grid.header.frame_id = stamp, "map_nav"
            global_grid.metadata.size_x = global_grid.metadata.size_y = 1
            self.global_map.publish(global_grid)
            if self.parent_goal is not None:
                self.navigate.publish(GoalStatusArray(status_list=[
                    GoalStatus(goal_info=self.parent_goal, status=self.parent_status)
                ]))
                self.follow.publish(GoalStatusArray(status_list=[
                    GoalStatus(goal_info=self.child_goal, status=GoalStatus.STATUS_EXECUTING)
                ]))
        if self.command is not None and now >= self.next_command:
            self.next_command = now + 0.05
            self.last_input = now
            self.commands.publish(twist(self.command))

    def wait(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.tick()
            rclpy.spin_once(self, timeout_sec=0.01)
            if predicate():
                return True
        return False

    def moving(self):
        return self.latest.get("mock_motion_receiver", ("", {}))[1].get("moving") == "true"

    def supervisor_ready(self):
        return self.latest.get("nav_supervisor", ("", {}))[1].get("ready") == "true"

    def reason_since(self, process, reason, since):
        return next((when for when, name, text, _ in self.events
                     if when >= since and name == process and text == reason), None)


def run(output):
    output.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "162")
    os.environ["ROS_LOG_DIR"] = str(output / "ros")
    rclpy.init()
    node = Fixture()
    results = {}
    try:
        rclpy.spin_once(node, timeout_sec=0.5)
        assert len(node.get_node_names()) == 1, "Use an unused local ROS domain"
        with ExitStack() as stack:
            supervisor = stack.enter_context(worker("nav_supervisor", output))
            receiver = stack.enter_context(worker("mock_motion_receiver", output))
            assert node.wait(lambda: node.arm.service_is_ready() and "mock_motion_receiver" in node.latest, 8)
            node.command = (1.0, -0.7, 1.2)
            node.wait(lambda: False, 0.30)
            assert all(values == STOPPED for _, values in node.safe)
            arm = node.arm.call_async(SetBool.Request(data=True))
            assert node.wait(arm.done, 3) and arm.result().success
            assert node.wait(node.supervisor_ready, 4)

            def start_motion():
                assert node.wait(node.supervisor_ready, 4), "Supervisor did not regain readiness"
                node.wait(lambda: False, 0.10)
                node.new_goal()
                node.command = (1.0, -0.7, 1.2)
                assert node.wait(node.moving, 3), "Mock actuator did not move"

            start_motion()
            node.wait(lambda: False, 0.85)
            moving = [values for _, values in node.safe if values != STOPPED]
            assert len(moving) > 4 and all(values is not None for values in moving)
            assert all(-0.15 <= x <= 0.20 and abs(y) <= 0.10 and abs(yaw) <= 0.40
                       and math.hypot(x, y) <= 0.20001 for x, y, yaw in moving)
            results["peak_bounded_twist"] = max(moving, key=lambda item: math.hypot(*item[:2]))

            invalid_at = time.monotonic()
            node.command = (float("nan"), 0.0, 0.0)
            assert node.wait(lambda: node.reason_since("nav_supervisor", "INVALID_COMMAND", invalid_at), 1)
            assert node.wait(lambda: not node.moving(), 1)
            results["invalid_command_stopped"] = True

            start_motion()
            node.command = None
            last_input = node.last_input
            assert node.wait(lambda: node.reason_since("nav_supervisor", "CMD_VEL_NAV_TIMEOUT", last_input), 1.1)
            stop_time = next(when for when, values in node.safe if when >= last_input and values == STOPPED)
            results["upstream_timeout_s"] = stop_time - last_input
            assert 0.43 <= results["upstream_timeout_s"] <= 0.70
            assert node.wait(lambda: not node.moving(), 1)
            repeat_at = time.monotonic()
            node.command = (1.0, -0.7, 1.2)
            node.wait(lambda: False, 0.80)
            assert all(values == STOPPED for when, values in node.safe if when >= repeat_at)
            results["old_task_repeated_commands_blocked"] = True

            start_motion()
            node.parent_status = GoalStatus.STATUS_CANCELING
            node.next_frame = 0.0
            canceled = time.monotonic()
            assert node.wait(lambda: not node.moving(), 0.40)
            results["cancellation_stop_s"] = time.monotonic() - canceled

            start_motion()
            node.global_healthy = False
            node.global_generation += 1
            node.next_frame = 0.0
            failed = time.monotonic()
            assert node.wait(lambda: not node.moving(), 0.45)
            results["global_loss_stop_s"] = time.monotonic() - failed
            node.global_healthy = True
            assert node.wait(node.supervisor_ready, 3)
            node.wait(lambda: False, 0.40)
            assert not node.moving()

            start_motion()
            node.local_healthy = False
            node.local_epoch += 1
            node.next_frame = 0.0
            jumped = time.monotonic()
            assert node.wait(lambda: not node.moving(), 0.40)
            results["local_jump_stop_s"] = time.monotonic() - jumped
            node.local_healthy = True
            node.global_generation += 1
            assert node.wait(node.supervisor_ready, 3)
            node.wait(lambda: False, 0.35)
            assert not node.moving()

            start_motion()
            node.frozen = True
            paused = time.monotonic()
            assert node.wait(lambda: not node.moving(), 0.70)
            results["frozen_clock_stop_s"] = time.monotonic() - paused
            node.frozen = False

            start_motion()
            last_safe = next(when for when, values in reversed(node.safe) if values != STOPPED)
            supervisor.kill()
            supervisor.wait(timeout=4)
            assert receiver.poll() is None
            assert node.wait(lambda: node.reason_since("mock_motion_receiver", "CMD_VEL_SAFE_TIMEOUT", last_safe), 1.2)
            stopped = node.reason_since("mock_motion_receiver", "CMD_VEL_SAFE_TIMEOUT", last_safe)
            results["independent_receiver_timeout_s"] = stopped - last_safe
            assert 0.43 <= results["independent_receiver_timeout_s"] <= 0.75 and not node.moving()
            results["supervisor_disconnect_passed"] = True

            applied = node.latest["mock_motion_receiver"][1]["applied"]
            old_publisher = node.create_publisher(Twist, "/cmd_vel_safe", 1)
            assert node.wait(lambda: old_publisher.get_subscription_count() >= 2, 0.4)
            for _ in range(6):
                old_publisher.publish(twist((0.10, 0.0, 0.0)))
                node.wait(lambda: False, 0.04)
            assert not node.moving() and node.latest["mock_motion_receiver"][1]["applied"] == applied
            node.destroy_publisher(old_publisher)
            results["expired_safe_commands_blocked_by_receiver"] = True

            resumed_output = output / "restarted_supervisor"
            resumed_output.mkdir(exist_ok=True)
            stack.enter_context(worker("nav_supervisor", resumed_output))
            started = time.monotonic()
            assert node.wait(lambda: node.reason_since("nav_supervisor", "DISARMED", started)
                             and node.arm.service_is_ready(), 5)
            arm = node.arm.call_async(SetBool.Request(data=True))
            assert node.wait(arm.done, 3) and arm.result().success
            start_motion()
            rewound = time.monotonic()
            node.clock_offset_ns -= 1_000_000_000
            assert node.wait(lambda: node.reason_since("nav_supervisor", "REPLAY_CLOCK_REWOUND", rewound)
                             and not node.moving(), 0.5)
            results["clock_rewind_stop_s"] = time.monotonic() - rewound
            node.clock_offset_ns = 0
            node.new_goal()
            node.wait(lambda: False, 0.40)
            assert not node.supervisor_ready() and not node.moving()
            results["clock_rewind_blocks_resume"] = True
    finally:
        (output / "motion_events.json").write_text(json.dumps(node.events, indent=2) + "\n")
        (output / "safe_commands.json").write_text(json.dumps(node.safe, indent=2, allow_nan=False) + "\n")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    (output / "report.json").write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results, indent=2), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    run(parser.parse_args().output_dir.resolve())
