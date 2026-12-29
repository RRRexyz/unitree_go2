"""Authorize fresh Nav2 commands for an explicitly armed offline receiver."""

from collections import deque
from time import monotonic, monotonic_ns

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from diagnostic_msgs.msg import DiagnosticArray
from fast_lio.msg import TrackingStatus as LioTracking
from geometry_msgs.msg import Twist
from nav2_msgs.msg import Costmap
from prior_map_localization.msg import TrackingStatus as MapTracking
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from .motion import COMMAND_TIMEOUT, STOPPED, bounded, planar_twist, speed_step, status_array, twist


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def goal_id(info):
    return bytes(info.goal_id.uuid)


class NavSupervisor(Node):
    def __init__(self):
        super().__init__("nav_supervisor")
        self.session = str(monotonic_ns())
        self.armed = False
        self.healthy = False
        self.goals_after_ns = 0
        self.goal = None
        self.follow_path = None
        self.pending_cancels = {}
        self.action_states = {}
        self.controller_states = {}
        self.used_controllers = deque(maxlen=64)
        self.clock_ns = 0
        self.clock_advanced = None
        self.clock_rewound = False
        self.nav_ready = None
        self.local_grid = None
        self.global_grid = None
        self.receiver = None
        self.lio = None
        self.map_tracking = None
        self.last_command = None
        self.last_output = STOPPED
        self.output_at = monotonic()
        self.reason = "DISARMED"
        self.stops = 0
        self.forwarded = 0
        self.invalid_commands = 0
        self.next_status = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.safe = self.create_publisher(Twist, "/cmd_vel_safe", 1)
        self.status = self.create_publisher(DiagnosticArray, "/nav_supervisor/status", 10)
        self.create_subscription(Bool, "/go2_navigation/ready", self.on_ready, latched)
        self.create_subscription(LioTracking, "/fast_lio/tracking_status", self.on_lio, latched)
        self.create_subscription(MapTracking, "/prior_map_localization/tracking_status", self.on_map, latched)
        self.create_subscription(Costmap, "/local_costmap/costmap_raw", self.on_local_costmap, latched)
        self.create_subscription(Costmap, "/global_costmap/costmap_raw", self.on_global_costmap, latched)
        self.create_subscription(DiagnosticArray, "/mock_motion_receiver/status", self.on_receiver, 5)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", self.on_navigate_status, latched)
        self.create_subscription(GoalStatusArray, "/follow_path/_action/status", self.on_controller_status, latched)
        self.create_subscription(Twist, "/cmd_vel_nav", self.on_command, 1)
        self.cancel_clients = {
            name: self.create_client(CancelGoal, f"/{name}/_action/cancel_goal")
            for name in ("navigate_to_pose", "follow_path")
        }
        self.create_service(SetBool, "~/arm", self.on_arm)
        self.timer = self.create_timer(0.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.safe.publish(Twist())

    def on_ready(self, msg):
        self.nav_ready = (monotonic(), msg.data)
        if not msg.data:
            self.interlock("NAVIGATION_PAUSED")

    def on_lio(self, msg):
        old = self.lio[1] if self.lio else None
        if old and old.session_id == msg.session_id and msg.sequence <= old.sequence:
            return
        self.lio = (monotonic(), msg)
        if msg.state != LioTracking.TRACKING or (
                old and (msg.session_id, msg.epoch) != (old.session_id, old.epoch)):
            self.interlock(msg.reason or "LIO_UNAVAILABLE")

    def on_map(self, msg):
        old = self.map_tracking[1] if self.map_tracking else None
        if old and old.instance_id == msg.instance_id and msg.sequence <= old.sequence:
            return
        self.map_tracking = (monotonic(), msg)
        if msg.state != MapTracking.TRACKING or (
                old and (msg.instance_id, msg.generation) != (old.instance_id, old.generation)):
            self.interlock(msg.reason or "MAP_TRACKING_UNAVAILABLE")

    def on_local_costmap(self, msg):
        if msg.header.frame_id == "odom_nav" and msg.metadata.size_x and msg.metadata.size_y:
            self.local_grid = monotonic(), stamp_ns(msg.header.stamp)

    def on_global_costmap(self, msg):
        if msg.header.frame_id == "map_nav" and msg.metadata.size_x and msg.metadata.size_y:
            self.global_grid = monotonic(), stamp_ns(msg.header.stamp)

    def on_receiver(self, msg):
        for status in msg.status:
            if status.name == "mock_motion_receiver":
                values = {item.key: item.value for item in status.values}
                self.receiver = monotonic(), values.get("available") == "true"

    def on_arm(self, request, response):
        if request.data and (self.receiver is None or not self.receiver[1]
                             or monotonic() - self.receiver[0] > 0.60):
            response.message = "The mock receiver must be available"
            return response
        self.armed = request.data
        self.interlock("WAIT_NAVIGATION" if self.armed else "DISARMED")
        response.success = True
        return response

    def on_navigate_status(self, msg):
        self.action_states = {goal_id(entry.goal_info): entry for entry in msg.status_list}
        if self.goal:
            entry = self.action_states.get(goal_id(self.goal))
            if entry is None or entry.status != GoalStatus.STATUS_EXECUTING:
                self.stop("GOAL_ENDED", cancel_goal=False)

    def on_controller_status(self, msg):
        self.controller_states = {goal_id(entry.goal_info): entry for entry in msg.status_list}
        if self.follow_path:
            entry = self.controller_states.get(goal_id(self.follow_path))
            if entry is None or entry.status != GoalStatus.STATUS_EXECUTING:
                self.follow_path = None
                self.stop_output("CONTROLLER_IDLE")

    def interlock(self, reason):
        was_ready = self.healthy or self.goal is not None or self.last_output != STOPPED
        self.healthy = False
        if was_ready:
            self.stop(reason)

    def stop_output(self, reason):
        if self.last_output != STOPPED:
            self.safe.publish(Twist())
            self.stops += 1
            self.get_logger().info(f"Stop requested: {reason}")
        self.last_output = STOPPED
        self.last_command = None
        self.output_at = monotonic()
        self.reason = reason
        self.emit_status()

    def stop(self, reason, cancel_goal=True):
        if self.goal and cancel_goal:
            self.pending_cancels["navigate_to_pose"] = self.goal
        if self.follow_path and cancel_goal:
            self.pending_cancels["follow_path"] = self.follow_path
        self.goals_after_ns = max(self.goals_after_ns, self.clock_ns)
        self.goal = None
        self.follow_path = None
        self.stop_output(reason)

    def feedback_fault(self, now):
        if not self.armed:
            return "DISARMED"
        if self.receiver is None or not self.receiver[1] or now - self.receiver[0] > 0.60:
            return "RECEIVER_UNAVAILABLE"
        if self.clock_rewound:
            return "REPLAY_CLOCK_REWOUND"
        if self.clock_advanced is None or now - self.clock_advanced > 0.30:
            return "REPLAY_CLOCK_STOPPED"
        if self.nav_ready is None or not self.nav_ready[1] or now - self.nav_ready[0] > 0.60:
            return "NAVIGATION_PAUSED"
        if self.lio is None or self.map_tracking is None:
            return "WAIT_LOCALIZATION"
        local_at, local = self.lio
        global_at, global_state = self.map_tracking
        if (now - min(local_at, global_at) > 0.75 or local.state != LioTracking.TRACKING
                or global_state.state != MapTracking.TRACKING or global_state.latest_pose_ns <= 0
                or not global_state.request_id
                or (local.session_id, local.epoch) != (global_state.session_id, global_state.epoch)):
            return "WAIT_LOCALIZATION"
        if (self.local_grid is None or now - self.local_grid[0] > 1.0
                or self.clock_ns - self.local_grid[1] > 900_000_000
                or self.global_grid is None or now - self.global_grid[0] > 2.0
                or self.clock_ns - self.global_grid[1] > 2_000_000_000):
            return "STALE_COSTMAP"
        return None

    def on_command(self, msg):
        now = monotonic()
        fault = self.feedback_fault(now)
        if fault:
            self.interlock(fault)
            return
        if not self.healthy or not self.goal or not self.follow_path:
            return
        values = planar_twist(msg)
        if values is None:
            self.invalid_commands += 1
            self.stop("INVALID_COMMAND")
            return
        if self.last_command is not None and now - self.last_command >= COMMAND_TIMEOUT:
            self.stop("CMD_VEL_NAV_TIMEOUT")
            return
        self.last_command = now
        self.last_output = STOPPED if values == STOPPED else speed_step(
            self.last_output, bounded(values), now - self.output_at
        )
        self.output_at = now
        self.safe.publish(twist(self.last_output))
        self.forwarded += 1
        self.reason = "FORWARDING"

    def tick(self):
        now = monotonic()
        stamp = self.get_clock().now().nanoseconds
        if stamp < self.clock_ns:
            self.clock_rewound = True
        if stamp > self.clock_ns:
            self.clock_ns, self.clock_advanced = stamp, now
        fault = self.feedback_fault(now)
        if fault:
            self.interlock(fault)
            if not self.goal and self.reason not in ("CMD_VEL_NAV_TIMEOUT", "INVALID_COMMAND"):
                self.reason = fault
        else:
            if not self.healthy:
                self.healthy = True
                self.goals_after_ns = self.clock_ns
                self.reason = "WAIT_NEW_GOAL"
            self.update_task()
            if self.last_command is not None and now - self.last_command >= COMMAND_TIMEOUT:
                self.stop("CMD_VEL_NAV_TIMEOUT")
        for name, info in list(self.pending_cancels.items()):
            client = self.cancel_clients[name]
            if client.service_is_ready():
                client.call_async(CancelGoal.Request(goal_info=info))
                del self.pending_cancels[name]
        if now >= self.next_status:
            self.emit_status()

    def update_task(self):
        if not self.goal:
            candidates = [entry.goal_info for entry in self.action_states.values()
                          if entry.status == GoalStatus.STATUS_EXECUTING
                          and stamp_ns(entry.goal_info.stamp) > self.goals_after_ns]
            if len(candidates) == 1:
                self.goal = candidates[0]
                self.reason = "WAIT_FOLLOW_PATH"
        if self.goal and not self.follow_path:
            start = stamp_ns(self.goal.stamp)
            candidates = [entry.goal_info for entry in self.controller_states.values()
                          if entry.status == GoalStatus.STATUS_EXECUTING and stamp_ns(entry.goal_info.stamp) >= start
                          and goal_id(entry.goal_info) not in self.used_controllers]
            if len(candidates) == 1:
                self.follow_path = candidates[0]
                self.used_controllers.append(goal_id(self.follow_path))
                self.output_at = monotonic() - 0.05
                self.reason = "WAIT_FRESH_COMMAND"
                self.emit_status()

    def emit_status(self):
        permitted = self.healthy and self.goal is not None and self.follow_path is not None
        token = self.session + ":" + goal_id(self.goal).hex() if permitted else ""
        self.status.publish(status_array(self, "nav_supervisor", self.reason, {
            "armed": str(self.armed).lower(), "ready": str(self.healthy).lower(), "permit": token,
            "forwarded": self.forwarded, "stops": self.stops, "invalid_commands": self.invalid_commands,
        }))
        self.next_status = monotonic() + 0.10


def main():
    rclpy.init()
    node = NavSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop("SUPERVISOR_SHUTDOWN")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
