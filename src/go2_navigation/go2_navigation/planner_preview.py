"""Display a fixed bag pose and send RViz goals to the Foxy global planner."""

from dataclasses import dataclass
import math
from time import monotonic
from typing import Optional, Tuple

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

from .planner_preview_scene import MAP_FRAME, ROBOT_FRAME, load_preview_scene


WAITING = "Waiting for map, fixed pose and active planner"
READY = "Ready to plan"
PLANNING = "Planning"
PATH_READY = "Global path ready"


@dataclass
class PlanRequest:
    number: int
    goal: PoseStamped
    deadline: float
    handle: Optional[ClientGoalHandle] = None


class PlannerPreview(Node):
    def __init__(self):
        super().__init__("planner_preview")
        alignment = self.declare_parameter("map_alignment", "").get_parameter_value().string_value
        snapshot = self.declare_parameter("snapshot", "").get_parameter_value().string_value
        self.scene = load_preview_scene(alignment, snapshot)
        self.map_matches = False
        self.costmap_at = -math.inf
        self.planner_at = -math.inf
        self.next_state_check = 0.0
        self.state_request: Optional[Tuple[Future, float]] = None
        self.ready = False
        self.status_text = ""
        self.number = 0
        self.queued: Optional[Tuple[int, PoseStamped]] = None
        self.active: Optional[PlanRequest] = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, "~/path", latched)
        self.pose_pub = self.create_publisher(PoseStamped, "~/robot_pose", latched)
        self.status_pub = self.create_publisher(String, "~/status", latched)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(Costmap, "/global_costmap/costmap_raw", self.on_costmap, latched)
        self.create_subscription(PoseStamped, "~/goal", self.on_goal, 1)
        self.planner = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.planner_state = self.create_client(GetState, "/planner_server/get_state")
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_robot_pose()
        self.clear_path()
        self.report(WAITING)
        self.create_timer(0.10, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def publish_robot_pose(self):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = MAP_FRAME
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.scene.position
        orientation = pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = self.scene.orientation

        transform = TransformStamped()
        transform.header = pose.header
        transform.child_frame_id = ROBOT_FRAME
        translation = transform.transform.translation
        translation.x, translation.y, translation.z = self.scene.position
        transform.transform.rotation = orientation
        self.static_tf.sendTransform(transform)
        self.pose_pub.publish(pose)

    def clear_path(self):
        path = Path()
        path.header.frame_id = MAP_FRAME
        path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(path)

    def report(self, message, warning=False):
        if message != self.status_text:
            self.status_text = message
            self.status_pub.publish(String(data=message))
            log = self.get_logger()
            if warning:
                log.warning(message)
            else:
                log.info(message)

    def on_map(self, message):
        info = message.info
        self.map_matches = self.scene.matches_geometry(
            message.header.frame_id, info.width, info.height, info.resolution, info.origin,
        ) and np.array_equal(np.asarray(message.data), self.scene.grid.ravel())
        if not self.map_matches:
            self.report("Received map does not match the verified preview map", warning=True)

    def on_costmap(self, message):
        meta = message.metadata
        matches = self.scene.matches_geometry(
            message.header.frame_id, meta.size_x, meta.size_y, meta.resolution, meta.origin,
        ) and len(message.data) == self.scene.grid.size
        self.costmap_at = monotonic() if matches else -math.inf

    def poll_planner(self, now):
        if self.state_request is not None:
            response, deadline = self.state_request
            if response.done():
                state = response.result() if response.exception() is None else None
                self.planner_at = (now if state and state.current_state.id == State.PRIMARY_STATE_ACTIVE
                                   else -math.inf)
                self.state_request = None
            elif now > deadline:
                self.planner_state.remove_pending_request(response)
                self.state_request = None
        if self.state_request is None and now >= self.next_state_check:
            self.next_state_check = now + 0.5
            if self.planner_state.service_is_ready():
                self.state_request = (self.planner_state.call_async(GetState.Request()), now + 1.0)

    def tick(self):
        now = monotonic()
        self.poll_planner(now)
        ready = (self.map_matches and now - self.costmap_at < 3.0 and now - self.planner_at < 1.5
                 and self.planner.server_is_ready() and self.tf.can_transform(MAP_FRAME, ROBOT_FRAME, Time()))
        if ready != self.ready:
            self.ready = ready
            if ready:
                self.report(READY)
            else:
                self.number += 1
                self.queued = None
                self.clear_path()
                self.report(WAITING, warning=True)

        request = self.active
        if request is not None and now > request.deadline:
            if request.handle is not None:
                request.handle.cancel_goal_async()
            self.finish(request, "Planning timed out")
            return
        if self.ready and self.active is None and self.queued is not None:
            self.send_plan(now)

    def on_goal(self, message):
        self.number += 1
        self.queued = None
        self.clear_path()
        if not self.ready:
            self.report(WAITING)
            return
        p, q = message.pose.position, message.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if message.header.frame_id != MAP_FRAME:
            self.report(f"Goal frame must be {MAP_FRAME}", warning=True)
            return
        if (not all(map(math.isfinite, values)) or abs(p.z) > 1e-3 or math.hypot(q.x, q.y) > 1e-3
                or not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=1e-3)):
            self.report("Goal must be a finite planar pose", warning=True)
            return
        occupancy = self.scene.occupancy(p.x, p.y)
        if occupancy != 0:
            reason = {None: "Goal is outside the map", -1: "Goal is in unknown space",
                      100: "Goal is occupied"}
            self.report(reason[occupancy], warning=True)
            return
        self.queued = self.number, message
        self.report(PLANNING)

    def send_plan(self, now):
        # There is one action in flight and at most one replacement click.
        assert self.queued is not None
        number, goal = self.queued
        self.queued = None
        request = PlanRequest(number, goal, now + 5.0)
        self.active = request
        future = self.planner.send_goal_async(ComputePathToPose.Goal(pose=goal, planner_id="GridBased"))
        future.add_done_callback(lambda response: self.on_response(request, response))

    def on_response(self, request, response):
        handle = response.result() if response.exception() is None else None
        if handle is None or not handle.accepted:
            self.finish(request, "Planner rejected the goal")
        elif request is not self.active:
            handle.cancel_goal_async()
        else:
            request.handle = handle
            handle.get_result_async().add_done_callback(lambda result: self.on_result(request, result))

    def on_result(self, request, response):
        result = response.result() if response.exception() is None else None
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            self.finish(request, "Nav2 could not find a path")
            return
        path = result.result.path
        if path.header.frame_id != MAP_FRAME or not path.poses:
            self.finish(request, "Nav2 returned an empty or invalid path")
            return
        endpoint, target = path.poses[-1].pose.position, request.goal.pose.position
        if not math.hypot(endpoint.x - target.x, endpoint.y - target.y) <= self.scene.resolution:
            self.finish(request, "Nav2 path did not reach the selected goal")
            return
        self.finish(request, PATH_READY, path)

    def finish(self, request, message, path=None):
        if request is not self.active:
            return
        self.active = None
        if self.ready and request.number == self.number:
            if path is not None:
                self.path_pub.publish(path)
            self.report(message, warning=path is None)


def main():
    rclpy.init()
    node = None
    try:
        node = PlannerPreview()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.planner.destroy()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
