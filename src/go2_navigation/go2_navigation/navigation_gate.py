"""Drive the Nav2 lifecycle from adapter readiness using a steady watchdog."""

from time import monotonic

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool


class NavigationGate(Node):
    def __init__(self):
        super().__init__("navigation_gate")
        self.declare_parameter("replay_mode", False)
        self.declare_parameter("tracking_recovery", False)
        replay = self.get_parameter("replay_mode").get_parameter_value().bool_value
        self.recovery = self.get_parameter("tracking_recovery").value
        self.readiness_key = "ready_for_replay" if replay else "navigation_ready"
        self.adapter_received = None
        self.adapter_ready = False
        self.adapter_reason = "waiting for nav_adapter"
        self.ready_since = None
        self.unready_since = None
        self.map_active = False
        self.map_clock_start = None
        self.map_stamp = None
        self.navigation_configured = False
        self.navigation_active = False
        self.ready_published = None
        self.last_ready_sent = 0.0
        self.pending = None
        self.retry_after = 0.0
        self.map_client = self.create_client(
            ManageLifecycleNodes, "/lifecycle_manager_map/manage_nodes"
        )
        self.navigation_client = self.create_client(
            ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes"
        )
        self.adapter_subscription = self.create_subscription(
            DiagnosticArray, "/nav_adapter/status", self.adapter_status, 10
        )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_subscription = (
            self.create_subscription(OccupancyGrid, "/map", self.on_map, latched) if replay else None
        )
        self.readiness = self.create_publisher(Bool, "/go2_navigation/ready", latched)
        self.tracking_id = None
        self.costmaps_cleared = not self.recovery
        self.clear_requests = []
        self.cleared_stamp = None
        self.costmap_stamps = {scope: 0 for scope in ("local", "global")}
        self.clear_clients = []
        if self.recovery:
            self.clear_clients = [
                self.create_client(ClearEntireCostmap, f"/{scope}_costmap/clear_entirely_{scope}_costmap")
                for scope in self.costmap_stamps
            ]
            for scope in self.costmap_stamps:
                self.create_subscription(Costmap, f"/{scope}_costmap/costmap_raw",
                                         lambda msg, key=scope: self.on_costmap(msg, key), latched)
        self.watchdog = self.create_timer(
            0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def adapter_status(self, message):
        for status in message.status:
            if status.name == "nav_adapter":
                values = {item.key: item.value for item in status.values}
                self.adapter_ready = values.get(self.readiness_key) == "true"
                self.adapter_reason = status.message
                self.adapter_received = monotonic()
                if self.recovery:
                    identity = tuple(values.get(key) for key in (
                        "lio_session", "lio_epoch", "map_tracking_instance", "map_tracking_generation",
                    ))
                    if identity != self.tracking_id:
                        self.tracking_id = identity
                        self.costmaps_cleared = False
                        self.clear_requests = []
                        self.cleared_stamp = None
                return

    def on_costmap(self, message, scope):
        self.costmap_stamps[scope] = Time.from_msg(message.header.stamp).nanoseconds

    def refresh_costmaps(self, clock_now):
        if self.costmaps_cleared:
            return
        if self.cleared_stamp is not None:
            if all(stamp > self.cleared_stamp for stamp in self.costmap_stamps.values()):
                self.costmaps_cleared = True
                self.get_logger().info("Costmaps refreshed on the current localization generation")
            return
        if self.clear_requests:
            if all(future.done() for future in self.clear_requests):
                if all(future.exception() is None for future in self.clear_requests):
                    self.cleared_stamp = clock_now
                self.clear_requests = []
            return
        if all(client.service_is_ready() for client in self.clear_clients):
            self.clear_requests = [client.call_async(ClearEntireCostmap.Request()) for client in self.clear_clients]

    def on_map(self, message):
        self.map_stamp = Time.from_msg(message.header.stamp).nanoseconds

    def request(self, client, action, label):
        if client.service_is_ready():
            self.pending = (label, client.call_async(ManageLifecycleNodes.Request(command=action)))

    def finish_request(self, now):
        if self.pending is None:
            return
        label, future = self.pending
        if not future.done():
            return
        self.pending = None
        try:
            reply = future.result()
        except Exception as error:
            self.get_logger().error(f"{label}: {error}")
            reply = None
        if reply is None or not reply.success:
            self.retry_after = now + 1.0
            self.get_logger().warning(f"Lifecycle request failed: {label}")
            return
        if label == "map startup":
            self.map_active = True
        elif label == "map reset":
            self.map_active = False
            self.map_stamp = None
        elif label == "navigation pause":
            self.navigation_active = False
        else:
            self.navigation_configured = True
            self.navigation_active = True
        self.get_logger().info(f"Lifecycle request completed: {label}")

    def tick(self):
        now = monotonic()
        self.finish_request(now)
        fresh = self.adapter_received is not None and now - self.adapter_received < 0.6
        healthy = fresh and self.adapter_ready
        if healthy:
            if self.ready_since is None:
                self.ready_since = now
            self.unready_since = None
        else:
            self.ready_since = None
            if self.unready_since is None:
                self.unready_since = now
        clock_now = self.get_clock().now().nanoseconds
        lifecycle_ready = healthy and self.navigation_active and self.pending is None
        if self.recovery and lifecycle_ready:
            self.refresh_costmaps(clock_now)
        ready = lifecycle_ready and self.costmaps_cleared
        if ready != self.ready_published or (self.recovery and now - self.last_ready_sent >= 0.2):
            self.readiness.publish(Bool(data=ready))
            if ready != self.ready_published and not ready and self.navigation_active:
                reason = self.adapter_reason if fresh else "adapter diagnostics timed out"
                self.get_logger().warning(f"Navigation readiness lost: {reason}")
            self.ready_published = ready
            self.last_ready_sent = now
        if self.pending is not None or now < self.retry_after:
            return
        command = ManageLifecycleNodes.Request
        if not self.map_active:
            if clock_now > 0:
                if self.map_clock_start is None:
                    self.map_clock_start = clock_now
                self.request(self.map_client, command.STARTUP, "map startup")
            return
        if self.map_subscription is not None:
            if self.map_stamp is None or self.map_clock_start is None:
                return
            # MapServer can configure before its own /clock callback runs.
            # Keep its map out of Nav2 until the map has the replay epoch.
            if (self.map_stamp <= 0 or self.map_stamp < self.map_clock_start - 500_000_000
                    or self.map_stamp > clock_now + 500_000_000):
                self.request(self.map_client, command.RESET, "map reset")
                return
            self.destroy_subscription(self.map_subscription)
            self.map_subscription = None
        if self.navigation_active:
            if self.unready_since is not None and now - self.unready_since >= 0.35:
                self.request(self.navigation_client, command.PAUSE, "navigation pause")
        elif self.ready_since is not None and now - self.ready_since >= 0.2:
            if self.navigation_configured:
                self.request(self.navigation_client, command.RESUME, "navigation resume")
            else:
                self.request(self.navigation_client, command.STARTUP, "navigation startup")


def main():
    rclpy.init()
    node = NavigationGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
