"""Receive the simulated motion stream and stop on an independent wall deadline."""

from time import monotonic

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from .motion import COMMAND_TIMEOUT, STOPPED, bounded, planar_twist, status_array


class MockMotionReceiver(Node):
    def __init__(self):
        super().__init__("mock_motion_receiver")
        self.permit = ""
        self.expired_permit = ""
        self.permit_at = None
        self.command_at = None
        self.velocity = STOPPED
        self.reason = "INITIAL_STOP"
        self.stops = 0
        self.applied = 0
        self.next_status = 0.0
        self.feedback = self.create_publisher(Twist, "~/velocity", 5)
        self.status = self.create_publisher(DiagnosticArray, "~/status", 10)
        self.create_subscription(DiagnosticArray, "/nav_supervisor/status", self.on_permit, 5)
        self.create_subscription(Twist, "/cmd_vel_safe", self.on_command, 1)
        self.timer = self.create_timer(0.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_permit(self, msg):
        for status in msg.status:
            if status.name == "nav_supervisor":
                values = {item.key: item.value for item in status.values}
                permit = values.get("permit", "")
                if permit != self.permit:
                    self.stop("PERMIT_CHANGED")
                self.permit, self.permit_at = permit, monotonic()
                return

    def on_command(self, msg):
        values = planar_twist(msg)
        if values == STOPPED:
            self.stop("ZERO_COMMAND")
            return
        if values is None or any(abs(x - y) > 1e-9 for x, y in zip(values, bounded(values))):
            self.stop("INVALID_SAFE_COMMAND")
            return
        now = monotonic()
        if (not self.permit or self.permit == self.expired_permit
                or self.permit_at is None or now - self.permit_at > 0.75):
            return
        if self.command_at is not None and now - self.command_at >= COMMAND_TIMEOUT:
            self.expire("CMD_VEL_SAFE_TIMEOUT")
            return
        self.velocity = values
        self.command_at = now
        self.applied += 1
        self.reason = "MOVE"
        self.feedback.publish(msg)

    def stop(self, reason):
        if self.velocity != STOPPED:
            self.velocity = STOPPED
            self.feedback.publish(Twist())
            self.stops += 1
            self.reason = reason
            self.get_logger().info(f"Mock StopMove: {reason}")
            self.emit_status()
        self.command_at = None

    def expire(self, reason):
        self.expired_permit = self.permit
        self.stop(reason)

    def tick(self):
        now = monotonic()
        if self.command_at is not None and now - self.command_at >= COMMAND_TIMEOUT:
            self.expire("CMD_VEL_SAFE_TIMEOUT")
        elif self.velocity != STOPPED and self.permit_at is not None and now - self.permit_at > 0.75:
            self.expire("SUPERVISOR_TIMEOUT")
        if now >= self.next_status:
            self.emit_status()

    def emit_status(self):
        self.status.publish(status_array(self, "mock_motion_receiver", self.reason, {
            "available": "true", "moving": str(self.velocity != STOPPED).lower(),
            "applied": self.applied, "stops": self.stops,
            "vx": self.velocity[0], "vy": self.velocity[1], "wz": self.velocity[2],
        }))
        self.next_status = monotonic() + 0.10


def main():
    rclpy.init()
    node = MockMotionReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
