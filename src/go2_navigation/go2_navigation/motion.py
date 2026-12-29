"""Shared limits and status formatting for the Stage D offline motion interface."""

import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist


STOPPED = (0.0, 0.0, 0.0)
COMMAND_TIMEOUT = 0.50


def planar_twist(message):
    values = (message.linear.x, message.linear.y, message.angular.z)
    other = (message.linear.z, message.angular.x, message.angular.y)
    if not all(math.isfinite(value) for value in values + other) or any(other):
        return None
    return values


def bounded(values):
    x, y, yaw = values
    x = min(0.20, max(-0.15, x))
    y = min(0.10, max(-0.10, y))
    scale = 0.20 / max(0.20, math.hypot(x, y))
    return x * scale, y * scale, min(0.40, max(-0.40, yaw))


def speed_step(previous, target, elapsed):
    dt = min(0.10, max(0.0, elapsed))
    return bounded(tuple(
        old + min(rate * dt, max(-rate * dt, new - old))
        for old, new, rate in zip(previous, target, (0.40, 0.30, 0.80))
    ))


def twist(values):
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = values
    return msg


def status_array(node, name, reason, values):
    status = DiagnosticStatus(name=name, hardware_id="go2_offline", message=reason)
    status.values = [KeyValue(key=key, value=str(value)) for key, value in values.items()]
    array = DiagnosticArray(status=[status])
    array.header.stamp = node.get_clock().now().to_msg()
    return array
