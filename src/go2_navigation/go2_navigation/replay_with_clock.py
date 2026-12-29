"""Replay the original LiDAR and IMU CDR messages against the bag clock."""

from heapq import merge
import math
from time import monotonic_ns

import rclpy
from builtin_interfaces.msg import Time
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool

from ros2bag_extract.bag_reader import BagReader


TOPICS = {"/livox/lidar": PointCloud2, "/livox/imu": Imu}
NANOSECONDS_PER_SECOND = 1_000_000_000


class PlaybackClock:
    def __init__(self, first_ns, last_ns, rate):
        if first_ns <= 0 or last_ns < first_ns or not math.isfinite(rate) or rate <= 0:
            raise ValueError("Invalid recording time range or playback rate")
        self.position_ns = first_ns
        self.last_ns = last_ns
        self.rate = rate
        self.anchor_ns = None

    def at(self, wall_ns):
        if self.anchor_ns is None:
            return self.position_ns
        elapsed_ns = int((wall_ns - self.anchor_ns) * self.rate)
        return min(self.last_ns, self.position_ns + elapsed_ns)

    def start(self, wall_ns):
        if self.anchor_ns is None:
            self.anchor_ns = wall_ns

    def freeze(self, wall_ns):
        self.position_ns = self.at(wall_ns)
        self.anchor_ns = None


def ordered_records(bag, topics=TOPICS):
    """Merge the sqlite indices without loading the point-cloud payloads."""
    def records(topic):
        for message_id, storage_ns in bag.iter_index(topic):
            yield storage_ns, message_id, topic

    return merge(*(records(topic) for topic in topics))


class Replay(Node):
    def __init__(self):
        super().__init__("replay_with_clock")
        self.declare_parameter("bag_file", "")
        self.declare_parameter("rate", 1.0)
        self.declare_parameter("clock_hz", 100.0)
        self.declare_parameter("start_paused", False)
        self.declare_parameter("wait_for_subscribers", True)
        rate = self.get_parameter("rate").get_parameter_value().double_value
        clock_hz = self.get_parameter("clock_hz").get_parameter_value().double_value
        if not math.isfinite(clock_hz) or clock_hz <= 0:
            raise ValueError("clock_hz must be finite and positive")
        self.paused = self.get_parameter("start_paused").get_parameter_value().bool_value
        self.wait_for_subscribers = (
            self.get_parameter("wait_for_subscribers").get_parameter_value().bool_value
        )
        path = self.get_parameter("bag_file").get_parameter_value().string_value
        self.bag = BagReader(path)
        try:
            for topic, message in TOPICS.items():
                expected = f"sensor_msgs/msg/{message.__name__}"
                if (self.bag.type_of(topic) != expected or self.bag.count(topic) == 0
                        or self.bag.serialization_format(topic) != "cdr"):
                    raise ValueError(f"Expected nonempty CDR {expected} on {topic}")
            records = list(ordered_records(self.bag))
            first_ns, last_ns = records[0][0], records[-1][0]
            self.timeline = PlaybackClock(first_ns, last_ns, rate)
        except Exception:
            self.bag.close()
            raise

        self.data_publishers = {
            topic: self.create_publisher(message, topic, 20)
            for topic, message in TOPICS.items()
        }
        self.clock_pub = self.create_publisher(Clock, "/clock", 1)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, "~/state", status_qos)
        self.pause_service = self.create_service(SetBool, "~/pause", self.set_pause)
        self.steady_clock = RclClock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1.0 / clock_hz, self.tick, clock=self.steady_clock)
        self.records = iter(records)
        self.pending = next(self.records)
        self.state = ""
        self.published = dict.fromkeys(TOPICS, 0)
        self.get_logger().info(
            f"Replay loaded {len(records)} messages over {(last_ns-first_ns)/1e9:.3f} s "
            f"from {self.bag.path} at {rate:g}x"
        )

    def set_state(self, value):
        if value != self.state:
            self.state = value
            self.status_pub.publish(String(data=value))
            self.get_logger().info(f"Replay state: {value}")

    def set_pause(self, request, response):
        if self.pending is None:
            response.success = request.data
            response.message = "End of recording. Start a new launch to replay again."
        else:
            self.paused = request.data
            if self.paused:
                self.timeline.freeze(monotonic_ns())
                self.set_state("paused")
            response.success = True
            response.message = "Paused" if self.paused else "Playback enabled"
        return response

    def tick(self):
        wall_ns = monotonic_ns()
        if self.pending is None:
            self.set_state("finished")
        elif self.paused:
            self.set_state("paused")
        elif (self.wait_for_subscribers and self.timeline.anchor_ns is None
              and not all(pub.get_subscription_count() for pub in self.data_publishers.values())):
            self.set_state("waiting_for_subscribers")
        else:
            self.timeline.start(wall_ns)
            self.set_state("playing")

        clock_ns = self.timeline.at(wall_ns)
        sec, nanosec = divmod(clock_ns, NANOSECONDS_PER_SECOND)
        self.clock_pub.publish(Clock(clock=Time(sec=sec, nanosec=nanosec)))
        if self.state != "playing":
            return
        while self.pending is not None and self.pending[0] <= clock_ns:
            _, message_id, topic = self.pending
            # Foxy's rclpy accepts CDR bytes, including all original point fields.
            self.data_publishers[topic].publish(self.bag.fetch(message_id))
            self.published[topic] += 1
            self.pending = next(self.records, None)
        if self.pending is None:
            self.timeline.freeze(wall_ns)
            self.set_state("finished")
            self.get_logger().info(f"Replay published {self.published}")


def main():
    rclpy.init()
    node = None
    try:
        node = Replay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.bag.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
