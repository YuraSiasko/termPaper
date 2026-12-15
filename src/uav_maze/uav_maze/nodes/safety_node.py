"""Вузол безпеки: свіжість даних, критична відстань, аварійне завершення."""
import time

from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.safety import SafetyConfig, SafetyRules, valid_ranges
from . import common

WATCHED_STATES = ("TAKING_OFF", "HOVERING", "NAVIGATING", "HOLDING")


class SafetyNode(Node):

    def __init__(self):
        super().__init__("safety_monitor")
        p = common.declare(
            self, critical_distance=0.25, critical_count=3, odometry_timeout=2.0,
            scan_timeout=2.0, map_timeout=30.0, tf_timeout=5.0, clock_timeout=30.0)
        self.params = p
        self.rules = SafetyRules(SafetyConfig(
            p["critical_distance"], p["critical_count"],
            {"odometry": p["odometry_timeout"], "scan": p["scan_timeout"],
             "map": p["map_timeout"], "tf": p["tf_timeout"]}))
        self.state = None
        self.ready_sent = False
        self.aborted = False
        self.last_clock = (0.0, time.monotonic())

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.status_pub = self.create_publisher(String, "safety/status", common.LATCHED)
        self.create_subscription(Odometry, "odometry", lambda _: self.mark("odometry"), 10)
        self.create_subscription(OccupancyGrid, "map", lambda _: self.mark("map"),
                                 common.LATCHED)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, "mission/state", self.on_state, common.LATCHED)
        # Таймер іде за реальним часом, щоб помітити зупинку /clock.
        self.create_timer(0.2, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def mark(self, source):
        self.rules.mark(source, common.seconds(self))

    def on_state(self, message):
        self.state = message.data

    def on_scan(self, message):
        self.mark("scan")
        ranges = valid_ranges(message.ranges, message.range_min, message.range_max)
        if self.state == "NAVIGATING" and ranges:
            self.rules.add_distance(min(ranges))

    def step(self):
        self.mark_transform()
        if not self.ready_sent:
            self.report_ready()
        elif self.state in WATCHED_STATES and not self.aborted:
            reason = self.clock_violation() or self.rules.violation(common.seconds(self))
            if reason:
                self.aborted = True
                self.status_pub.publish(common.json_message(event="abort", reason=reason))
                self.get_logger().error(f"safe termination requested: {reason}")

    def mark_transform(self):
        try:
            stamp = self.tf_buffer.lookup_transform("map", "base_link", Time()).header.stamp
        except TransformException:
            return
        self.rules.mark("tf", stamp.sec + stamp.nanosec * 1e-9)

    def report_ready(self):
        if not self.rules.missing():
            self.ready_sent = True
            self.status_pub.publish(common.json_message(event="ready"))
            self.get_logger().info("odometry, LiDAR, map and TF are available")

    def clock_violation(self):
        now = common.seconds(self)
        if now != self.last_clock[0]:
            self.last_clock = (now, time.monotonic())
        elif time.monotonic() - self.last_clock[1] > self.params["clock_timeout"]:
            return "simulation clock stopped"
        return None


def main(args=None):
    common.run(SafetyNode, args)
