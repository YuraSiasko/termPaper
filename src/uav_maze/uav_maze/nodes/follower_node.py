"""Вузол виконання шляху: команди швидкості для ArduPilot."""
import math

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ..core.safety import sector_minimum
from ..core.tracking import PathTracker, TrackerConfig
from . import common


class FollowerNode(Node):

    def __init__(self):
        super().__init__("follower")
        p = common.declare(
            self, max_speed=0.5, min_speed=0.10, approach_gain=0.5, corner_speed=0.15,
            cross_gain=0.8, max_acceleration=0.4, control_period=0.05,
            stop_distance=0.35, stop_sector=0.5)
        self.params = p
        self.tracker = PathTracker(TrackerConfig(
            max_speed=p["max_speed"], min_speed=p["min_speed"],
            approach_gain=p["approach_gain"], corner_speed=p["corner_speed"],
            cross_gain=p["cross_gain"], max_acceleration=p["max_acceleration"]))
        self.position = None
        self.yaw = 0.0
        self.scan = None
        self.enabled = False

        self.cmd_pub = self.create_publisher(TwistStamped, "ap/v1/cmd_vel", 10)
        self.event_pub = self.create_publisher(String, "follower/events", common.EVENTS)
        self.create_subscription(Path, "planner/path", self.on_path, common.LATCHED)
        self.create_subscription(Odometry, "odometry", self.on_odometry, 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, "mission/state", self.on_state, common.LATCHED)
        self.create_timer(p["control_period"], self.step)

    def on_path(self, message):
        self.tracker.set_path(common.points_of(message))

    def on_odometry(self, message):
        pose = message.pose.pose
        self.position = (pose.position.x, pose.position.y)
        self.yaw = common.yaw_of(pose.orientation)

    def on_scan(self, message):
        self.scan = message

    def on_state(self, message):
        """Команди дозволені лише в польоті; після посадки вузол мовчить."""
        self.enabled = message.data in ("NAVIGATING", "HOLDING")
        if message.data != "NAVIGATING":
            self.tracker.clear()

    def step(self):
        if not self.enabled or self.position is None:
            return
        vx, vy = self.tracker.command(self.position, self.params["control_period"])
        if self.tracker.active and self.obstacle_ahead(vx, vy):
            self.tracker.clear()
            vx = vy = 0.0
            self.event_pub.publish(common.json_message(
                event="lidar_stop", t=common.seconds(self), position=self.position))
            self.get_logger().warning("LiDAR stop: obstacle ahead")
        self.publish(vx, vy)

    def obstacle_ahead(self, vx, vy) -> bool:
        if self.scan is None or math.hypot(vx, vy) < 0.05:
            return False
        nearest = sector_minimum(
            self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
            math.atan2(vy, vx) - self.yaw, self.params["stop_sector"], self.scan.range_min)
        return nearest < self.params["stop_distance"]

    def publish(self, vx, vy):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = common.FRAME
        message.twist.linear.x, message.twist.linear.y = float(vx), float(vy)
        self.cmd_pub.publish(message)

    def on_exit(self):
        if self.enabled:
            self.publish(0.0, 0.0)


def main(args=None):
    common.run(FollowerNode, args)
