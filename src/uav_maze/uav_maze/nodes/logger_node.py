"""Вузол журналювання: телеметрія, події, карти та підсумкові показники."""
import csv
import json
import math
import os
import time

import numpy as np
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.metrics import MissionMetrics
from ..core.safety import valid_ranges
from . import common

TRACK_HEADER = ("t", "x", "y", "z", "speed", "cmd_x", "cmd_y", "nearest", "map_offset", "state")


class LoggerNode(Node):

    def __init__(self):
        super().__init__("mission_logger")
        self.params = common.declare(self, output_dir="results/run", run_info="{}",
                                     min_altitude=0.8, sample_period=0.2)
        self.dir = self.params["output_dir"]
        os.makedirs(self.dir, exist_ok=True)
        self.metrics = MissionMetrics()
        self.finished = False
        self.state = ""
        self.odom = None
        self.nearest = math.nan
        self.command = (0.0, 0.0)
        self.map_offset = math.nan
        self.max_map_offset = 0.0
        self.maps = 0
        self.events = open(os.path.join(self.dir, "events.jsonl"), "w", encoding="utf-8")
        self.track_file = open(os.path.join(self.dir, "track.csv"), "w", newline="")
        self.track = csv.writer(self.track_file)
        self.track.writerow(TRACK_HEADER)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, "odometry", self.on_odometry, 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "ap/v1/cmd_vel", self.on_command, 10)
        self.create_subscription(OccupancyGrid, "planner/map", self.on_map, common.LATCHED)
        self.create_subscription(String, "mission/state", self.on_state, common.LATCHED)
        for source in ("mission", "planner", "follower", "obstacles"):
            self.create_subscription(
                String, f"{source}/events",
                lambda message, name=source: self.on_event(name, message), common.EVENTS)
        self.create_timer(self.params["sample_period"], self.sample)

    @property
    def in_mission(self) -> bool:
        return self.metrics.started_at is not None and self.metrics.finished_at is None

    def on_odometry(self, message):
        self.odom = message

    def on_command(self, message):
        self.command = (message.twist.linear.x, message.twist.linear.y)

    def on_state(self, message):
        self.state = message.data

    def on_scan(self, message):
        ranges = valid_ranges(message.ranges, message.range_min, message.range_max)
        self.nearest = min(ranges) if ranges else math.inf
        if (self.state in ("NAVIGATING", "HOLDING") and self.odom is not None
                and self.odom.pose.pose.position.z >= self.params["min_altitude"]):
            self.metrics.add_range(self.nearest)

    def on_map(self, message):
        self.maps += 1
        grid = common.grid_of(message)
        np.savez_compressed(os.path.join(self.dir, f"map_{self.maps:03d}.npz"), data=grid.data,
                            resolution=grid.resolution, origin=grid.origin,
                            t=common.seconds(self))

    def on_event(self, source, message):
        data = json.loads(message.data)
        self.events.write(json.dumps({"source": source, **data}, ensure_ascii=False) + "\n")
        self.events.flush()
        kind = data["event"]
        if source == "planner" and kind == "path":
            self.metrics.add_plan(data)
        elif kind == "takeoff_started":
            self.metrics.started_at = data["t"]
        elif kind == "waypoint":
            self.metrics.waypoint_errors.append(data["error"])
        elif kind == "finished":
            self.metrics.finished_at = data["t"]
            self.metrics.success = data["success"]
            self.write_summary(data["reason"])
            self.finished = True

    def sample(self):
        if self.odom is None:
            return
        position, velocity = self.odom.pose.pose.position, self.odom.twist.twist.linear
        if self.in_mission:
            self.metrics.add_position((position.x, position.y))
        self.update_map_offset()
        numbers = (common.seconds(self), position.x, position.y, position.z,
                   math.hypot(velocity.x, velocity.y), *self.command, self.nearest,
                   self.map_offset)
        self.track.writerow([f"{value:.4f}" for value in numbers] + [self.state])

    def update_map_offset(self):
        """Розбіжність SLAM та одометрії: контроль узгодженості координат."""
        try:
            shift = self.tf_buffer.lookup_transform("map", "odom", Time()).transform.translation
        except TransformException:
            return
        self.map_offset = math.hypot(shift.x, shift.y)
        if self.in_mission:
            self.max_map_offset = max(self.max_map_offset, self.map_offset)

    def write_summary(self, reason):
        summary = {**json.loads(self.params["run_info"]), **self.metrics.summary(),
                   "max_map_offset": self.max_map_offset, "reason": reason,
                   "written_at": time.strftime("%Y-%m-%d %H:%M:%S")}
        with open(os.path.join(self.dir, "summary.json"), "w", encoding="utf-8") as stream:
            json.dump(summary, stream, ensure_ascii=False, indent=2)
        self.get_logger().info(f"summary saved to {self.dir}")

    def on_exit(self):
        self.events.close()
        self.track_file.close()


def main(args=None):
    common.run(LoggerNode, args)
