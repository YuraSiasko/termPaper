"""Вузол планування: об'єднує карту SLAM зі свіжим LiDAR і будує маршрут."""
import json

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ..core.geometry import remaining_path
from ..core.grid_map import FREE, OCCUPIED, GridMap
from ..core.obstacle_layer import ObstacleLayer
from ..core.planners import create_planner
from ..core.route_planning import RoutePlanner, RoutePlannerConfig
from . import common


class PlannerNode(Node):

    def __init__(self):
        super().__init__("planner")
        p = common.declare(
            self, algorithm="C", safety_margin=0.5, smoothing="until_stable",
            unknown_cost=2.0, resolution=0.05, bounds=[-11.0, -11.0, 11.0, 11.0],
            goal_snap=0.18, replan_pause=1.0, plan_timeout=20.0, check_period=0.3,
            lidar_range=8.0, min_altitude=0.8)
        self.params = p
        self.router = RoutePlanner(
            create_planner(p["algorithm"], p["unknown_cost"]),
            RoutePlannerConfig(p["safety_margin"], p["smoothing"], p["goal_snap"]))
        self.layer = ObstacleLayer(GridMap.empty(p["bounds"], p["resolution"]),
                                   max_range=p["lidar_range"])
        self.slam = None
        self.pose = None
        self.goal = None
        self.path = []
        self.need_plan_at = None
        self.first_failure = None
        self.replan_reason = None

        self.path_pub = self.create_publisher(Path, "planner/path", common.LATCHED)
        self.map_pub = self.create_publisher(OccupancyGrid, "planner/map", common.LATCHED)
        self.event_pub = self.create_publisher(String, "planner/events", common.EVENTS)
        self.create_subscription(OccupancyGrid, "map", self.on_map, common.LATCHED)
        self.create_subscription(Odometry, "odometry", self.on_odometry, 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "mission/goal", self.on_goal, common.LATCHED)
        self.create_subscription(String, "follower/events", self.on_follower, common.EVENTS)
        self.create_timer(p["check_period"], self.step)
        self.get_logger().info(
            f"algorithm={p['algorithm']} margin={p['safety_margin']} m smoothing={p['smoothing']}")

    def on_map(self, message):
        self.slam = common.grid_of(message)

    def on_odometry(self, message):
        pose = message.pose.pose
        self.pose = (pose.position.x, pose.position.y,
                     common.yaw_of(pose.orientation), pose.position.z)

    def on_scan(self, message):
        # На малій висоті промені зачіпають підлогу, такі скани відкидаються.
        if self.pose is None or self.pose[3] < self.params["min_altitude"]:
            return
        self.layer.update(self.pose[:3], message.ranges, message.angle_min,
                          message.angle_increment, message.range_min)

    def on_goal(self, message):
        self.goal = (message.pose.position.x, message.pose.position.y)
        self.path = []
        self.replan_reason = None
        self.first_failure = None
        self.need_plan_at = common.seconds(self)

    def on_follower(self, message):
        if json.loads(message.data)["event"] == "lidar_stop" and self.path:
            self.invalidate("lidar_stop")

    def grid(self) -> GridMap:
        """Планувальна карта: SLAM плюс свіжі перешкоди LiDAR."""
        grid = GridMap.empty(self.params["bounds"], self.params["resolution"])
        if self.slam is not None:
            grid.paste(self.slam)
        grid.data[self.layer.occupied()] = OCCUPIED
        row, col = grid.world_to_cell(*self.pose[:2])
        grid.data[row - 3:row + 4, col - 3:col + 4] = FREE
        return grid

    def step(self):
        if self.pose is None or self.slam is None or self.goal is None:
            return
        now = common.seconds(self)
        if self.path and not self.path_is_clear():
            self.invalidate("path_blocked")
        elif self.need_plan_at is not None and now >= self.need_plan_at:
            self.plan(now)

    def path_is_clear(self) -> bool:
        return self.router.is_clear(self.grid(), remaining_path(self.pose[:2], self.path))

    def invalidate(self, reason):
        """Скасовує застарілий шлях; порожній Path зупиняє виконавця."""
        self.path = []
        self.replan_reason = reason
        self.path_pub.publish(common.path_message(self, []))
        self.need_plan_at = common.seconds(self) + self.params["replan_pause"]
        self.publish_event("path_cancelled", reason=reason)
        self.get_logger().warning(f"path cancelled: {reason}")

    def plan(self, now):
        grid = self.grid()
        self.map_pub.publish(common.grid_message(self, grid))
        route = self.router.build(grid, self.pose[:2], self.goal)
        if not route.found:
            self.on_plan_failure(now, route)
            return
        self.need_plan_at = None
        self.first_failure = None
        self.path = route.points
        self.path_pub.publish(common.path_message(self, route.points))
        self.publish_event(
            "path", replan=self.replan_reason is not None, reason=self.replan_reason,
            planning_ms=route.planning_ms, expanded=route.expanded, length=route.length,
            straight_moves=route.straight_moves, diagonal_moves=route.diagonal_moves,
            turns=route.turns, points=route.points)
        self.get_logger().info(
            f"path to ({self.goal[0]:.2f}, {self.goal[1]:.2f}): {route.length:.2f} m, "
            f"{route.expanded} cells, {route.planning_ms:.0f} ms, reason={self.replan_reason}")

    def on_plan_failure(self, now, route):
        if self.first_failure is None:
            self.first_failure = now
        waited = now - self.first_failure
        self.need_plan_at = now + self.params["replan_pause"]
        self.publish_event("no_path", expanded=route.expanded, waited=waited)
        self.get_logger().warning(
            f"no path to ({self.goal[0]:.2f}, {self.goal[1]:.2f}), waiting {waited:.0f} s")
        if waited > self.params["plan_timeout"]:
            self.need_plan_at = None
            self.publish_event("plan_failed")

    def publish_event(self, event, **data):
        self.event_pub.publish(common.json_message(
            event=event, t=common.seconds(self), goal=self.goal,
            position=self.pose[:2], **data))


def main(args=None):
    common.run(PlannerNode, args)
