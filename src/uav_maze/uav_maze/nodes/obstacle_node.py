"""Вузол сценарію: створює статичну та динамічну перешкоди в Gazebo."""
import json
import random
import subprocess

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String

from ..core.geometry import remaining_path
from ..core.placement import PlacementRules, choose_position
from ..core.planners import create_planner
from ..core.route_planning import RoutePlanner, RoutePlannerConfig
from ..core.routes import load_scenario
from . import common

BOX_SDF = ("<?xml version='1.0'?><sdf version='1.9'><model name='{name}'><static>true</static>"
           "<link name='link'><collision name='c'><geometry><box><size>{s} {s} {h}</size></box>"
           "</geometry></collision><visual name='v'><geometry><box><size>{s} {s} {h}</size></box>"
           "</geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material>"
           "</visual></link></model></sdf>")
BLUE, RED = "0.1 0.3 0.9", "0.9 0.15 0.1"


class ObstacleNode(Node):

    def __init__(self):
        super().__init__("obstacle_spawner")
        p = common.declare(self, scenario_file="", world="maze", seed=0, height=3.0,
                           safety_margin=0.5, algorithm="C")
        self.params = p
        self.scenario = load_scenario(p["scenario_file"])
        self.dynamic = self.scenario["dynamic"]
        # seed=0: щоразу нове випадкове місце; фактичне зерно йде в журнал.
        self.seed = p["seed"] or random.SystemRandom().randrange(1, 10 ** 6)
        self.random = random.Random(self.seed)
        self.router = RoutePlanner(create_planner(p["algorithm"]),
                                   RoutePlannerConfig(p["safety_margin"]))
        self.position = self.grid = self.goal = None
        self.targets = []
        self.goal_number = 0
        self.path = []
        self.spawned = False

        self.event_pub = self.create_publisher(String, "obstacles/events", common.EVENTS)
        self.create_subscription(Odometry, "odometry", self.on_odometry, 10)
        self.create_subscription(OccupancyGrid, "planner/map", self.on_map, common.LATCHED)
        self.create_subscription(Path, "planner/path", self.on_path, common.LATCHED)
        self.create_subscription(PoseStamped, "mission/goal", self.on_goal, common.LATCHED)
        self.create_subscription(String, "mission/events", self.on_mission, common.EVENTS)
        self.static_timer = self.create_timer(1.0, self.spawn_static)
        self.create_timer(0.5, self.try_dynamic)

    def on_odometry(self, message):
        p = message.pose.pose.position
        self.position = (p.x, p.y)

    def on_map(self, message):
        self.grid = common.grid_of(message)

    def on_path(self, message):
        self.path = common.points_of(message)

    def on_goal(self, message):
        self.goal_number += 1
        self.goal = (message.pose.position.x, message.pose.position.y)

    def on_mission(self, message):
        event = json.loads(message.data)
        if event["event"] == "route":
            self.targets = [tuple(target) for target in event["targets"]]

    def spawn_static(self):
        self.static_timer.cancel()
        for number, item in enumerate(self.scenario["static"], 1):
            self.spawn(f"static_{number}", (item["x"], item["y"]), item.get("size", 0.4), BLUE)
        self.publish("static_ready", count=len(self.scenario["static"]))

    def try_dynamic(self):
        if (self.dynamic is None or self.spawned or not self.path or self.grid is None
                or self.position is None or self.goal_number != self.dynamic["leg"]):
            return
        rules = PlacementRules(size=self.dynamic.get("size", 0.4),
                               min_ahead=self.dynamic.get("min_ahead", 2.0),
                               max_ahead=self.dynamic.get("max_ahead", 5.0))
        point = choose_position(
            self.grid, self.position, remaining_path(self.position, self.path),
            self.targets, rules,
            lambda grid: self.router.build(grid, self.position, self.goal).found, self.random)
        if point is not None:
            self.spawned = True
            self.spawn("dynamic_1", point, rules.size, RED, drone=self.position, seed=self.seed)

    def spawn(self, name, point, size, color, **extra):
        height = self.params["height"]
        sdf = BOX_SDF.format(name=name, s=size, h=height, c=color)
        request = (f'sdf: "{sdf}", name: "{name}", pose: {{position: '
                   f'{{x: {point[0]:.3f}, y: {point[1]:.3f}, z: {height / 2:.2f}}}}}')
        command = ["gz", "service", "-s", f"/world/{self.params['world']}/create",
                   "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
                   "--timeout", "10000", "--req", request]
        try:
            result = subprocess.run(command, capture_output=True, text=True, timeout=30)
            created = "true" in result.stdout
        except (OSError, subprocess.TimeoutExpired) as error:
            created = False
            self.get_logger().error(f"gz service failed: {error}")
        self.publish("spawned" if created else "spawn_failed", name=name, x=point[0],
                     y=point[1], size=size, **extra)
        self.get_logger().info(f"{name} at ({point[0]:.2f}, {point[1]:.2f}): created={created}")

    def publish(self, event, **data):
        self.event_pub.publish(common.json_message(event=event, t=common.seconds(self), **data))


def main(args=None):
    common.run(ObstacleNode, args)
