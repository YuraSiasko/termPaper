"""Спільні допоміжні засоби вузлів: QoS, перетворення повідомлень."""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from ..core.grid_map import GridMap

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
EVENTS = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE)
FRAME = "map"


def seconds(node) -> float:
    """Поточний час вузла (симуляційний), с."""
    return node.get_clock().now().nanoseconds * 1e-9


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_stamped(node, point) -> PoseStamped:
    message = PoseStamped()
    message.header.frame_id = FRAME
    message.header.stamp = node.get_clock().now().to_msg()
    message.pose.position.x, message.pose.position.y = float(point[0]), float(point[1])
    message.pose.orientation.w = 1.0
    return message


def path_message(node, points) -> Path:
    message = Path()
    message.header.frame_id = FRAME
    message.header.stamp = node.get_clock().now().to_msg()
    message.poses = [pose_stamped(node, point) for point in points]
    return message


def points_of(message: Path) -> list:
    return [(p.pose.position.x, p.pose.position.y) for p in message.poses]


def grid_of(message: OccupancyGrid) -> GridMap:
    info = message.info
    data = np.array(message.data, dtype=np.int8).reshape(info.height, info.width)
    return GridMap(data, info.resolution, (info.origin.position.x, info.origin.position.y))


def grid_message(node, grid: GridMap) -> OccupancyGrid:
    message = OccupancyGrid()
    message.header.frame_id = FRAME
    message.header.stamp = node.get_clock().now().to_msg()
    message.info.resolution = grid.resolution
    message.info.height, message.info.width = grid.data.shape
    message.info.origin.position.x = float(grid.origin[0])
    message.info.origin.position.y = float(grid.origin[1])
    message.info.origin.orientation.w = 1.0
    message.data = grid.data.ravel().tolist()
    return message


def json_message(**data) -> String:
    return String(data=json.dumps(data, ensure_ascii=False))


def declare(node, **defaults) -> dict:
    """Оголошує параметри ROS 2 та повертає їхні значення."""
    node.declare_parameters("", list(defaults.items()))
    return {name: node.get_parameter(name).value for name in defaults}


def run(factory, args=None) -> None:
    """Життєвий цикл вузла: запуск, зупинка за Ctrl+C або прапорцем finished."""
    rclpy.init(args=args)
    node = factory()
    try:
        while rclpy.ok() and not getattr(node, "finished", False):
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if hasattr(node, "on_exit") and rclpy.ok():
            node.on_exit()
        node.destroy_node()
        rclpy.try_shutdown()
