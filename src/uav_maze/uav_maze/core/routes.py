"""Читання маршрутів і сценаріїв з YAML."""
from typing import Dict, List, Tuple

import yaml

from .geometry import Point


def load_route(path: str, route_id: str) -> Tuple[List[Point], Dict[int, Point]]:
    """Повертає зміщення точок з урахуванням замін і словник цих замін."""
    with open(path, encoding="utf-8") as stream:
        routes = yaml.safe_load(stream)["routes"]
    if route_id not in routes:
        raise ValueError(f"route {route_id} not found in {path}")
    route = routes[route_id]
    points = [(float(x), float(y)) for x, y in route["points"]]
    if len(points) < 4:
        raise ValueError("route must contain at least four waypoints")
    adjusted = {int(number): (float(point[0]), float(point[1]))
                for number, point in (route.get("adjusted") or {}).items()}
    for number, point in adjusted.items():
        points[number - 1] = point
    return points, adjusted


def load_scenario(path: str) -> dict:
    """Сценарій: статичні перешкоди та налаштування динамічної."""
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    return {"static": data.get("static") or [], "dynamic": data.get("dynamic")}
