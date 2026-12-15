#!/usr/bin/env python3
"""Структурна схема, обмін даними та діаграма станів для пояснювальної записки."""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

INK, LINE = "#1f2328", "#57606a"
TOOL, OWN, ALERT = "#eef1f4", "#dceafb", "#fde7e4"
plt.rcParams.update({"font.family": ["Liberation Serif", "DejaVu Serif"]})


class Diagram:
    def __init__(self, width, height):
        self.figure, self.axis = plt.subplots(figsize=(width, height))
        self.axis.set(xlim=(0, width * 10), ylim=(0, height * 10))
        self.axis.axis("off")
        self.boxes = {}

    def box(self, key, x, y, w, h, title, note="", color=OWN):
        self.axis.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.8",
                                           fc=color, ec=LINE, lw=1.1, zorder=2))
        self.boxes[key] = (x, y, w, h)
        shift = 1.4 + 0.75 * note.count("\n") if note else 0
        self.axis.text(x + w / 2, y + h / 2 + shift, title, ha="center", va="center",
                       fontsize=11.5, weight="bold", color=INK, zorder=3)
        if note:
            self.axis.text(x + w / 2, y + h / 2 - 1.3, note, ha="center", va="center",
                           fontsize=10, color=INK, zorder=3, linespacing=1.15)

    def group(self, x, y, w, h, title):
        self.axis.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.8",
                                           fc="none", ec=LINE, lw=1, ls=(0, (5, 4)), zorder=1))
        self.axis.text(x + w * 0.4, y + h - 1.9, title, fontsize=11, style="italic", color=INK,
                       ha="center")

    def point(self, key, side, along=0.5):
        x, y, w, h = self.boxes[key]
        return {"l": (x, y + h * along), "r": (x + w, y + h * along),
                "t": (x + w * along, y + h), "b": (x + w * along, y)}[side]

    def arrow(self, points, label="", at=None, both=False, ha="center"):
        for a, b in zip(points[:-2], points[1:-1]):
            self.axis.plot(*zip(a, b), color=LINE, lw=1.2, zorder=1, solid_capstyle="round")
        self.axis.annotate("", points[-1], points[-2], zorder=1, arrowprops=dict(
            arrowstyle="<|-|>" if both else "-|>", color=LINE, lw=1.2, shrinkA=0, shrinkB=0))
        if label:
            at = at or tuple((p + q) / 2 for p, q in zip(points[0], points[-1]))
            self.axis.text(*at, label, fontsize=9.5, ha=ha, va="center", color=INK, zorder=4,
                           linespacing=1.1, bbox=dict(fc="white", ec="none", pad=1.2))

    def save(self, path):
        self.figure.savefig(path, dpi=200, bbox_inches="tight", pad_inches=0.05)
        plt.close(self.figure)


def structure(path):
    d = Diagram(7.6, 6.6)
    d.group(1, 45, 74, 20, "Симуляційне середовище")
    d.box("gz", 4, 48, 30, 12, "Gazebo Sim", "світ maze, фізика,\nдрон Iris, 2D LiDAR", TOOL)
    d.box("sitl", 42, 48, 30, 12, "ArduPilot SITL", "стабілізація, режими,\nзліт і посадка", TOOL)
    d.group(1, 27.5, 74, 14, "Інфраструктура ROS 2")
    d.box("bridge", 4, 29.5, 20, 8.5, "ros_gz_bridge", "міст тем Gazebo", TOOL)
    d.box("slam", 28, 29.5, 20, 8.5, "slam_toolbox", "карта, TF", TOOL)
    d.box("dds", 52, 29.5, 20, 8.5, "micro-ROS Agent", "DDS-інтерфейс", TOOL)
    d.group(1, 1, 74, 23, "Пакет uav_maze")
    d.box("logger", 4, 2.5, 20, 7.5, "mission_logger", "журнал, показники")
    d.box("safety", 28, 2.5, 20, 7.5, "safety_monitor", "контроль безпеки")
    d.box("obst", 52, 2.5, 20, 7.5, "obstacle_spawner", "перешкоди")
    d.box("planner", 4, 13, 20, 7.5, "planner", "Weighted A*")
    d.box("follower", 28, 13, 20, 7.5, "follower", "рух за шляхом")
    d.box("mission", 52, 13, 20, 7.5, "mission_manager", "стани місії")
    d.arrow([d.point("gz", "r"), d.point("sitl", "l")], "FDM", both=True)
    d.arrow([(14, 48), (14, 38)], "датчики", (14, 43.3), both=True)
    d.arrow([(62, 48), (62, 38)], "DDS", (62, 43.3), both=True)
    d.arrow([d.point("bridge", "r"), d.point("slam", "l")])
    d.arrow([(14, 29.5), (14, 20.5)], "одометрія, скани", (14, 25.7))
    d.arrow([(38, 29.5), (38, 26), (21, 26), (21, 20.5)], "карта", (32, 26))
    d.arrow([(62, 29.5), (62, 20.5)], "сервіси, стан", (62, 25.7), both=True)
    d.arrow([d.point("planner", "r"), d.point("follower", "l")])
    d.arrow([d.point("mission", "l"), d.point("follower", "r")])
    d.arrow([(44, 20.5), (44, 24.6), (56, 24.6), (56, 29.5)], "швидкість", (49, 24.6))
    d.save(path)


def exchange(path):
    d = Diagram(7.6, 7.4)
    d.box("gz", 2, 62, 20, 8, "ros_gz_bridge", color=TOOL)
    d.box("slam", 28, 62, 20, 8, "slam_toolbox", color=TOOL)
    d.box("ap", 54, 62, 20, 8, "ArduPilot (DDS)", color=TOOL)
    d.box("planner", 2, 36, 20, 8, "planner")
    d.box("follower", 28, 36, 20, 8, "follower")
    d.box("mission", 54, 36, 20, 8, "mission_manager")
    d.box("obst", 2, 10, 20, 8, "obstacle_spawner")
    d.box("logger", 28, 10, 20, 8, "mission_logger")
    d.box("safety", 54, 10, 20, 8, "safety_monitor")
    d.arrow([d.point("gz", "r"), d.point("slam", "l")], "/scan\n/tf", (25, 66.2))
    d.arrow([(7, 62), (7, 44)], "/odometry\n/scan", (7, 54))
    d.arrow([(33, 62), (33, 53), (17, 53), (17, 44)], "/map", (25, 53))
    d.arrow([(43, 44), (43, 57), (58, 57), (58, 62)], "/ap/v1/cmd_vel", (46.5, 57))
    d.arrow([(68, 44), (68, 62)], "/ap/v1/status,\nсервіси prearm_check,\nmode_switch, arm_motors,\n"
            "takeoff", (66, 50.5), both=True)
    d.arrow([d.point("planner", "r", .7), d.point("follower", "l", .7)], "/planner/path",
            (25, 46))
    d.arrow([d.point("follower", "l", .25), d.point("planner", "r", .25)], "/follower/events",
            (25, 34))
    d.arrow([d.point("mission", "l"), d.point("follower", "r")], "/mission/state", (51, 46))
    d.arrow([(58, 36), (58, 29.5), (17, 29.5), (17, 36)], "/mission/goal", (44, 29.5))
    d.arrow([(7, 36), (7, 18)], "/planner/path\n/planner/map", (8, 25))
    d.arrow([(22, 15.5), (25, 15.5), (25, 22.5), (61, 22.5), (61, 36)], "/obstacles/events",
            (44, 22.5))
    d.arrow([(69, 18), (69, 36)], "/safety/status", (68, 26))
    d.arrow([(38, 4), (38, 10)], "усі теми */events, /odometry, /scan, /ap/v1/cmd_vel", (38, 3))
    d.save(path)


def states(path):
    d = Diagram(7.6, 7.2)
    left = [("WAITING_FOR_SYSTEM", "очікування тем, сервісів, TF"),
            ("PREARM_CHECK", "перевірка готовності"), ("SETTING_GUIDED", "режим GUIDED"),
            ("ARMING", "увімкнення двигунів"), ("TAKING_OFF", "зліт на 1,5 м")]
    for i, (name, note) in enumerate(left):
        d.box(name, 1, 60 - i * 13.5, 27, 8.5, name, note)
    right = [("HOVERING", "зависання 3 с", 6), ("NAVIGATING", "рух до точки", 24),
             ("HOLDING", "зупинка, запис похибки", 42)]
    for name, note, y in right:
        d.box(name, 46, y, 27, 8.5, name, note)
    d.box("LANDING", 46, 60, 27, 8.5, "LANDING", "режим LAND, очікування")
    d.box("END", 33, 61.5, 8.5, 5.5, "Кінець", color=TOOL)
    for a, b in zip(left, left[1:]):
        d.arrow([d.point(a[0], "b"), d.point(b[0], "t")])
    d.arrow([d.point("TAKING_OFF", "r"), d.point("HOVERING", "l")], "висоту\nдосягнуто", (37, 10.5))
    d.arrow([d.point("HOVERING", "t"), d.point("NAVIGATING", "b")], "перша ціль", (59.5, 19.5))
    d.arrow([d.point("NAVIGATING", "t", .7), d.point("HOLDING", "b", .7)],
            "похибка ≤ 0,20 м\nпротягом 1,5 с", (65, 37.3))
    d.arrow([d.point("HOLDING", "b", .2), d.point("NAVIGATING", "t", .2)], "наступна\nточка",
            (51.5, 37.3))
    d.arrow([d.point("HOLDING", "t", .7), d.point("LANDING", "b", .7)], "остання точка", (65, 55.5))
    d.arrow([d.point("LANDING", "l"), d.point("END", "r")])
    d.box("ERR", 31, 40, 11.5, 11, "Помилка", "тайм-аут,\nдані, шлях", ALERT)
    d.arrow([d.point("NAVIGATING", "l"), (36.7, 28.2), (36.7, 40)])
    d.arrow([(40, 51), (40, 56.5), (50, 56.5), (50, 60)])
    d.save(path)


if __name__ == "__main__":
    folder = Path(sys.argv[1] if len(sys.argv) > 1 else "docs/figures")
    folder.mkdir(parents=True, exist_ok=True)
    structure(folder / "structure.png")
    exchange(folder / "exchange.png")
    states(folder / "states.png")
