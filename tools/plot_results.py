#!/usr/bin/env python3
"""Графіки та таблиця за журналами польотів.

python3 tools/plot_results.py results docs/figures
"""
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from maze_geometry import rectangles
from run_data import Run

INK, MUTED = "#1f2328", "#6e7781"
PLAN, TRACK, STATIC, DYNAMIC = "#eb6834", "#2a78d6", "#4a3aa7", "#e34948"
plt.rcParams.update({
    "font.family": ["Liberation Serif", "DejaVu Serif"], "font.size": 12,
    "axes.edgecolor": MUTED, "axes.labelcolor": INK, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": "#e3e6ea",
    "grid.linewidth": 0.7, "savefig.dpi": 200, "savefig.bbox": "tight"})


def comma(value, digits=2):
    return f"{value:.{digits}f}".replace(".", ",")


def decimal_commas(axis):
    for side in (axis.xaxis, axis.yaxis):
        side.set_major_formatter(lambda v, _: f"{v:g}".replace(".", ",").replace("-", "−"))


def draw_maze(axis):
    for left, bottom, width, height in rectangles():
        axis.add_patch(Rectangle((left, bottom), width, height, color="#8c959f", lw=0))
    axis.set_aspect("equal")
    axis.grid(False)


def draw_obstacles(axis, run):
    for item in run.obstacles:
        size, dynamic = item["size"], item["name"].startswith("dynamic")
        axis.add_patch(Rectangle((item["x"] - size / 2, item["y"] - size / 2), size, size,
                                 color=DYNAMIC if dynamic else STATIC, zorder=5,
                                 label="динамічна перешкода" if dynamic else "статична перешкода"))


def route_figure(run, path):
    figure, axis = plt.subplots(figsize=(6.6, 6.6))
    draw_maze(axis)
    plans = run.find("path", "planner")
    for index, plan in enumerate(plans):
        xs, ys = zip(*plan["points"])
        axis.plot(xs, ys, "--", color=PLAN, lw=1.3, zorder=3,
                  label="запланований шлях" if index == 0 else None)
    mask = run.flight_mask()
    axis.plot(run.track["x"][mask], run.track["y"][mask], color=TRACK, lw=2, zorder=4,
              label="фактична траєкторія")
    draw_obstacles(axis, run)
    start = run.find("route")[0]["start"]
    axis.plot(*start, "s", color=INK, ms=7, zorder=6, label="старт")
    for number, (x, y) in enumerate(run.targets, 1):
        axis.plot(x, y, "o", color=INK, ms=5, zorder=6)
        right = x > -5.5
        axis.annotate(str(number), (x, y), xytext=(8 if right else -8, -4),
                      textcoords="offset points", ha="left" if right else "right", weight="bold")
    axis.set(xlim=(-10.4, 10.4), ylim=(-10.4, 10.4), xlabel="x, м", ylabel="y, м")
    decimal_commas(axis)
    axis.legend(loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=3, frameon=False, fontsize=11)
    figure.savefig(path)
    plt.close(figure)


def map_figure(run, path, index=-1):
    """Карта планувальника: SLAM + LiDAR, і шлях, побудований за нею."""
    maps, plans = run.maps(), run.find("path", "planner")
    data = maps[index]
    plan = min(plans, key=lambda p: abs(p["t"] - float(data["t"])))
    grid, res, origin = data["data"], float(data["resolution"]), data["origin"]
    image = (grid == -1) * 0.78 + (grid == 0) * 1.0
    extent = (origin[0], origin[0] + grid.shape[1] * res,
              origin[1], origin[1] + grid.shape[0] * res)
    figure, axis = plt.subplots(figsize=(6.2, 6.2))
    axis.imshow(image, cmap="gray", vmin=0, vmax=1, origin="lower", extent=extent)
    xs, ys = zip(*plan["points"])
    axis.plot(xs, ys, color=PLAN, lw=2, label="шлях Weighted A*")
    axis.plot(*plan["position"], "o", color=TRACK, ms=8, label="дрон")
    axis.plot(*plan["goal"], "*", color=DYNAMIC, ms=13, label="ціль")
    axis.grid(False)
    axis.set(xlabel="x, м", ylabel="y, м")
    decimal_commas(axis)
    axis.legend(loc="lower right", framealpha=1, edgecolor="#d0d7de", fontsize=10)
    figure.savefig(path)
    plt.close(figure)


def timeline_figure(run, path):
    """Швидкість і відстань до перешкод у часі."""
    mask = run.flight_mask()
    time = run.track["t"][mask] - run.takeoff
    figure, axes = plt.subplots(2, 1, figsize=(7.4, 5), sharex=True)
    axes[0].plot(time, run.track["speed"][mask], color=TRACK, lw=1.3)
    axes[0].axhline(run.summary["max_speed"], color=PLAN, ls="--", lw=1.2)
    axes[0].annotate("гранична швидкість", (time[-1], run.summary["max_speed"]),
                     xytext=(0, 12), textcoords="offset points", ha="right", color=INK)
    axes[0].set(ylabel="Швидкість, м/с", ylim=(0, run.summary["max_speed"] * 1.35))
    axes[1].plot(time, run.track["nearest"][mask], color=TRACK, lw=1.3)
    axes[1].axhline(run.summary["safety_margin"], color=PLAN, ls="--", lw=1.2)
    axes[1].annotate("безпечний відступ", (time[-1], run.summary["safety_margin"]),
                     xytext=(0, -13), textcoords="offset points", ha="right", color=INK)
    axes[1].set(ylabel="Мін. відстань LiDAR, м", xlabel="Час від початку зльоту, с",
                ylim=(0, None))
    for axis in axes:
        decimal_commas(axis)
    for event in run.find("path_cancelled"):
        for axis in axes:
            axis.axvline(event["t"] - run.takeoff, color=DYNAMIC, lw=0.8, alpha=0.6)
    figure.align_ylabels()
    figure.savefig(path)
    plt.close(figure)


PANELS = (
    ("travelled", "Фактично пройдена відстань, м", 1),
    ("duration", "Тривалість місії, с", 0),
    ("min_distance", "Мінімальна відстань до перешкод, м", 2),
    ("expanded_total", "Розгорнуті клітини, тис. шт.", 1),
)


def comparison_figure(runs, path):
    """Чотири показники за трьох значень безпечного відступу."""
    margins = sorted({run.summary["safety_margin"] for run in runs})
    figure, axes = plt.subplots(2, 2, figsize=(7.4, 5.8))
    for axis, (key, title, digits) in zip(axes.flat, PANELS):
        scale = 1000.0 if key == "expanded_total" else 1.0
        groups = [[r.summary[key] / scale for r in runs if r.summary["safety_margin"] == m]
                  for m in margins]
        means = [sum(g) / len(g) for g in groups]
        axis.bar(range(len(margins)), means, width=0.5, color=TRACK, zorder=2)
        for x, (group, mean) in enumerate(zip(groups, means)):
            if len(group) > 1:
                axis.plot([x] * len(group), group, "o", color=INK, ms=3.5, zorder=3)
            axis.annotate(comma(mean, digits), (x, max(group)), xytext=(0, 5),
                          textcoords="offset points", ha="center", weight="bold")
        axis.set_xticks(range(len(margins)), [comma(m, 1) for m in margins])
        axis.set_title(title, fontsize=12)
        axis.set_ylim(0, max(max(g) for g in groups) * 1.18)
        axis.yaxis.set_major_formatter(lambda v, _: f"{v:g}".replace(".", ","))
        axis.grid(axis="x", visible=False)
    for axis in axes[1]:
        axis.set_xlabel("Безпечний відступ, м")
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)


FIELDS = ("scenario", "safety_margin", "planned_length", "travelled", "planning_ms_mean",
          "planning_ms_total", "expanded_total", "replans", "straight_moves", "diagonal_moves",
          "turns", "duration", "min_distance", "max_waypoint_error", "max_map_offset", "success")


def main(results, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    runs = {path.parent.name: Run(path.parent)
            for path in sorted(Path(results).glob("*/summary.json"))}
    with open(output / "summary.csv", "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("run", *FIELDS))
        for name, run in runs.items():
            writer.writerow((name, *(run.summary[field] for field in FIELDS)))
    for name, run in runs.items():
        route_figure(run, output / f"route_{name}.png")
        timeline_figure(run, output / f"timeline_{name}.png")
        if run.maps():
            map_figure(run, output / f"map_{name}.png")
    series = [run for run in runs.values()
              if run.summary["scenario"] == "base" and run.summary["success"]]
    if len({run.summary["safety_margin"] for run in series}) > 1:
        comparison_figure(series, output / "comparison.png")


if __name__ == "__main__":
    main(*sys.argv[1:3])
