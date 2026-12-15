#!/usr/bin/env python3
"""Знімки ключових етапів польоту з перешкодами.

python3 tools/make_snapshots.py <каталог кадрів> <каталог польоту> <файл.png>
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

from make_video import CAMERA_RATE, first_frame_time, frame_number, to_pixels
from run_data import Run

TRACK, INK = "#2a78d6", "#1f2328"
HALF = 3.2          # м, половина сторони вирізаного квадрата


def closest_time(run, point, begin, end):
    """Момент найбільшого наближення дрона до точки."""
    t = run.track["t"]
    mask = (t >= begin) & (t <= end)
    gap = np.hypot(run.track["x"][mask] - point[0], run.track["y"][mask] - point[1])
    return float(t[mask][gap.argmin()])


def stages(run):
    static = next(o for o in run.obstacles if o["name"].startswith("static"))
    dynamic = next(o for o in run.obstacles if o["name"].startswith("dynamic"))
    points = {w["number"]: w["t"] for w in run.find("waypoint")}
    replan = next(p["t"] for p in run.find("path", "planner")
                  if p["replan"] and p["t"] > dynamic["t"])
    return [
        ("Зависання після зльоту", run.takeoff + 7.0),
        ("Обхід статичної перешкоди",
         closest_time(run, (static["x"], static["y"]), run.takeoff, points[1])),
        ("Динамічна перешкода щойно з’явилася", dynamic["t"] + 0.6),
        ("Зупинка і новий шлях", replan),
        ("Обхід динамічної перешкоди",
         closest_time(run, (dynamic["x"], dynamic["y"]), replan, points[3])),
        ("Посадка біля точки 5", run.find("finished")[0]["t"]),
    ]


def main(frames, folder, output):
    run = Run(folder)
    files = sorted(Path(frames).rglob("*.png"), key=frame_number)
    shift = first_frame_time(files, run)
    figure, axes = plt.subplots(2, 3, figsize=(9.6, 6.9))
    plt.rcParams["font.family"] = ["Liberation Serif", "DejaVu Serif"]
    for letter, axis, (title, t) in zip("абвгде", axes.flat, stages(run)):
        path = min(files, key=lambda f: abs(frame_number(f) / CAMERA_RATE + shift - t))
        x, y, z = (float(np.interp(t, run.track["t"], run.track[key])) for key in "xyz")
        with Image.open(path) as image:
            size = image.width
            px, py = to_pixels(x, y, z, size)
            half = to_pixels(HALF, 0.0, z, size)[0] - size / 2
            axis.imshow(image.convert("RGB").crop(
                [round(v) for v in (px - half, py - half, px + half, py + half)]))
        center = round(half)
        axis.add_patch(plt.Circle((center, center), half * 0.14, fill=False, color=TRACK, lw=1.6))
        axis.set_title(f"{letter}) {title}\nt = {t - run.takeoff:.0f} с", fontsize=11.5, color=INK)
        axis.set_xticks([])
        axis.set_yticks([])
    figure.tight_layout()
    figure.savefig(output, dpi=200, bbox_inches="tight")


if __name__ == "__main__":
    main(*sys.argv[1:4])
