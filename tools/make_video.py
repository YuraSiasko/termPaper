#!/usr/bin/env python3
"""Відео польоту з кадрів камери Gazebo та журналу.

python3 tools/make_video.py <каталог кадрів> <каталог польоту> <файл.mp4> [назва] [прискорення]
"""
import re
import subprocess
import sys
import textwrap
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from run_data import Run

CAMERA_RATE = 5.0
CAMERA_HEIGHT, HALF_FOV = 46.0, 0.25
WIDTH, HEIGHT, SIDE = 1920, 1080, 820
INK, MUTED, PAPER = "#1f2328", "#57606a", "#ffffff"
PLAN, TRACK, DYNAMIC = "#eb6834", "#2a78d6", "#e34948"
STATES = {
    "WAITING_FOR_SYSTEM": "очікування системи", "PREARM_CHECK": "передпольотна перевірка",
    "SETTING_GUIDED": "режим GUIDED", "ARMING": "увімкнення двигунів",
    "TAKING_OFF": "зліт", "HOVERING": "зависання", "NAVIGATING": "рух до точки",
    "HOLDING": "точку досягнуто", "LANDING": "посадка", "WAITING_FOR_LANDING": "посадка",
    "FINISHED": "місію завершено", "ERROR": "аварійне завершення"}


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype(f"/usr/share/fonts/truetype/dejavu/{name}", size)


def frame_number(path):
    return int(re.findall(r"\d+", path.stem)[-1])


def to_pixels(x, y, z, size):
    """Проєкція точки світу на кадр камери, що дивиться вниз (північ угорі)."""
    scale = size / 2 / np.tan(HALF_FOV) / (CAMERA_HEIGHT - z)
    return size / 2 + x * scale, size / 2 - y * scale


def first_frame_time(files, run, samples=80):
    """Час симуляції першого кадру: зсув, за якого темний силует дрона збігається з журналом."""
    track, chosen = run.track, files[::max(1, len(files) // samples)]
    integrals = []
    for path in chosen:
        with Image.open(path) as image:
            dark = np.asarray(image.convert("L")) < 60
        table = np.zeros((dark.shape[0] + 1, dark.shape[1] + 1), dtype=np.int32)
        table[1:, 1:] = dark.cumsum(0).cumsum(1)
        integrals.append((frame_number(path) / CAMERA_RATE, table))
    size = integrals[0][1].shape[0] - 1

    def score(offset):
        total = 0
        for local, table in integrals:
            t = local + offset
            if not track["t"][0] <= t <= track["t"][-1]:
                continue
            x, y, z = (np.interp(t, track["t"], track[key]) for key in "xyz")
            px, py = to_pixels(x, y, z, size)
            x0, x1, y0, y1 = (int(np.clip(v, 0, size)) for v in (px - 14, px + 14, py - 14, py + 14))
            total += table[y1, x1] - table[y0, x1] - table[y1, x0] + table[y0, x0]
        return total

    offsets = np.arange(-5.0, 60.0, 1.0 / CAMERA_RATE)
    scores = np.array([score(value) for value in offsets])
    near_best = offsets[scores > 0.97 * scores.max()]
    return float(np.median(near_best))


class Video:
    def __init__(self, run, title, speed):
        self.run, self.title, self.speed = run, title, speed
        self.maps = run.maps()
        self.plans = run.find("path", "planner")
        self.cancels = run.find("path_cancelled")
        self.goals = [e for e in run.find("state") if e["state"] == "NAVIGATING"]
        self.waypoints = run.find("waypoint")

    def compose(self, image, t):
        track = self.run.track
        index = min(int(np.searchsorted(track["t"], t)), len(track["t"]) - 1)
        x, y, z = (float(track[key][index]) for key in "xyz")
        canvas = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
        canvas.paste(image.resize((HEIGHT, HEIGHT), Image.LANCZOS), (0, 0))
        px, py = to_pixels(x, y, z, HEIGHT)
        draw = ImageDraw.Draw(canvas)
        draw.ellipse((px - 22, py - 22, px + 22, py + 22), outline=TRACK, width=3)
        canvas.paste(self.zoom(image, x, y, z), (HEIGHT + 10, 10))
        canvas.paste(self.map_view(t, index, 520), (HEIGHT + 10, HEIGHT - 530))
        self.status(draw, t, index)
        return canvas

    def zoom(self, image, x, y, z):
        size = image.width
        cx, cy = to_pixels(x, y, z, size)
        half_w = 3.4 * size / 2 / np.tan(HALF_FOV) / (CAMERA_HEIGHT - z)
        half_h = half_w * 520 / SIDE
        box = [round(v) for v in (cx - half_w, cy - half_h, cx + half_w, cy + half_h)]
        return image.crop(box).resize((SIDE, 520), Image.LANCZOS)

    def map_view(self, t, index, size):
        current = [m for m in self.maps if float(m["t"]) <= t]
        view = Image.new("RGB", (size, size), "#c8ccd1")
        draw = ImageDraw.Draw(view)
        if not current:
            return view
        data = current[-1]
        grid, res = data["data"], float(data["resolution"])
        shades = np.where(grid == 100, 30, np.where(grid == 0, 255, 200)).astype(np.uint8)
        view.paste(Image.fromarray(shades[::-1]).resize((size, size), Image.NEAREST))
        x0, y0 = data["origin"]
        scale = size / (grid.shape[1] * res)

        def pixel(point):
            return (point[0] - x0) * scale, size - (point[1] - y0) * scale

        mask = self.run.flight_mask()[:index + 1]
        trace = [pixel(p) for p in zip(self.run.track["x"][:index + 1][mask],
                                       self.run.track["y"][:index + 1][mask])]
        if len(trace) > 1:
            draw.line(trace, fill=TRACK, width=3)
        plan = self.active_plan(t)
        if plan:
            draw.line([pixel(p) for p in plan["points"]], fill=PLAN, width=3)
        for number, target in enumerate(self.run.targets, 1):
            px, py = pixel(target)
            draw.ellipse((px - 4, py - 4, px + 4, py + 4), fill=INK)
            draw.text((px + 6, py - 8), str(number), fill=INK, font=font(14, True))
        px, py = pixel((self.run.track["x"][index], self.run.track["y"][index]))
        draw.ellipse((px - 7, py - 7, px + 7, py + 7), fill=TRACK, outline=PAPER, width=2)
        return view

    def active_plan(self, t):
        plans = [p for p in self.plans if p["t"] <= t]
        if not plans or any(plans[-1]["t"] < c["t"] <= t for c in self.cancels):
            return None
        return plans[-1]

    def status(self, draw, t, index):
        left, top = HEIGHT + 548, HEIGHT - 526
        track, number = self.run.track, sum(1 for g in self.goals if g["t"] <= t)
        waiting = any(c["t"] <= t < c["t"] + 1.2 for c in self.cancels)
        state = "ЗУПИНКА: шлях перекрито" if waiting else STATES.get(track["state"][index], "")
        draw.text((left, top), textwrap.fill(self.title, 24), fill=INK, font=font(17, True))
        draw.text((left, top + 60), state, fill=DYNAMIC if waiting else TRACK, font=font(18, True))
        replans = sum(1 for p in self.plans if p["t"] <= t and p["replan"])
        rows = [("Час симуляції", f"{max(0.0, t - self.run.takeoff):.0f} с"),
                ("Ціль", f"{number} з {len(self.run.targets)}" if number else "-"),
                ("Висота", f"{track['z'][index]:.2f} м"),
                ("Швидкість", f"{track['speed'][index]:.2f} м/с"),
                ("До перешкоди", f"{track['nearest'][index]:.2f} м"),
                ("Перебудови", str(replans))]
        for row, (name, value) in enumerate(rows):
            draw.text((left, top + 105 + row * 32), name, fill=MUTED, font=font(16))
            draw.text((left + 160, top + 105 + row * 32), value.replace(".", ","), fill=INK,
                      font=font(16, True))
        events = [e for e in self.run.obstacles + self.waypoints if e["t"] <= t]
        for row, event in enumerate(sorted(events, key=lambda e: e["t"])[-6:]):
            if event["event"] == "spawned":
                dynamic = event["name"].startswith("dynamic")
                kind, color = ("Динамічна", DYNAMIC) if dynamic else ("Статична", TRACK)
                text = f"{kind} ({event['x']:.2f}; {event['y']:.2f})".replace("-", "−")
            else:
                text, color = f"Точка {event['number']}: похибка {event['error']:.3f} м", INK
            draw.text((left, top + 312 + row * 26), text.replace(".", ","), fill=color,
                      font=font(15))
        pace = "Відео в часі симуляції" if self.speed == 1 else f"Відео прискорено ×{self.speed:g}"
        draw.text((left, HEIGHT - 34), pace, fill=MUTED, font=font(14))


def main(frames, folder, output, title="Політ за маршрутом R09", speed=1):
    video = Video(Run(folder), title, float(speed))
    files = sorted(Path(frames).rglob("*.png"), key=frame_number)
    shift = first_frame_time(files, video.run)
    print(f"кадрів: {len(files)}, перший кадр: {shift:.1f} с")
    begin, end = video.run.takeoff - 4.0, video.run.find("finished")[0]["t"] + 2.0
    command = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s", f"{WIDTH}x{HEIGHT}", "-r", str(CAMERA_RATE * video.speed), "-i", "-",
               "-c:v", "libx264", "-preset", "medium", "-crf", "23", "-pix_fmt", "yuv420p",
               str(output)]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for path in files:
            t = frame_number(path) / CAMERA_RATE + shift
            if begin <= t <= end:
                with Image.open(path) as image:
                    encoder.stdin.write(video.compose(image.convert("RGB"), t).tobytes())
        encoder.stdin.close()


if __name__ == "__main__":
    main(*sys.argv[1:6])
