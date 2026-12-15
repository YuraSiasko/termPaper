"""Завантаження журналу одного польоту для графіків, таблиць і відео."""
import csv
import json
from pathlib import Path

import numpy as np


class Run:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.summary = json.loads((self.folder / "summary.json").read_text(encoding="utf-8"))
        with open(self.folder / "events.jsonl", encoding="utf-8") as stream:
            self.events = [json.loads(line) for line in stream]
        with open(self.folder / "track.csv", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        self.track = {key: np.array([float(row[key]) for row in rows])
                      for key in rows[0] if key != "state"}
        self.track["state"] = np.array([row["state"] for row in rows])

    def find(self, event, source=None):
        return [e for e in self.events
                if e["event"] == event and (source is None or e["source"] == source)]

    @property
    def takeoff(self):
        return self.find("takeoff_started")[0]["t"]

    @property
    def targets(self):
        return self.find("route")[0]["targets"]

    @property
    def obstacles(self):
        return self.find("spawned")

    def flight_mask(self):
        return np.isin(self.track["state"], ("NAVIGATING", "HOLDING"))

    def maps(self):
        files = sorted(self.folder.glob("map_*.npz"))
        return [dict(np.load(path)) for path in files]
