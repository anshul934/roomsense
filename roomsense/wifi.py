"""Wi-Fi sensing: how much the radio channel is being disturbed by movement."""

from collections import deque

import numpy as np


class NodeMotion:
    """Motion score for one ESP32 node: how much signal strength varies over
    the last second, relative to its average. Still room = low, movement = high."""

    def __init__(self, window_seconds):
        self.window = window_seconds
        self.frames = deque()
        self.last_time = None

    def add(self, amplitude, now):
        if self.frames and len(self.frames[-1][1]) != len(amplitude):
            self.frames.clear()                 # the node changed its format
        self.frames.append((now, amplitude))
        self.last_time = now

    def score(self, now):
        while self.frames and now - self.frames[0][0] > self.window:
            self.frames.popleft()
        if len(self.frames) < 5:
            return None
        data = np.stack([frame[1] for frame in self.frames])
        mean = data.mean(axis=0)
        used = mean > 1.0                       # skip unused subcarriers
        if not used.any():
            return None
        return float((data.std(axis=0)[used] / mean[used]).mean())


class WifiSensing:
    """Combines all nodes into: calibrating / empty / occupied, plus a 0..1 level."""

    def __init__(self, settings):
        self.settings = settings
        self.nodes = {}
        self.first_time = None
        self.samples = []
        self.baseline = None
        self.occupied = False

    def add(self, frame, now):
        if self.first_time is None:
            self.first_time = now
        node = self.nodes.setdefault(frame.node_id,
                                     NodeMotion(self.settings["window_seconds"]))
        node.add(frame.amplitude, now)

    def status(self, now):
        live = {nid: n for nid, n in self.nodes.items()
                if n.last_time is not None and now - n.last_time < 2.0}
        scores = [s for s in (n.score(now) for n in live.values()) if s is not None]
        result = {"state": "no_data", "occupied": False, "level": 0.0,
                  "score": None, "nodes": sorted(live)}
        if not scores:
            self.occupied = False
            return result
        score = max(scores)
        result["score"] = round(score, 5)
        if self.baseline is None:
            self.samples.append(score)
            if now - self.first_time >= self.settings["calibration_seconds"]:
                self.baseline = max(float(np.median(self.samples)), 1e-4)
            result["state"] = "calibrating"
            return result
        ratio = score / self.baseline
        on = self.settings["occupied_ratio"]
        off = 1.0 + (on - 1.0) / 2.0            # lower switch-off point stops flicker
        if ratio >= on:
            self.occupied = True
        elif ratio <= off:
            self.occupied = False
        result.update(state="occupied" if self.occupied else "empty",
                      occupied=self.occupied,
                      level=round(float(np.clip((ratio - 1.0) / 8.0, 0.0, 1.0)), 3))
        return result
