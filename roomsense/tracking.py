"""Sensor quality and tracking: turn raw radar targets into steady people."""

import math
from dataclasses import dataclass, field

import numpy as np

from .config import in_rect


@dataclass
class Detection:
    x: float
    y: float
    radar_id: str
    speed: float = None     # radar's own speed reading (m/s), in the radar's sign
    rx: float = 0.0         # radar position in the room, for the radial direction
    ry: float = 0.0


def to_room(radar, target):
    """Convert a target from the radar's own view into room coordinates.

    facing_deg is the direction the radar points, measured anticlockwise from
    the room's x axis (90 = pointing along the room's depth). The radar's
    sideways axis is taken as its right-hand side; set flip_x if yours is mirrored.
    """
    angle = math.radians(radar["facing_deg"])
    forward = (math.cos(angle), math.sin(angle))
    right = (math.sin(angle), -math.cos(angle))
    side = -target.x if radar.get("flip_x") else target.x
    return (radar["x"] + target.y * forward[0] + side * right[0],
            radar["y"] + target.y * forward[1] + side * right[1])


def to_radar(radar, x, y):
    """Convert a RoomSense room point back to this radar's local coordinates."""
    angle = math.radians(radar["facing_deg"])
    forward = (math.cos(angle), math.sin(angle))
    right = (math.sin(angle), -math.cos(angle))
    dx, dy = x - radar["x"], y - radar["y"]
    side = dx * right[0] + dy * right[1]
    return (-side if radar.get("flip_x") else side,
            dx * forward[0] + dy * forward[1])


def filter_detections(config, radar, targets):
    """Ghost rejection: keep only targets that are plausibly a person in the room."""
    room, margin = config["room"], config["tracking"]["margin_m"]
    kept = []
    for target in targets:
        if math.hypot(target.x, target.y) > radar["max_range"] or target.y <= 0:
            continue
        x, y = to_room(radar, target)
        if not (-margin <= x <= room["width"] + margin and -margin <= y <= room["depth"] + margin):
            continue                       # reflection from beyond the walls
        if any(in_rect(x, y, area) for area in config["ignore_areas"]):
            continue                       # a known false source, such as a fan
        kept.append(Detection(min(max(x, 0.0), room["width"]),
                              min(max(y, 0.0), room["depth"]), radar["id"],
                              target.speed, radar["x"], radar["y"]))
    return kept


def merge_detections(detections, merge_m):
    """When two radars report the same person, average them into one."""
    merged, used = [], set()
    for i, a in enumerate(detections):
        if i in used:
            continue
        group = [a]
        for j in range(i + 1, len(detections)):
            b = detections[j]
            if j in used or b.radar_id in {d.radar_id for d in group}:
                continue
            if math.hypot(a.x - b.x, a.y - b.y) <= merge_m:
                group.append(b)
                used.add(j)
        if len(group) == 1:
            merged.append(a)             # keeps its speed reading
        else:                            # two radars: radial speeds don't combine
            merged.append(Detection(sum(d.x for d in group) / len(group),
                                    sum(d.y for d in group) / len(group), a.radar_id))
    return merged


def filter_active_tracks(tracks, active_zone, radar=None):
    """Keep published tracks inside the optional radar-axis-aligned rectangle."""
    if not active_zone or not active_zone.get("enabled", False):
        return tracks
    bounds = ("min_x", "max_x", "min_y", "max_y")
    if any(key not in active_zone for key in bounds):
        raise ValueError("enabled active zone is missing one or more bounds")
    if radar is None or radar["id"] != active_zone.get("radar_id"):
        raise ValueError("enabled active zone has no matching radar")
    kept = []
    for track in tracks:
        try:
            x, y = track.x, track.y
        except AttributeError:
            continue
        if (isinstance(x, bool) or isinstance(y, bool)
                or not isinstance(x, (int, float)) or not isinstance(y, (int, float))
                or not math.isfinite(x) or not math.isfinite(y)):
            continue
        radar_x, radar_y = to_radar(radar, x, y)
        if (active_zone["min_x"] <= radar_x <= active_zone["max_x"]
                and active_zone["min_y"] <= radar_y <= active_zone["max_y"]):
            kept.append(track)
    return kept


@dataclass
class Track:
    slot: int
    x: float
    y: float
    first_seen: float
    last_seen: float
    vx: float = 0.0
    vy: float = 0.0
    hits: int = 1
    confirmed: bool = False
    zone: str = ""
    trail: list = field(default_factory=list)
    t: float = 0.0                                   # time x, y, vx, vy are valid for
    P: object = field(default=None, compare=False)   # 4x4 uncertainty (numpy)
    was_still: bool = False                          # was nearly stationary when last seen

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    def confidence(self, now):
        age = min(1.0, (self.last_seen - self.first_seen) / 1.0)
        fresh = min(1.0, max(0.0, 1.0 - (now - self.last_seen) / 1.0))
        std = 0.0
        if self.P is not None:
            std = math.sqrt(max(self.P[0][0] + self.P[1][1], 0.0) / 2.0)
        certainty = 1.0 / (1.0 + (std / 0.25) ** 2)
        return round(age * fresh * certainty, 3)


class Tracker:
    """Follows people from one radar frame to the next and gives each a slot.

    Each person is a Kalman filter over position and velocity (x, y, vx, vy).
    """

    def __init__(self, settings):
        self.settings = settings
        self.tracks = []

    def update(self, detections, now):
        s = self.settings
        for track in self.tracks:
            self._predict(track, now)
        if detections:
            pairs = []
            for ti, t in enumerate(self.tracks):
                for di, d in enumerate(detections):
                    distance = math.hypot(t.x - d.x, t.y - d.y)
                    if distance <= s["gate_m"]:
                        pairs.append((distance + self._speed_cost(t, d), ti, di))
            pairs.sort(key=lambda p: p[0])           # best matches first
            used_tracks, used_dets = set(), set()
            for _cost, ti, di in pairs:
                if ti in used_tracks or di in used_dets:
                    continue
                used_tracks.add(ti)
                used_dets.add(di)
                self._correct(self.tracks[ti], detections[di], now)
            for di, detection in enumerate(detections):
                if di not in used_dets:
                    self._start(detection, now)
        return self.prune(now)

    def prune(self, now):
        """Drop lost tracks, confirm steady ones; returns the confirmed tracks."""
        s = self.settings
        self.tracks = [t for t in self.tracks if now - t.last_seen <= self._lost_limit(t)]
        for track in self.tracks:
            if (not track.confirmed and track.hits >= 3
                    and track.last_seen - track.first_seen >= s["confirm_seconds"]):
                track.confirmed = True
        return [t for t in self.tracks if t.confirmed]

    def _lost_limit(self, track):
        s = self.settings
        if track.confirmed and track.was_still:
            return max(s["lost_seconds"], s["still_lost_seconds"])
        return s["lost_seconds"]

    def _pos_sigma(self, d):
        s = self.settings
        return s["pos_sigma_m"] + s["pos_sigma_per_m"] * math.hypot(d.x - d.rx, d.y - d.ry)

    def _speed_cost(self, track, d):
        """Extra matching cost when the radar's speed disagrees with the track's."""
        s = self.settings
        if not s["speed_sign"] or d.speed is None:
            return 0.0
        dx, dy = track.x - d.rx, track.y - d.ry
        r = math.hypot(dx, dy)
        if r < 0.3:
            return 0.0
        expected = (dx * track.vx + dy * track.vy) / r      # speed away from the radar
        return s["speed_match_weight"] * abs(expected - s["speed_sign"] * d.speed)

    def _predict(self, track, now):
        """Move the estimate forward to `now` using the person's velocity."""
        dt = now - track.t
        if dt <= 0:
            return
        s = self.settings
        if now - track.last_seen > s["coast_s"]:
            track.vx = track.vy = 0.0                       # stop extrapolating
        F = np.array([[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]], float)
        block = np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]]) * s["accel_std"] ** 2
        Q = np.zeros((4, 4))
        Q[np.ix_([0, 2], [0, 2])] = block
        Q[np.ix_([1, 3], [1, 3])] = block
        track.x += track.vx * dt
        track.y += track.vy * dt
        track.P = F @ track.P @ F.T + Q
        track.t = now

    def _correct(self, track, d, now):
        """Blend a new reading into the estimate, weighted by how much each is trusted."""
        s = self.settings
        sigma = self._pos_sigma(d)
        rows = [[1, 0, 0, 0], [0, 1, 0, 0]]
        z = [d.x, d.y]
        variances = [sigma ** 2, sigma ** 2]
        if s["speed_sign"] and d.speed is not None:
            dx, dy = track.x - d.rx, track.y - d.ry
            r = math.hypot(dx, dy)
            if r > 0.3:
                rows.append([0, 0, dx / r, dy / r])         # velocity along the line to the radar
                z.append(s["speed_sign"] * d.speed)
                variances.append(s["speed_sigma"] ** 2)
        H, z, R = np.array(rows, float), np.array(z, float), np.diag(variances)
        state = np.array([track.x, track.y, track.vx, track.vy])
        P = track.P
        K = P @ H.T @ np.linalg.inv(H @ P @ H.T + R)
        state = state + K @ (z - H @ state)
        I_KH = np.eye(4) - K @ H
        track.P = I_KH @ P @ I_KH.T + K @ R @ K.T
        track.x, track.y, track.vx, track.vy = (float(v) for v in state)
        track.last_seen = track.t = now
        track.hits += 1
        track.was_still = track.speed < s["still_speed"]
        track.trail = (track.trail + [(track.x, track.y)])[-40:]

    def _start(self, detection, now):
        taken = {t.slot for t in self.tracks}
        free = [slot for slot in range(self.settings["max_tracks"]) if slot not in taken]
        if free:
            sigma = self._pos_sigma(detection)
            track = Track(free[0], detection.x, detection.y, now, now, t=now)
            track.P = np.diag([sigma ** 2, sigma ** 2, 1.0, 1.0])
            self.tracks.append(track)