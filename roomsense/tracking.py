"""Sensor quality and tracking: turn raw radar targets into steady people."""

import math
from copy import copy
from dataclasses import dataclass, field

from .config import in_rect

POSITION_SMOOTHING = 0.4


@dataclass
class Detection:
    x: float
    y: float
    radar_id: str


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
                              min(max(y, 0.0), room["depth"]), radar["id"]))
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
    edge_tolerance = 1e-9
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
        if (active_zone["min_x"] - edge_tolerance <= radar_x
                <= active_zone["max_x"] + edge_tolerance
                and active_zone["min_y"] - edge_tolerance <= radar_y
                <= active_zone["max_y"] + edge_tolerance):
            kept.append(track)
    return kept


def map_active_tracks_to_room(tracks, active_zone, radar, room):
    """Scale active-zone coordinates so its rectangle fills the configured room."""
    if not active_zone or not active_zone.get("enabled", False):
        return tracks
    if radar is None or radar["id"] != active_zone.get("radar_id"):
        raise ValueError("enabled active zone has no matching radar")

    min_x, max_x = active_zone["min_x"], active_zone["max_x"]
    min_y, max_y = active_zone["min_y"], active_zone["max_y"]
    edge_tolerance = 1e-9

    def radar_point(x, y):
        return to_radar(radar, x, y)

    def map_point(x, y):
        radar_x, radar_y = radar_point(x, y)
        normalized_x = min(max((radar_x - min_x) / (max_x - min_x), 0.0), 1.0)
        normalized_y = min(max((radar_y - min_y) / (max_y - min_y), 0.0), 1.0)
        return normalized_x * room["width"], normalized_y * room["depth"]

    mapped = []
    for track in tracks:
        mapped_track = copy(track)
        mapped_track.x, mapped_track.y = map_point(track.x, track.y)
        mapped_track.trail = []
        for x, y in track.trail:
            radar_x, radar_y = radar_point(x, y)
            if (min_x - edge_tolerance <= radar_x <= max_x + edge_tolerance
                    and min_y - edge_tolerance <= radar_y <= max_y + edge_tolerance):
                mapped_track.trail.append(map_point(x, y))
        mapped.append(mapped_track)
    return mapped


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

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    def confidence(self, now):
        age = min(1.0, (self.last_seen - self.first_seen) / 1.0)
        fresh = max(0.0, 1.0 - (now - self.last_seen) / 1.0)
        return round(age * fresh, 3)


class Tracker:
    """Follows people from one radar reading to the next and gives each a slot."""

    def __init__(self, settings):
        self.settings = settings
        self.tracks = []

    def update(self, detections, now):
        s = self.settings
        if detections:
            pairs = sorted(
                ((math.hypot(t.x - d.x, t.y - d.y), ti, di)
                 for ti, t in enumerate(self.tracks) for di, d in enumerate(detections)),
                key=lambda p: p[0])
            used_tracks, used_dets = set(), set()
            for distance, ti, di in pairs:          # nearest pairs first
                if distance > s["gate_m"] or ti in used_tracks or di in used_dets:
                    continue
                used_tracks.add(ti)
                used_dets.add(di)
                self._move(self.tracks[ti], detections[di], now)
            for di, detection in enumerate(detections):
                if di not in used_dets:
                    self._start(detection, now)
        self.tracks = [t for t in self.tracks if now - t.last_seen <= s["lost_seconds"]]
        for track in self.tracks:
            if (not track.confirmed and track.hits >= 3
                    and track.last_seen - track.first_seen >= s["confirm_seconds"]):
                track.confirmed = True
        return [t for t in self.tracks if t.confirmed]

    def _move(self, track, detection, now):
        dt = now - track.last_seen
        new_x = track.x + POSITION_SMOOTHING * (detection.x - track.x)
        new_y = track.y + POSITION_SMOOTHING * (detection.y - track.y)
        if dt > 1e-3:
            track.vx = 0.6 * track.vx + 0.4 * (new_x - track.x) / dt
            track.vy = 0.6 * track.vy + 0.4 * (new_y - track.y) / dt
        track.x, track.y, track.last_seen = new_x, new_y, now
        track.hits += 1
        track.trail = (track.trail + [(new_x, new_y)])[-40:]

    def _start(self, detection, now):
        taken = {t.slot for t in self.tracks}
        free = [slot for slot in range(self.settings["max_tracks"]) if slot not in taken]
        if free:
            self.tracks.append(Track(free[0], detection.x, detection.y, now, now))
