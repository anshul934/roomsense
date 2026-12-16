"""Loads room geometry, TCP radars, zones and tracking settings."""

import copy
import json
import math

DEFAULTS = {
    "room": {"width": 5.0, "depth": 4.0},
    "radars": [],
    "projection": {"enabled": False},
    "active_zone": {"enabled": False},
    "calibration": {
        "minimum_samples": 50,
        "boundary_percentile": 2.0,
    },
    "zones": [],
    "ignore_areas": [],                # rectangles where radar targets are discarded
    "tracking": {
        "gate_m": 0.8,                 # how far a person may move between readings
        "merge_m": 0.6,                # two radars closer than this see one person
        "confirm_seconds": 0.5,        # a target must last this long to count
        "lost_seconds": 1.0,           # forget a person not seen for this long
        "margin_m": 0.3,               # allow this far outside the room outline
        "max_tracks": 6,
        "coast_s": 0.4,                # stop extrapolating a track the radar lost for this long
        "accel_std": 1.5,              # how abruptly a person may change velocity (m/s^2)
        "pos_sigma_m": 0.08,           # radar position noise when close (m)
        "pos_sigma_per_m": 0.03,       # extra noise per metre of range
        "speed_sign": 0,               # 0 = ignore radar speed; 1 or -1 once the sign is checked
        "speed_sigma": 0.25,           # radar speed noise (m/s)
        "speed_match_weight": 0.3,     # how much speed agreement counts when matching
        "still_speed": 0.15,           # below this (m/s) a person counts as standing still
        "still_lost_seconds": 3.0,     # keep still people this long after the radar drops them
    },
    "osc": {"host": "127.0.0.1", "port": 9000},
    "web": {"enabled": True, "host": "127.0.0.1", "http_port": 8080, "ws_port": 8765},
    "rate_hz": 20,
}

RADAR_DEFAULTS = {
    "transport": "tcp", "tcp_host": "192.168.4.1", "tcp_port": 9001,
    "x": 0.0, "y": 0.0, "facing_deg": 90.0,
    "flip_x": False, "max_range": 6.0, "fov_deg": 120.0,
}


def _merge(base, extra):
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value
    return base


def load_config(path=None, data=None):
    config = copy.deepcopy(DEFAULTS)
    if path:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    if data:
        _merge(config, copy.deepcopy(data))
    _validate_calibration_settings(config["calibration"])
    _validate_tracking_settings(config["tracking"])
    if not config["radars"]:
        raise ValueError("at least one TCP-connected LD2450 radar must be configured")
    radars = []
    for index, radar in enumerate(config["radars"]):
        merged = dict(RADAR_DEFAULTS, **radar)
        merged.setdefault("id", f"radar{index + 1}")
        if merged["transport"] != "tcp":
            raise ValueError(f"{merged['id']}.transport must be 'tcp'")
        if not isinstance(merged["tcp_host"], str) or not merged["tcp_host"].strip():
            raise ValueError(f"{merged['id']}.tcp_host must be a non-empty host name or IP address")
        if (isinstance(merged["tcp_port"], bool) or not isinstance(merged["tcp_port"], int)
                or not 1 <= merged["tcp_port"] <= 65535):
            raise ValueError(f"{merged['id']}.tcp_port must be between 1 and 65535")
        radars.append(merged)
    config["radars"] = radars
    from .projection import validate as validate_projection
    validate_projection(config["projection"])
    _validate_active_zone(config)
    for area in config["zones"] + config["ignore_areas"]:
        for key in ("x", "y", "w", "h"):
            if key not in area:
                raise ValueError(f"zone or ignore area is missing '{key}': {area}")
    names = [zone.get("name") for zone in config["zones"]]
    if None in names or len(set(names)) != len(names):
        raise ValueError("every zone needs a unique 'name'")
    return config


def _validate_active_zone(config):
    zone = config["active_zone"]
    if not isinstance(zone, dict):
        raise ValueError("'active_zone' must be an object")
    enabled = zone.get("enabled", False)
    if not isinstance(enabled, bool):
        raise ValueError("active_zone.enabled must be true or false")
    if not enabled:
        return
    bounds = ("min_x", "max_x", "min_y", "max_y")
    for key in bounds:
        value = zone.get(key)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value)):
            raise ValueError(f"enabled active_zone needs a finite numeric '{key}'")
    if zone["min_x"] >= zone["max_x"] or zone["min_y"] >= zone["max_y"]:
        raise ValueError("active_zone minimum bounds must be less than maximum bounds")
    radar_id = zone.get("radar_id")
    radars = [radar for radar in config["radars"] if radar["id"] == radar_id]
    if not radars:
        raise ValueError("enabled active_zone must reference a configured radar_id")
    radar = radars[0]
    if zone["min_y"] <= 0:
        raise ValueError("active_zone must be in front of its radar")
    for x in (zone["min_x"], zone["max_x"]):
        for y in (zone["min_y"], zone["max_y"]):
            if math.hypot(x, y) > radar["max_range"]:
                raise ValueError("active_zone corners must be within the radar's configured range")
            if abs(math.degrees(math.atan2(x, y))) > radar["fov_deg"] / 2:
                raise ValueError("active_zone corners must be within the radar's configured field of view")
            angle = math.radians(radar["facing_deg"])
            side = -x if radar.get("flip_x") else x
            room_x = radar["x"] + y * math.cos(angle) + side * math.sin(angle)
            room_y = radar["y"] + y * math.sin(angle) - side * math.cos(angle)
            if not (0 <= room_x <= config["room"]["width"]
                    and 0 <= room_y <= config["room"]["depth"]):
                raise ValueError("active_zone corners must fit within the configured room")


def _validate_calibration_settings(settings):
    if not isinstance(settings, dict):
        raise ValueError("'calibration' must be an object")
    minimum = settings.get("minimum_samples")
    if isinstance(minimum, bool) or not isinstance(minimum, int) or minimum < 1:
        raise ValueError("calibration.minimum_samples must be a positive integer")
    percentile = settings.get("boundary_percentile")
    if (isinstance(percentile, bool) or not isinstance(percentile, (int, float))
            or not math.isfinite(percentile) or not 0 <= percentile < 50):
        raise ValueError("calibration.boundary_percentile must be between 0 and 50")

def _validate_tracking_settings(settings):
    if settings.get("speed_sign") not in (-1, 0, 1):
        raise ValueError("tracking.speed_sign must be -1, 0 or 1")
    for key in ("coast_s", "accel_std", "pos_sigma_m", "speed_sigma"):
        value = settings.get(key)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value <= 0):
            raise ValueError(f"tracking.{key} must be a positive number")

def in_rect(x, y, rect):
    return rect["x"] <= x <= rect["x"] + rect["w"] and rect["y"] <= y <= rect["y"] + rect["h"]
