"""Breathing and heart rate from a dedicated vital-signs radar.

This works for ONE person, sitting or lying still, about 0.4 to 1.5 metres
in front of the sensor. It is not a medical device and must not be used as one.
"""

from collections import deque
from statistics import median

FRESH_SECONDS = 5.0       # readings older than this are treated as stale
MIN_READINGS = 5          # readings needed before a value is reported as "ok"
BREATHING_RANGE = (6.0, 40.0)
HEART_RANGE = (40.0, 180.0)


class VitalsState:
    def __init__(self, sensor_id):
        self.sensor_id = sensor_id
        self.breathing = deque(maxlen=7)
        self.heart = deque(maxlen=7)
        self.present = False
        self.distance_cm = None
        self.last_time = None
        self.last_value_time = None

    def add(self, readings, now):
        for kind, value in readings:
            self.last_time = now
            if kind == "presence":
                self.present = value
                if not value:
                    self.breathing.clear()
                    self.heart.clear()
            elif kind == "distance":
                self.distance_cm = value
            elif kind == "breathing" and BREATHING_RANGE[0] <= value <= BREATHING_RANGE[1]:
                self.breathing.append(value)
                self.last_value_time = now
            elif kind == "heart" and HEART_RANGE[0] <= value <= HEART_RANGE[1]:
                self.heart.append(value)
                self.last_value_time = now

    def status(self, now):
        """quality: no_data, no_person, settling, ok or stale."""
        result = {"id": self.sensor_id, "present": False, "breathing_bpm": None,
                  "heart_bpm": None, "distance_cm": None, "quality": "no_data"}
        if self.last_time is None or now - self.last_time > FRESH_SECONDS:
            return result
        has_values = bool(self.breathing or self.heart)
        # Some firmware versions never send a presence frame; fresh values imply a person.
        present = self.present or (has_values and self.last_value_time is not None
                                   and now - self.last_value_time <= FRESH_SECONDS)
        result["present"] = present
        if not present:
            result["quality"] = "no_person"
            return result
        result["distance_cm"] = None if self.distance_cm is None else round(self.distance_cm, 1)
        if self.last_value_time is None or now - self.last_value_time > FRESH_SECONDS:
            result["quality"] = "stale" if has_values else "settling"
            return result
        if self.breathing:
            result["breathing_bpm"] = round(median(self.breathing), 1)
        if self.heart:
            result["heart_bpm"] = round(median(self.heart), 1)
        enough = len(self.breathing) >= MIN_READINGS and len(self.heart) >= MIN_READINGS
        result["quality"] = "ok" if enough else "settling"
        return result
