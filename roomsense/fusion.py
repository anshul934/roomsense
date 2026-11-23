"""Spatial fusion and room experience: one picture of the room, plus events."""

from .config import in_rect


class Fusion:
    """Rules, in order:
    1. Radar gives positions for the people it can see.
    2. Wi-Fi says whether the room as a whole is disturbed by movement.
    3. The room is occupied if either says so. If only Wi-Fi does, someone is
       present outside the radar's view and their position is unknown.
    """

    EMPTY_HOLD = 1.0      # seconds the room must stay clear before "room_empty"

    def __init__(self, config):
        self.config = config
        self.track_zone = {}          # slot -> zone name
        self.occupied = False
        self.last_occupied_time = None

    def _zone_of(self, track):
        for zone in self.config["zones"]:
            if in_rect(track.x, track.y, zone):
                return zone["name"]
        return ""

    def update(self, tracks, wifi, now, vitals=()):
        events = []
        zones = {zone["name"]: 0 for zone in self.config["zones"]}
        seen = {}
        for track in tracks:
            track.zone = self._zone_of(track)
            seen[track.slot] = track.zone
            if track.zone:
                zones[track.zone] += 1
        for slot in set(self.track_zone) | set(seen):
            before, after = self.track_zone.get(slot, ""), seen.get(slot, "")
            if before != after:
                if before:
                    events.append(("zone_leave", before, slot))
                if after:
                    events.append(("zone_enter", after, slot))
        self.track_zone = seen

        present = bool(tracks) or wifi["occupied"]
        if present:
            self.last_occupied_time = now
            if not self.occupied:
                self.occupied = True
                events.append(("room_occupied", "", -1))
        elif self.occupied and now - (self.last_occupied_time or now) >= self.EMPTY_HOLD:
            self.occupied = False
            events.append(("room_empty", "", -1))

        radar_level = 0.0
        if tracks:
            radar_level = min(1.0, sum(t.speed for t in tracks) / len(tracks) / 1.5)
        room = self.config["room"]
        return {
            "time": now,
            "occupied": self.occupied,
            "count": len(tracks),                       # people the radar can see
            "unseen_presence": wifi["occupied"] and not tracks,
            "movement": round(max(radar_level, wifi["level"]), 3),
            "wifi": wifi,
            "zones": zones,
            "vitals": list(vitals),
            "events": events,
            "tracks": [{
                "slot": t.slot, "x": round(t.x, 3), "y": round(t.y, 3),
                "nx": round(t.x / room["width"], 4), "ny": round(t.y / room["depth"], 4),
                "speed": round(t.speed, 3), "confidence": t.confidence(now),
                "zone": t.zone, "trail": list(t.trail),
            } for t in tracks],
        }
