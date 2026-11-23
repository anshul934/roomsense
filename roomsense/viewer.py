"""Optional top-down map of the room. Needs OpenCV: pip install opencv-python"""

import math

import cv2
import numpy as np

COLOURS = [(255, 200, 0), (0, 220, 255), (120, 255, 120), (255, 120, 255),
           (80, 160, 255), (200, 200, 200)]


class MapViewer:
    def __init__(self, config, simulated, size=720):
        self.config, self.simulated = config, simulated
        room = config["room"]
        self.scale = (size - 120) / max(room["width"], room["depth"])
        self.pad = 60
        self.width = int(room["width"] * self.scale) + 2 * self.pad
        self.height = int(room["depth"] * self.scale) + 2 * self.pad + 60

    def _px(self, x, y):
        # y is flipped so the room's depth runs up the screen
        return (int(self.pad + x * self.scale),
                int(self.pad + (self.config["room"]["depth"] - y) * self.scale))

    def _rect(self, canvas, area, colour, thickness):
        a = self._px(area["x"], area["y"] + area["h"])
        b = self._px(area["x"] + area["w"], area["y"])
        cv2.rectangle(canvas, a, b, colour, thickness)

    def draw(self, state):
        canvas = np.zeros((self.height, self.width, 3), np.uint8)
        room = self.config["room"]
        for zone in self.config["zones"]:
            if state["zones"].get(zone["name"], 0):
                self._rect(canvas, zone, (40, 70, 40), -1)
            self._rect(canvas, zone, (90, 90, 90), 1)
            cv2.putText(canvas, zone["name"], self._px(zone["x"] + 0.1, zone["y"] + zone["h"] - 0.3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 150, 150), 1, cv2.LINE_AA)
        for area in self.config["ignore_areas"]:
            self._rect(canvas, area, (60, 60, 140), 1)
        self._rect(canvas, {"x": 0, "y": 0, "w": room["width"], "h": room["depth"]},
                   (255, 255, 255), 2)
        for radar in self.config["radars"]:
            origin = self._px(radar["x"], radar["y"])
            cv2.circle(canvas, origin, 6, (0, 0, 255), -1)
            for offset in (-radar["fov_deg"] / 2, radar["fov_deg"] / 2):
                a = math.radians(radar["facing_deg"] + offset)
                end = self._px(radar["x"] + 1.2 * math.cos(a), radar["y"] + 1.2 * math.sin(a))
                cv2.line(canvas, origin, end, (0, 0, 160), 1, cv2.LINE_AA)
        for track in state["tracks"]:
            colour = COLOURS[track["slot"] % len(COLOURS)]
            trail = [self._px(x, y) for x, y in track["trail"]]
            for a, b in zip(trail, trail[1:]):
                cv2.line(canvas, a, b, colour, 1, cv2.LINE_AA)
            centre = self._px(track["x"], track["y"])
            cv2.circle(canvas, centre, 12, colour, -1, cv2.LINE_AA)
            cv2.putText(canvas, str(track["slot"]), (centre[0] - 5, centre[1] + 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2, cv2.LINE_AA)
        wifi = state["wifi"]
        base = self.height - 40
        lines = [f"room: {'OCCUPIED' if state['occupied'] else 'empty'}   "
                 f"people seen by radar: {state['count']}   movement: {state['movement']:.2f}",
                 f"wifi: {wifi['state']}  level {wifi['level']:.2f}  nodes {wifi['nodes']}"
                 + ("   (someone present outside radar view)" if state["unseen_presence"] else "")]
        for i, text in enumerate(lines):
            cv2.putText(canvas, text, (12, base + i * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (230, 230, 230), 1, cv2.LINE_AA)
        if self.simulated:
            cv2.putText(canvas, "SIMULATED DATA - not real sensors", (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2, cv2.LINE_AA)
        return canvas

    def show(self, state):
        """Returns False when the user closes the window or presses Q."""
        cv2.imshow("RoomSense", self.draw(state))
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            return False
        return cv2.getWindowProperty("RoomSense", cv2.WND_PROP_VISIBLE) >= 1
