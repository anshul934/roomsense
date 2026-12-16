"""Tests for per-frame tracking and the Kalman tracker."""

import unittest

from roomsense.config import load_config
from roomsense.hub import Hub
from roomsense.protocols import RadarTarget
from roomsense.tracking import Detection, Tracker


def tracking_config(**tracking):
    return load_config(data={
        "radars": [{"id": "radar1", "x": 2.5, "y": 0.0, "facing_deg": 90}],
        "tracking": tracking,
    })


class StampedSource:
    def __init__(self, frames):
        self.frames = frames

    def read_stamped(self, _now):
        frames, self.frames = self.frames, []
        return frames

    def close(self):
        pass


class KalmanTests(unittest.TestCase):
    def test_hub_gives_the_tracker_every_frame(self):
        cfg = tracking_config()
        frames = [(step * 0.1, [RadarTarget(0.0, 2.0, 0.0)]) for step in range(3)]
        hub = Hub(cfg, [(cfg["radars"][0], StampedSource(frames))])
        hub.tick(0.25)
        self.assertEqual(hub.tracker.tracks[0].hits, 3)

    def test_follows_a_walker_without_lag(self):
        tracker = Tracker(tracking_config()["tracking"])
        for step in range(31):                       # 1 m/s away from the radar
            tracker.update([Detection(2.5, 0.5 + step * 0.1, "radar1", 0.0, 2.5, 0.0)], step * 0.1)
        track = tracker.tracks[0]
        self.assertAlmostEqual(track.y, 3.5, delta=0.05)
        self.assertAlmostEqual(track.vy, 1.0, delta=0.1)

    def test_radar_speed_is_used_only_when_enabled(self):
        def vy_after_two_frames(**tracking):
            tracker = Tracker(tracking_config(**tracking)["tracking"])
            for step in range(2):
                tracker.update([Detection(2.5, 2.0, "radar1", 1.0, 2.5, 0.0)], step * 0.1)
            return tracker.tracks[0].vy
        self.assertLess(abs(vy_after_two_frames()), 0.1)
        self.assertGreater(vy_after_two_frames(speed_sign=1), 0.5)


if __name__ == "__main__":
    unittest.main()