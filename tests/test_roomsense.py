"""Tests for the RoomSense hub. Run from the project folder:  python -m unittest -v"""

import json
import math
import os
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from roomsense.calibration import (CalibrationError, preview_ascii,
                                  run_calibration, save_active_zone,
                                  solve_rectangle, validate_result)
from roomsense.config import load_config
from roomsense.fusion import Fusion
from roomsense.hub import Hub, build_hub
from roomsense.protocols import (CSI_MAGIC, Ld2450Parser, RadarTarget, encode_csi_packet,
                                 encode_ld2450, parse_csi_packet)
from roomsense.tracking import (Detection, Tracker, filter_active_tracks,
                                filter_detections, merge_detections, to_radar,
                                to_room)
from roomsense.wifi import WifiSensing

RADAR = {"id": "r1", "x": 2.5, "y": 0.0, "facing_deg": 90.0, "flip_x": False,
         "max_range": 6.0, "fov_deg": 120.0}


def config(**extra):
    data = {"room": {"width": 5.0, "depth": 4.0}, "radars": [dict(RADAR)],
            "zones": [{"name": "left", "x": 0, "y": 0, "w": 2.5, "h": 4},
                      {"name": "right", "x": 2.5, "y": 0, "w": 2.5, "h": 4}]}
    data.update(extra)
    return load_config(data=data)


class RadarProtocol(unittest.TestCase):
    def test_known_bytes(self):
        # Published example: bytes 0E 03 = 0x030E = 782 with the sign bit clear = -782 mm.
        frame = bytes.fromhex("AAFF0300" "0E03" "B186" "1000" "6801" + "00" * 16 + "55CC")
        (target,) = Ld2450Parser().feed(frame)[0]
        self.assertAlmostEqual(target.x, -0.782)
        self.assertAlmostEqual(target.y, 1.713)        # 0x86B1 -> positive 0x06B1 = 1713
        self.assertAlmostEqual(target.speed, -0.16)    # 0x0010 -> negative 16 cm/s

    def test_round_trip_and_empty_slots(self):
        frame = encode_ld2450([(-1.25, 3.5, 0.4), (0.0, 0.8, -0.2)])
        self.assertEqual(len(frame), 30)
        targets = Ld2450Parser().feed(frame)[0]
        self.assertEqual(len(targets), 2)
        self.assertAlmostEqual(targets[0].x, -1.25); self.assertAlmostEqual(targets[0].y, 3.5)
        self.assertAlmostEqual(targets[1].x, 0.0);   self.assertAlmostEqual(targets[1].speed, -0.2)
        self.assertEqual(Ld2450Parser().feed(encode_ld2450([])), [[]])

    def test_split_chunks_and_garbage(self):
        stream = b"\x01\x02\xAA\xFF" + encode_ld2450([(1, 2, 0)]) + b"\x99" + encode_ld2450([(2, 3, 0)])
        parser, frames = Ld2450Parser(), []
        for i in range(0, len(stream), 7):
            frames += parser.feed(stream[i:i + 7])
        self.assertEqual([round(f[0].x) for f in frames], [1, 2])
        byte_by_byte = Ld2450Parser()
        self.assertEqual(sum(len(byte_by_byte.feed(bytes([b]))) for b in stream), 2)

    def test_bad_footer_is_dropped(self):
        bad = bytearray(encode_ld2450([(1, 2, 0)])); bad[-1] = 0
        parser = Ld2450Parser()
        frames = parser.feed(bytes(bad) + encode_ld2450([(2, 3, 0)]))
        self.assertEqual(len(frames), 1); self.assertAlmostEqual(frames[0][0].x, 2.0)
        self.assertGreaterEqual(parser.frames_bad, 1)


class CsiProtocol(unittest.TestCase):
    def test_round_trip(self):
        iq = np.array([3, 4, -6, 8, 0, 0], dtype=np.int8)
        frame = parse_csi_packet(encode_csi_packet(7, 42, iq, freq_mhz=2412, rssi=-61))
        self.assertEqual((frame.node_id, frame.subcarriers, frame.freq_mhz, frame.sequence, frame.rssi),
                         (7, 3, 2412, 42, -61))
        np.testing.assert_allclose(frame.amplitude, [5, 10, 0])

    def test_header_layout_matches_firmware(self):
        packet = encode_csi_packet(9, 0x01020304, np.zeros(4, np.int8), freq_mhz=2437)
        self.assertEqual(packet[0:4], CSI_MAGIC.to_bytes(4, "little"))
        self.assertEqual(packet[4], 9)                                   # node id at byte 4
        self.assertEqual(int.from_bytes(packet[6:8], "little"), 2)       # subcarriers
        self.assertEqual(int.from_bytes(packet[8:12], "little"), 2437)   # frequency
        self.assertEqual(int.from_bytes(packet[12:16], "little"), 0x01020304)
        self.assertEqual(len(packet), 20 + 4)

    def test_rejects_other_packets(self):
        self.assertIsNone(parse_csi_packet(b"short"))
        other = bytearray(encode_csi_packet(1, 1, np.ones(8, np.int8))); other[0] = 0x10
        self.assertIsNone(parse_csi_packet(bytes(other)))


class Geometry(unittest.TestCase):
    def test_to_room(self):
        x, y = to_room(RADAR, RadarTarget(1.0, 2.0, 0))          # facing up the room
        self.assertAlmostEqual(x, 3.5); self.assertAlmostEqual(y, 2.0)
        side = dict(RADAR, x=0.0, y=2.0, facing_deg=0.0)          # on the left wall, facing right
        x, y = to_room(side, RadarTarget(1.0, 2.0, 0))
        self.assertAlmostEqual(x, 2.0); self.assertAlmostEqual(y, 1.0)
        x, y = to_room(dict(RADAR, flip_x=True), RadarTarget(1.0, 2.0, 0))
        self.assertAlmostEqual(x, 1.5)
        for radar in (RADAR, dict(RADAR, flip_x=True, facing_deg=27.0)):
            room_x, room_y = to_room(radar, RadarTarget(-0.7, 2.4, 0))
            radar_x, radar_y = to_radar(radar, room_x, room_y)
            self.assertAlmostEqual(radar_x, -0.7)
            self.assertAlmostEqual(radar_y, 2.4)

    def test_ghost_rejection(self):
        cfg = config(ignore_areas=[{"x": 4.0, "y": 3.0, "w": 1.0, "h": 1.0}])
        radar = cfg["radars"][0]
        targets = [RadarTarget(0.0, 2.0, 0),      # in the room: keep
                   RadarTarget(0.0, 5.5, 0),      # beyond the far wall
                   RadarTarget(-3.5, 1.0, 0),     # beyond the side wall
                   RadarTarget(2.0, 3.5, 0),      # inside the ignore area
                   RadarTarget(0.0, 9.0, 0),      # beyond the radar's range
                   RadarTarget(0.0, 4.2, 0)]      # just outside, within the margin: keep, clamped
        kept = filter_detections(cfg, radar, targets)
        self.assertEqual([(round(d.x, 2), round(d.y, 2)) for d in kept], [(2.5, 2.0), (2.5, 4.0)])

    def test_merge_between_radars_only(self):
        dets = [Detection(1.0, 1.0, "a"), Detection(1.3, 1.1, "b"),     # same person, two radars
                Detection(3.0, 3.0, "a"), Detection(3.3, 3.0, "a")]     # two people, one radar
        merged = merge_detections(dets, 0.6)
        self.assertEqual(len(merged), 3)
        self.assertAlmostEqual(merged[0].x, 1.15)


class Tracking(unittest.TestCase):
    def settings(self, **extra):
        return dict(config()["tracking"], **extra)

    def test_confirm_follow_and_lose(self):
        tracker, t = Tracker(self.settings()), 0.0
        self.assertEqual(tracker.update([Detection(1.0, 1.0, "r")], t), [])   # not yet trusted
        for step in range(1, 30):
            t = step * 0.1
            tracks = tracker.update([Detection(1.0 + 0.1 * step, 1.0, "r")], t)   # 1 m/s
        self.assertEqual(len(tracks), 1)
        self.assertEqual(tracks[0].slot, 0)
        self.assertAlmostEqual(tracks[0].x, 3.9, delta=0.15)
        self.assertAlmostEqual(tracks[0].speed, 1.0, delta=0.15)
        self.assertEqual(len(tracker.update([], t + 0.5)), 1)     # brief dropout survives
        self.assertEqual(len(tracker.update([], t + 1.2)), 0)     # then it is forgotten

    def test_one_blip_never_counts(self):
        tracker = Tracker(self.settings())
        tracker.update([Detection(2, 2, "r")], 0.0)
        for step in range(1, 20):
            self.assertEqual(tracker.update([], step * 0.1), [])

    def test_two_people_keep_their_slots(self):
        tracker = Tracker(self.settings())
        for step in range(40):
            t = step * 0.1
            tracks = tracker.update([Detection(0.5 + 0.08 * step, 1.0, "r"),
                                     Detection(4.5 - 0.08 * step, 3.0, "r")], t)
        self.assertEqual(sorted(tr.slot for tr in tracks), [0, 1])
        by_slot = {tr.slot: tr for tr in tracks}
        self.assertGreater(by_slot[0].x, 3.0); self.assertLess(by_slot[1].x, 2.0)

    def test_jump_starts_new_track_and_cap(self):
        tracker = Tracker(self.settings(max_tracks=2))
        for step in range(10):
            tracker.update([Detection(1, 1, "r")], step * 0.1)
        for step in range(10, 20):                    # far beyond the gate: a different target
            tracks = tracker.update([Detection(4, 3, "r")], step * 0.1)
        self.assertEqual({tr.slot for tr in tracker.tracks}, {0, 1})
        for step in range(20, 30):                    # a third target has no free slot
            tracker.update([Detection(1, 1, "r"), Detection(4, 3, "r"), Detection(2.5, 2, "r")],
                           step * 0.1)
        self.assertEqual(len(tracker.tracks), 2)


class WifiTests(unittest.TestCase):
    def frame(self, t, wobble, node=1):
        k = np.arange(32)
        amp = 20 + 5 * np.sin(k / 4) + wobble * 4 * np.sin(2 * np.pi * (0.8 + 0.05 * k) * t + k)
        amp = amp + np.random.default_rng(int(t * 1000) + node).normal(0, 0.1, 32)
        iq = np.zeros(64); iq[0::2] = amp
        return parse_csi_packet(encode_csi_packet(node, int(t * 20), np.round(iq)))

    def run_phase(self, wifi, start, seconds, wobble):
        states, t = [], start
        while t < start + seconds:
            wifi.add(self.frame(t, wobble), t); wifi.add(self.frame(t, wobble, node=2), t)
            states.append(wifi.status(t)); t += 0.05
        return states, t

    def test_states(self):
        wifi = WifiSensing(config()["wifi"])
        self.assertEqual(wifi.status(0.0)["state"], "no_data")
        states, t = self.run_phase(wifi, 0.0, 10.5, 0.0)
        self.assertEqual(states[30]["state"], "calibrating")
        self.assertFalse(any(s["occupied"] for s in states))
        states, t = self.run_phase(wifi, t, 4.0, 0.0)
        self.assertTrue(all(s["state"] == "empty" for s in states))
        states, t = self.run_phase(wifi, t, 4.0, 1.0)                    # someone moves
        self.assertEqual(states[-1]["state"], "occupied")
        self.assertGreater(states[-1]["level"], 0.3)
        self.assertEqual(states[-1]["nodes"], [1, 2])
        states, t = self.run_phase(wifi, t, 4.0, 0.0)                    # still again
        self.assertEqual(states[-1]["state"], "empty")
        self.assertEqual(wifi.status(t + 5.0)["state"], "no_data")       # nodes went silent


class FusionTests(unittest.TestCase):
    WIFI_OFF = {"state": "empty", "occupied": False, "level": 0.0, "score": 0, "nodes": [1]}
    WIFI_ON = {"state": "occupied", "occupied": True, "level": 0.6, "score": 0, "nodes": [1]}

    def walk(self, fusion, tracker, xs, start, wifi):
        events, state = [], None
        for i, x in enumerate(xs):
            now = start + i * 0.1
            state = fusion.update(tracker.update([Detection(x, 2.0, "r")] if x is not None else [], now),
                                  wifi, now)
            events += state["events"]
        return events, state

    def test_zone_and_room_events(self):
        cfg = config(); fusion, tracker = Fusion(cfg), Tracker(cfg["tracking"])
        xs = [1.0 + 0.05 * i for i in range(60)]                  # walks left -> right
        events, state = self.walk(fusion, tracker, xs, 0.0, self.WIFI_OFF)
        self.assertEqual(events, [("zone_enter", "left", 0), ("room_occupied", "", -1),
                                  ("zone_leave", "left", 0), ("zone_enter", "right", 0)])
        self.assertEqual(state["zones"], {"left": 0, "right": 1})
        self.assertEqual(state["count"], 1)
        self.assertAlmostEqual(state["tracks"][0]["nx"], state["tracks"][0]["x"] / 5.0, places=3)
        events, state = self.walk(fusion, tracker, [None] * 30, 6.0, self.WIFI_OFF)
        self.assertEqual(events, [("zone_leave", "right", 0), ("room_empty", "", -1)])
        self.assertFalse(state["occupied"])

    def test_wifi_only_presence(self):
        cfg = config(); fusion = Fusion(cfg)
        state = fusion.update([], self.WIFI_ON, 0.0)
        self.assertTrue(state["occupied"]); self.assertTrue(state["unseen_presence"])
        self.assertEqual(state["count"], 0); self.assertEqual(state["movement"], 0.6)
        self.assertIn(("room_occupied", "", -1), state["events"])


class EndToEndSimulation(unittest.TestCase):
    """Simulated bytes -> parsers -> quality -> tracking -> fusion, on a fast clock."""

    def test_full_pipeline(self):
        cfg = config()
        hub = build_hub(cfg, simulate=True)
        world = hub.radar_sources[0][1].world
        quiet_states, busy = [], []
        events, errors, after = [], [], []
        for step in range(int(60 / 0.05)):
            now = 100.0 + step * 0.05
            state = hub.tick(now)
            events += [e[0] for e in state["events"]]
            elapsed = now - 100.0
            people = world.people(now)
            if elapsed < world.quiet - 0.5:
                quiet_states.append(state)
            elif elapsed > world.quiet + 41.5:             # everyone has left
                after.append(state)
            elif world.quiet + 3.0 < elapsed < world.quiet + 39.0:
                busy.append((state, len(people)))
                for track in state["tracks"]:
                    errors.append(min(math.hypot(track["x"] - p.x, track["y"] - p.y) for p in people))
        # quiet period: nobody tracked, room not occupied, ghosts thrown away
        self.assertTrue(all(s["count"] == 0 and not s["occupied"] for s in quiet_states))
        self.assertEqual(quiet_states[-1]["wifi"]["state"], "empty")
        self.assertGreater(hub.rejected, 0)
        # busy period: people are found, close to where they really are
        self.assertGreater(len(errors), 200)
        self.assertLess(float(np.median(errors)), 0.25)
        self.assertLess(float(np.percentile(errors, 95)), 0.6)
        never_more = sum(1 for s, truth in busy if s["count"] <= truth) / len(busy)
        self.assertGreater(never_more, 0.97)                  # almost no invented people
        found = sum(1 for s, truth in busy if s["count"] >= 1) / len(busy)
        self.assertGreater(found, 0.9)
        self.assertGreater(sum(1 for s, _ in busy if s["wifi"]["occupied"]) / len(busy), 0.6)
        self.assertIn("room_occupied", events); self.assertIn("zone_enter", events)
        # after everyone leaves: tracks are dropped and the room reads empty again
        self.assertGreater(len(after), 20)
        self.assertTrue(all(s["count"] == 0 for s in after))
        self.assertFalse(after[-1]["occupied"]); self.assertIn("room_empty", events)
        self.assertGreater(hub.radar_frames["r1"], 500)

    def test_radar_only_and_wifi_only(self):
        radar_only = build_hub(config(wifi={"enabled": False}), simulate=True)
        self.assertIsNone(radar_only.csi_source)
        self.assertEqual(radar_only.tick(1.0)["wifi"]["state"], "no_data")
        wifi_only = build_hub(config(radars=[]), simulate=True)
        last = None
        for step in range(int(30 / 0.05)):
            last = wifi_only.tick(step * 0.05)
        self.assertEqual(last["count"], 0)
        self.assertTrue(last["occupied"] and last["unseen_presence"])


class Outputs(unittest.TestCase):
    def test_osc_messages(self):
        from pythonosc.dispatcher import Dispatcher
        from pythonosc.osc_server import BlockingOSCUDPServer
        from roomsense.outputs import OscOutput, status_line
        got = {}
        dispatcher = Dispatcher()
        dispatcher.set_default_handler(lambda address, *values: got.__setitem__(address, values))
        server = BlockingOSCUDPServer(("127.0.0.1", 9131), dispatcher)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        state = {"occupied": True, "count": 1, "movement": 0.4, "unseen_presence": False,
                 "wifi": {"state": "occupied", "occupied": True, "level": 0.5, "nodes": [1]},
                 "zones": {"left": 1, "right": 0},
                 "events": [("zone_enter", "left", 0), ("room_occupied", "", -1)],
                 "tracks": [{"slot": 0, "x": 1.5, "y": 2.0, "nx": 0.3, "ny": 0.5, "speed": 0.9,
                             "confidence": 1.0, "zone": "left", "trail": []}]}
        output = OscOutput("127.0.0.1", 9131, max_tracks=3, simulated=True)
        output.send(state)
        time.sleep(0.5); server.shutdown(); server.server_close(); output.client._sock.close()
        self.assertEqual(got["/room/simulated"], (1,)); self.assertEqual(got["/room/occupied"], (1,))
        self.assertEqual(got["/room/count"], (1,))
        self.assertEqual(got["/track/0/active"], (1,)); self.assertEqual(got["/track/1/active"], (0,))
        self.assertAlmostEqual(got["/track/0/position"][0], 1.5)
        self.assertAlmostEqual(got["/track/0/normalized"][1], 0.5)
        self.assertEqual(got["/zone/left/occupied"], (1,)); self.assertEqual(got["/zone/right/count"], (0,))
        self.assertEqual(got["/event/zone_enter"], ("left", 0)); self.assertEqual(got["/event/room_occupied"], (1,))
        self.assertNotIn("/track/1/position", got)
        self.assertIn("[SIMULATED]", status_line(state, True))


class ConfigTests(unittest.TestCase):
    def test_defaults_and_validation(self):
        cfg = load_config(data={"radars": [{"port": "COM9"}]})
        self.assertEqual(cfg["radars"][0]["id"], "radar1"); self.assertEqual(cfg["radars"][0]["max_range"], 6.0)
        self.assertEqual(cfg["radars"][0]["baud"], 256000)
        self.assertEqual(cfg["radars"][0]["transport"], "serial")
        self.assertEqual(cfg["wifi"]["listen_port"], 5005)
        bridged = load_config(data={"radars": [{"port": "COM4", "baud": 115200}]})
        self.assertEqual(bridged["radars"][0]["baud"], 115200)
        for invalid_baud in (0, -1, 115200.5, True):
            with self.assertRaises(ValueError):
                load_config(data={"radars": [{"baud": invalid_baud}]})
        tcp = load_config(data={"radars": [{"transport": "tcp"}]})["radars"][0]
        self.assertEqual((tcp["tcp_host"], tcp["tcp_port"]), ("192.168.4.1", 9001))
        for invalid_tcp in ({"transport": "udp"}, {"transport": "tcp", "tcp_port": 0},
                            {"transport": "tcp", "tcp_port": 65536},
                            {"transport": "tcp", "tcp_host": ""}):
            with self.assertRaises(ValueError):
                load_config(data={"radars": [invalid_tcp]})
        with self.assertRaises(ValueError):
            load_config(data={"zones": [{"name": "a", "x": 0, "y": 0, "w": 1}]})
        with self.assertRaises(ValueError):
            load_config(data={"zones": [{"name": "a", "x": 0, "y": 0, "w": 1, "h": 1},
                                        {"name": "a", "x": 1, "y": 0, "w": 1, "h": 1}]})

    def test_shipped_config_loads(self):
        import os
        cfg = load_config(os.path.join(os.path.dirname(__file__), "..", "config.json"))
        self.assertEqual(len(cfg["radars"]), 1); self.assertEqual(len(cfg["zones"]), 2)
        self.assertFalse(cfg["active_zone"]["enabled"])


class CalibrationTests(unittest.TestCase):
    def test_rectangle_bounds_and_dimensions(self):
        result = solve_rectangle(
            [(1, 1), (1, 4), (5, 1), (5, 4)],
            minimum_samples=4,
            boundary_percentile=0,
        )
        self.assertEqual((result.min_x, result.max_x, result.min_y, result.max_y),
                         (1.0, 5.0, 1.0, 4.0))
        self.assertEqual((result.width, result.height), (4.0, 3.0))
        self.assertEqual((result.centre_x, result.centre_y), (3.0, 2.5))

    def test_negative_coordinates_and_invalid_samples(self):
        result = solve_rectangle(
            [(-2, -1), (-2, 2), (3, -1), (3, 2), (float("nan"), 1), None],
            minimum_samples=4,
            boundary_percentile=0,
        )
        self.assertEqual((result.min_x, result.max_x, result.min_y, result.max_y),
                         (-2.0, 3.0, -1.0, 2.0))
        self.assertEqual(result.rejected_samples, 2)

    def test_outlier_percentile_and_sample_count_validation(self):
        samples = [(1, 1), (1, 4), (5, 1), (5, 4)] * 25 + [(100, 100)]
        result = solve_rectangle(samples, minimum_samples=50, boundary_percentile=2)
        self.assertLess(result.max_x, 10)
        self.assertLess(result.max_y, 10)
        with self.assertRaises(CalibrationError):
            solve_rectangle([(1, 1)], minimum_samples=2)

    def test_preview_includes_samples_bounds_and_radar_origin(self):
        result = solve_rectangle(
            [(-1, 1), (-1, 3), (1, 1), (1, 3)],
            minimum_samples=4,
            boundary_percentile=0,
        )
        preview = preview_ascii(result, RADAR, [(-1, 1), (1, 3), (0, 2)])
        self.assertIn("R = radar origin", preview)
        self.assertIn("#", preview)
        self.assertIn(".", preview)
        self.assertIn("size=2.00 x 2.00 m", preview)

    def test_degenerate_and_out_of_range_rectangles_are_rejected(self):
        with self.assertRaises(CalibrationError):
            solve_rectangle([(1, 1), (1, 4), (1, 2)], minimum_samples=3,
                            boundary_percentile=0)
        oversized = solve_rectangle(
            [(0, 1), (0, 4), (6, 1), (6, 4)],
            minimum_samples=4,
            boundary_percentile=0,
        )
        with self.assertRaises(CalibrationError):
            validate_result(oversized, dict(RADAR),
                            {"width": 10, "depth": 10})
        outside_room = solve_rectangle(
            [(-1, 1), (-1, 2), (1, 1), (1, 2)],
            minimum_samples=4,
            boundary_percentile=0,
        )
        with self.assertRaises(CalibrationError):
            validate_result(outside_room, dict(RADAR, x=4.5),
                            {"width": 5, "depth": 4})

    def test_saving_preserves_configuration_and_backs_it_up(self):
        original = {"room": {"width": 5.0, "depth": 4.0},
                    "radars": [{"id": "radar1", "port": "COM5", "x": 2.5, "y": 0.0,
                                "facing_deg": 90}],
                    "wifi": {"enabled": False}, "custom_setting": "keep"}
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "config.json")
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(original, handle)
            result = solve_rectangle(
                [(-1, 1), (-1, 3), (1, 1), (1, 3)],
                minimum_samples=4,
                boundary_percentile=0,
            )
            backup = save_active_zone(path, result, "radar1")
            with open(backup, "r", encoding="utf-8") as handle:
                self.assertEqual(json.load(handle), original)
            saved = load_config(path)
            self.assertTrue(saved["active_zone"]["enabled"])
            self.assertEqual(saved["custom_setting"], "keep")
            self.assertEqual(saved["wifi"]["enabled"], False)

    def test_cancel_does_not_change_config_or_create_backup(self):
        original = {
            "room": {"width": 5.0, "depth": 4.0},
            "radars": [{"id": "r1", "port": "COM5", "x": 2.5, "y": 0.0,
                        "facing_deg": 90}],
            "wifi": {"enabled": False},
        }

        class ReadySource:
            parser = SimpleNamespace(frames_ok=1)
            closed = False

            def read(self, _now):
                return [[RadarTarget(0.0, 1.0, 0.0)]]

            def close(self):
                self.closed = True

        source = ReadySource()
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "config.json")
            original_text = json.dumps(original)
            with open(path, "w", encoding="utf-8") as handle:
                handle.write(original_text)
            with patch("roomsense.hub.assign_ports"), \
                    patch("roomsense.sources.RadarSerialSource", return_value=source), \
                    patch("builtins.input", return_value="n"):
                run_calibration(load_config(data=original), path)
            with open(path, "r", encoding="utf-8") as handle:
                self.assertEqual(handle.read(), original_text)
            self.assertFalse(os.path.exists(path + ".bak"))

    def test_tcp_calibration_uses_tcp_source(self):
        original = {
            "room": {"width": 5.0, "depth": 4.0},
            "radars": [{"id": "r1", "transport": "tcp",
                        "tcp_host": "192.168.4.1", "tcp_port": 9001}],
            "wifi": {"enabled": False},
        }

        class ReadySource:
            parser = SimpleNamespace(frames_ok=1)
            closed = False

            def read(self, _now):
                return [[RadarTarget(0.0, 1.0, 0.0)]]

            def close(self):
                self.closed = True

        source = ReadySource()
        with patch("roomsense.hub.assign_ports"), \
                patch("roomsense.sources.RadarTcpSource", return_value=source) as tcp_source, \
                patch("builtins.input", return_value="n"):
            run_calibration(load_config(data=original), "unused-config.json")
        tcp_source.assert_called_once()
        self.assertEqual(tcp_source.call_args.args[0]["transport"], "tcp")
        self.assertTrue(source.closed)

    def test_invalid_active_zone_config_is_rejected(self):
        with self.assertRaises(ValueError):
            load_config(data={"radars": [dict(RADAR)],
                              "active_zone": {"enabled": True, "radar_id": "r1",
                                              "min_x": 1, "max_x": 1, "min_y": 1, "max_y": 2}})
        with self.assertRaises(ValueError):
            load_config(data={"radars": [dict(RADAR)],
                              "active_zone": {"enabled": True, "radar_id": "unknown",
                                              "min_x": -1, "max_x": 1, "min_y": 1, "max_y": 2}})


class ActiveZoneTests(unittest.TestCase):
    ZONE = {"enabled": True, "radar_id": "test", "min_x": 1.0, "max_x": 2.0,
            "min_y": 1.0, "max_y": 3.0}

    def test_inside_outside_boundaries_multiple_and_invalid_tracks(self):
        radar = {"id": "test", "x": 0.0, "y": 0.0, "facing_deg": 90, "flip_x": False}
        points = [
            SimpleNamespace(x=1.5, y=2.0),
            SimpleNamespace(x=2.1, y=2.0),
            SimpleNamespace(x=2.0, y=3.0),
            SimpleNamespace(x=float("nan"), y=2.0),
            SimpleNamespace(x="invalid", y=2.0),
            SimpleNamespace(y=2.0),
        ]
        kept = filter_active_tracks(points, self.ZONE, radar)
        self.assertEqual(kept, [points[0], points[2]])
        self.assertIs(filter_active_tracks(points, {"enabled": False}, radar), points)

    def test_tracking_slot_survives_leaving_and_reentering_zone(self):
        zone = dict(self.ZONE, radar_id="r1", min_x=-1.2, max_x=-0.5)
        cfg = config(active_zone=zone, wifi={"enabled": False})

        class Frames:
            def __init__(self):
                self.targets = ([RadarTarget(-1.0, 2.0, 0.1)] * 6
                                + [RadarTarget(-0.3, 2.0, 0.1)] * 6
                                + [RadarTarget(-1.0, 2.0, 0.1)] * 6)

            def read(self, _now):
                return [[self.targets.pop(0)]] if self.targets else []

            def close(self):
                pass

        source = Frames()
        hub = Hub(cfg, [(cfg["radars"][0], source)], None)
        states = [hub.tick(step * 0.1) for step in range(18)]
        self.assertEqual(states[5]["count"], 1)
        self.assertEqual(states[11]["count"], 0)
        self.assertEqual(states[17]["count"], 1)
        self.assertEqual(states[5]["tracks"][0]["slot"], states[17]["tracks"][0]["slot"])
        self.assertEqual(hub.tracker.tracks[0].slot, states[17]["tracks"][0]["slot"])


if __name__ == "__main__":
    unittest.main()


# ===================================================================
# Vital signs, plug-and-play detection and the web feed
# ===================================================================
import urllib.error
import urllib.request

from roomsense.hub import assign_ports
from roomsense.protocols import Mr60Parser, encode_mr60
from roomsense.vitals import VitalsState

HAS_PTY = hasattr(os, "openpty")


class VitalsProtocol(unittest.TestCase):
    def test_hand_built_frame(self):
        # breathing 16.0 = float32 00 00 80 41; header checksum = NOT(01^00^07^00^04^0A^14)
        frame = bytes.fromhex("01 0007 0004 0A14 E3 00008041 3E")
        parser = Mr60Parser()
        self.assertEqual(parser.feed(frame), [("breathing", 16.0)])
        self.assertEqual((parser.frames_ok, parser.frames_bad), (1, 0))
        self.assertEqual(encode_mr60("breathing", 16.0, frame_id=7), frame)

    def test_all_kinds_round_trip(self):
        stream = (encode_mr60("presence", True) + encode_mr60("heart", 71.5)
                  + encode_mr60("distance", 82.0) + encode_mr60("presence", False))
        readings = Mr60Parser().feed(stream)
        self.assertEqual([r[0] for r in readings], ["presence", "heart", "distance", "presence"])
        self.assertEqual(readings[0][1], True); self.assertAlmostEqual(readings[1][1], 71.5)
        self.assertAlmostEqual(readings[2][1], 82.0); self.assertEqual(readings[3][1], False)

    def test_noise_chunks_and_bad_checksums(self):
        good = encode_mr60("heart", 66.0)
        bad_payload = bytearray(encode_mr60("heart", 99.0)); bad_payload[-1] ^= 0xFF
        bad_header = bytearray(encode_mr60("heart", 98.0)); bad_header[7] ^= 0xFF
        stream = b"\x01\x01\x00\x7f" + bytes(bad_payload) + good + bytes(bad_header) + good
        parser, readings = Mr60Parser(), []
        for i in range(0, len(stream), 3):
            readings += parser.feed(stream[i:i + 3])
        self.assertEqual(readings, [("heart", 66.0), ("heart", 66.0)])
        self.assertGreaterEqual(parser.frames_bad, 2)
        self.assertEqual(Mr60Parser().feed(encode_mr60("heart", 400.0)), [])   # impossible value


class VitalsLogic(unittest.TestCase):
    def test_quality_states(self):
        v = VitalsState("v1")
        self.assertEqual(v.status(0.0)["quality"], "no_data")
        v.add([("presence", False)], 1.0)
        self.assertEqual(v.status(1.0)["quality"], "no_person")
        v.add([("presence", True)], 2.0)
        self.assertEqual(v.status(2.0)["quality"], "settling")
        for i in range(4):
            v.add([("breathing", 15.0 + i * 0.1), ("heart", 70.0 + i)], 3.0 + i)
        status = v.status(6.0)
        self.assertEqual(status["quality"], "settling")              # only 4 readings so far
        self.assertIsNotNone(status["breathing_bpm"])
        v.add([("breathing", 15.2), ("heart", 72.0), ("distance", 81.0)], 7.0)
        status = v.status(7.0)
        self.assertEqual(status["quality"], "ok")
        self.assertAlmostEqual(status["breathing_bpm"], 15.2, delta=0.2)
        self.assertAlmostEqual(status["heart_bpm"], 72.0, delta=1.5)
        self.assertEqual(status["distance_cm"], 81.0)
        v.add([("heart", 20.0), ("breathing", 55.0)], 7.5)           # implausible: ignored
        self.assertAlmostEqual(v.status(7.5)["heart_bpm"], 72.0, delta=1.5)
        v.add([("presence", True)], 14.0)                             # alive, but no new values
        self.assertEqual(v.status(14.0)["quality"], "stale")
        self.assertIsNone(v.status(14.0)["heart_bpm"])
        v.add([("presence", False)], 15.0)                            # person left: values cleared
        self.assertEqual(v.status(15.0)["quality"], "no_person")
        self.assertEqual(v.status(30.0)["quality"], "no_data")        # sensor went silent

    def test_works_without_presence_frames(self):
        v = VitalsState("v1")
        for i in range(6):
            v.add([("breathing", 14.0), ("heart", 68.0)], float(i))
        self.assertEqual(v.status(5.0)["quality"], "ok")
        self.assertTrue(v.status(5.0)["present"])


class VitalsEndToEnd(unittest.TestCase):
    def test_simulated_vitals_reach_the_state(self):
        hub = build_hub(config(), simulate=True)
        world = hub.radar_sources[0][1].world
        seen = []
        for step in range(int(40 / 0.05)):
            state = hub.tick(50.0 + step * 0.05)
            seen.append(state["vitals"][0])
        self.assertEqual(seen[int((world.quiet - 2) / 0.05)]["quality"], "no_person")
        ok = [v for v in seen if v["quality"] == "ok"]
        self.assertGreater(len(ok), 200)
        self.assertAlmostEqual(ok[-1]["breathing_bpm"], 15.0, delta=2.0)
        self.assertAlmostEqual(ok[-1]["heart_bpm"], 72.0, delta=5.0)


class PlugAndPlay(unittest.TestCase):
    def test_auto_ports_are_filled_and_vitals_added(self):
        cfg = load_config(data={"radars": [{"x": 2.5}, {"x": 1.0, "port": "COM3"}]})
        assign_ports(cfg, detect=lambda: {"ld2450": ["COM7", "COM3"], "mr60bha2": ["COM9"], "unknown": ["COM1"]})
        self.assertEqual([r["port"] for r in cfg["radars"]], ["COM7", "COM3"])
        self.assertEqual(cfg["vitals"], [{"id": "vitals1", "port": "COM9"}])

    def test_nothing_found_leaves_auto(self):
        cfg = load_config(data={"radars": [{}], "vitals": [{}]})
        assign_ports(cfg, detect=lambda: {"ld2450": [], "mr60bha2": [], "unknown": []})
        self.assertEqual(cfg["radars"][0]["port"], "auto"); self.assertEqual(cfg["vitals"][0]["port"], "auto")

    def test_switch_off(self):
        cfg = load_config(data={"radars": [{}], "auto_detect": False})
        assign_ports(cfg, detect=lambda: self.fail("must not scan when auto_detect is false"))

    def test_radar_serial_source_uses_configured_baud(self):
        from roomsense.sources import RadarSerialSource
        with patch("serial.Serial") as serial_open, patch("threading.Thread") as thread:
            source = RadarSerialSource({"id": "radar1", "port": "COM4", "baud": 115200})
            serial_open.assert_called_once_with("COM4", 115200, timeout=0.1)
            thread.return_value.start.assert_called_once_with()
            source.close()

    def test_detect_recognizes_ld2450_at_esp32_bridge_baud(self):
        from roomsense.sources import detect_sensors
        with patch("roomsense.sources._sniff", side_effect=[False, True]) as sniff:
            found = detect_sensors(["COM4"])
        self.assertEqual(found, {"ld2450": ["COM4"], "mr60bha2": [], "unknown": []})
        self.assertEqual(sniff.call_args_list[1].args[:2], ("COM4", 115200))

    def test_tcp_radar_source_parses_split_ld2450_frames(self):
        import socket
        from roomsense.sources import RadarTcpSource

        server = socket.socket()
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        server.settimeout(2.0)
        port = server.getsockname()[1]
        frame = encode_ld2450([(0.3, 2.0, 0.1)])
        sent = threading.Event()

        def send_frame():
            try:
                connection, _address = server.accept()
                with connection:
                    connection.sendall(frame[:11])
                    connection.sendall(frame[11:])
                    sent.set()
            except OSError:
                return

        sender = threading.Thread(target=send_frame, daemon=True)
        sender.start()
        source = RadarTcpSource({
            "id": "radar1", "tcp_host": "127.0.0.1", "tcp_port": port,
        })
        try:
            deadline = time.monotonic() + 2.0
            frames = []
            while time.monotonic() < deadline and not frames:
                frames = source.read(time.monotonic())
                time.sleep(0.01)
            self.assertTrue(sent.is_set())
            self.assertEqual(len(frames), 1)
            self.assertAlmostEqual(frames[0][0].x, 0.3)
            self.assertAlmostEqual(frames[0][0].y, 2.0)
        finally:
            source.close()
            server.close()
            sender.join(timeout=1.0)

    @unittest.skipUnless(HAS_PTY, "needs pseudo-terminals")
    def test_detect_real_ports(self):
        from roomsense.sources import VitalsSerialSource, detect_sensors
        pairs = [os.openpty() for _ in range(4)]
        names = [os.ttyname(slave) for _, slave in pairs]
        running = True

        def feed(master, data, gap):
            while running:
                try:
                    os.write(master, data)
                except OSError:
                    return
                time.sleep(gap)
        threading.Thread(target=feed, args=(pairs[0][0], encode_ld2450([(0.3, 2.0, 0.1)]), 0.1), daemon=True).start()
        threading.Thread(target=feed, args=(pairs[1][0], encode_mr60("presence", True) + encode_mr60("heart", 70.0), 0.3),
                         daemon=True).start()
        threading.Thread(target=feed, args=(pairs[2][0], encode_ld2450([(0.3, 2.0, 0.1)]), 0.1), daemon=True).start()
        try:
            found = detect_sensors(names)
            self.assertEqual(found, {"ld2450": [names[0], names[2]], "mr60bha2": [names[1]], "unknown": [names[3]]})
            source = VitalsSerialSource({"id": "v", "port": names[1]})
            time.sleep(1.0)
            readings = source.read(0)
            source.close()
            self.assertIn(("heart", 70.0), readings)
        finally:
            running = False


class WebFeed(unittest.TestCase):
    def test_websocket_and_page(self):
        from websockets.sync.client import connect
        from roomsense.web import WebOutput
        cfg = config(web={"enabled": True, "host": "127.0.0.1", "http_port": 8191, "ws_port": 8192})
        hub = build_hub(cfg, simulate=True)
        web = WebOutput(cfg, simulated=True)
        try:
            page = urllib.request.urlopen("http://127.0.0.1:8191/").read().decode()
            self.assertIn('var WS_PORT = "8192"', page); self.assertNotIn("__WS_PORT__", page)
            with self.assertRaises(urllib.error.HTTPError):
                urllib.request.urlopen("http://127.0.0.1:8191/../config.json")
            with connect("ws://127.0.0.1:8192") as a, connect("ws://127.0.0.1:8192") as b:
                hello = json.loads(a.recv(timeout=3))
                self.assertEqual(hello["type"], "hello"); self.assertTrue(hello["simulated"])
                self.assertEqual(hello["room"], {"width": 5.0, "depth": 4.0})
                self.assertEqual([z["name"] for z in hello["zones"]], ["left", "right"])
                self.assertEqual(hello["vitals"], ["vitals1"])
                json.loads(b.recv(timeout=3))
                time.sleep(0.2)
                state = None
                for step in range(int(25 / 0.05)):              # run past the quiet period
                    state = hub.tick(10.0 + step * 0.05)
                web.send(state)
                got = json.loads(a.recv(timeout=3))
                self.assertEqual(got["type"], "state")
                self.assertEqual(got["count"], state["count"]); self.assertGreaterEqual(got["count"], 1)
                self.assertIsInstance(got["tracks"][0]["trail"][0], list)
                self.assertEqual(set(got["zones"]), {"left", "right"})
                self.assertIn("quality", got["vitals"][0])
                self.assertEqual(json.loads(b.recv(timeout=3))["type"], "state")   # both clients served
                fusion_events = [("zone_enter", "left", 0)]
                web.send(dict(state, events=fusion_events))
                self.assertEqual(json.loads(a.recv(timeout=3))["events"],
                                 [{"kind": "zone_enter", "zone": "left", "slot": 0}])
            time.sleep(0.2)
            web.send(state)                                     # no clients left: must not fail
            time.sleep(0.2)
        finally:
            web.close()


class OscVitals(unittest.TestCase):
    def test_vitals_messages(self):
        from pythonosc.dispatcher import Dispatcher
        from pythonosc.osc_server import BlockingOSCUDPServer
        from roomsense.outputs import OscOutput, status_line
        got = {}
        dispatcher = Dispatcher()
        dispatcher.set_default_handler(lambda address, *values: got.__setitem__(address, values))
        server = BlockingOSCUDPServer(("127.0.0.1", 9132), dispatcher)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        state = {"occupied": True, "count": 0, "movement": 0.0, "unseen_presence": False,
                 "wifi": {"state": "empty", "occupied": False, "level": 0.0, "nodes": []},
                 "zones": {}, "events": [], "tracks": [],
                 "vitals": [{"id": "vitals1", "present": True, "breathing_bpm": 15.5, "heart_bpm": 71.0,
                             "distance_cm": 80.0, "quality": "ok"},
                            {"id": "vitals2", "present": False, "breathing_bpm": None, "heart_bpm": None,
                             "distance_cm": None, "quality": "no_person"}]}
        output = OscOutput("127.0.0.1", 9132, max_tracks=1)
        output.send(state)
        time.sleep(0.5); server.shutdown(); server.server_close(); output.client._sock.close()
        self.assertEqual(got["/vitals/vitals1/valid"], (1,)); self.assertEqual(got["/vitals/vitals2/valid"], (0,))
        self.assertAlmostEqual(got["/vitals/vitals1/breathing"][0], 15.5)
        self.assertAlmostEqual(got["/vitals/vitals1/heart"][0], 71.0)
        self.assertEqual(got["/vitals/vitals2/heart"], (0.0,))
        self.assertIn("vitals1:ok(br 15.5 hr 71.0)", status_line(state, False))
