"""Tests for the TCP LD2450 reader and RoomSense tracking pipeline."""

import json
import os
import socket
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from roomsense.calibration import save_active_zone, solve_rectangle, validate_result
from roomsense.config import load_config
from roomsense.fusion import Fusion
from roomsense.hub import Hub, build_hub
from roomsense.protocols import Ld2450Parser, RadarTarget, encode_ld2450
from roomsense.sources import RadarTcpSource
from roomsense.tracking import (filter_active_tracks, filter_detections, to_radar,
                                to_room)

RADAR = {
    "id": "radar1",
    "transport": "tcp",
    "tcp_host": "127.0.0.1",
    "tcp_port": 9001,
    "x": 2.5,
    "y": 0.0,
    "facing_deg": 90.0,
    "flip_x": False,
    "max_range": 6.0,
    "fov_deg": 120.0,
}


def config(**extra):
    data = {
        "room": {"width": 5.0, "depth": 4.0},
        "radars": [dict(RADAR)],
        "zones": [
            {"name": "left", "x": 0, "y": 0, "w": 2.5, "h": 4},
            {"name": "right", "x": 2.5, "y": 0, "w": 2.5, "h": 4},
        ],
    }
    data.update(extra)
    return load_config(data=data)


def sample_state():
    return {
        "time": 1.0,
        "occupied": True,
        "count": 1,
        "movement": 0.4,
        "zones": {"left": 0, "right": 1},
        "events": [("zone_enter", "right", 0)],
        "tracks": [{
            "slot": 0, "x": 3.0, "y": 2.0, "nx": 0.6, "ny": 0.5,
            "speed": 0.6, "confidence": 1.0, "zone": "right",
            "trail": [(3.0, 2.0)],
        }],
    }


class RadarProtocolTests(unittest.TestCase):
    def test_decodes_known_ld2450_frame(self):
        frame = bytes.fromhex("AAFF0300" "0E03" "B186" "1000" "6801" + "00" * 16 + "55CC")
        (target,) = Ld2450Parser().feed(frame)[0]
        self.assertAlmostEqual(target.x, -0.782)
        self.assertAlmostEqual(target.y, 1.713)
        self.assertAlmostEqual(target.speed, -0.16)

    def test_parses_frames_across_tcp_chunks_and_skips_noise(self):
        stream = (b"\x01\x02\xAA\xFF" + encode_ld2450([(1, 2, 0)])
                  + b"\x99" + encode_ld2450([(2, 3, 0)]))
        parser, frames = Ld2450Parser(), []
        for offset in range(0, len(stream), 7):
            frames.extend(parser.feed(stream[offset:offset + 7]))
        self.assertEqual([round(frame[0].x) for frame in frames], [1, 2])
        self.assertEqual(parser.frames_ok, 2)

    def test_empty_slots_and_bad_footer(self):
        parser = Ld2450Parser()
        self.assertEqual(parser.feed(encode_ld2450([])), [[]])
        invalid = bytearray(encode_ld2450([(1, 2, 0)]))
        invalid[-1] = 0
        frames = parser.feed(bytes(invalid) + encode_ld2450([(2, 3, 0)]))
        self.assertEqual(len(frames), 1)
        self.assertAlmostEqual(frames[0][0].x, 2.0)
        self.assertEqual(parser.frames_bad, 1)


class TcpSourceTests(unittest.TestCase):
    def test_receives_raw_ld2450_frames_over_tcp(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        server.settimeout(2.0)
        radar = dict(RADAR, tcp_port=server.getsockname()[1])
        source = None
        client = None
        try:
            source = RadarTcpSource(radar)
            client, _address = server.accept()
            client.sendall(encode_ld2450([(-0.75, 1.8, 0.2)])[:9])
            time.sleep(0.02)
            client.sendall(encode_ld2450([(-0.75, 1.8, 0.2)])[9:])

            frames = []
            deadline = time.monotonic() + 2.0
            while not frames and time.monotonic() < deadline:
                frames = source.read(time.monotonic())
                time.sleep(0.01)

            self.assertEqual(len(frames), 1)
            self.assertAlmostEqual(frames[0][0].x, -0.75)
            self.assertAlmostEqual(frames[0][0].y, 1.8)
        finally:
            if source is not None:
                source.close()
            if client is not None:
                client.close()
            server.close()

    def test_build_hub_uses_configured_tcp_source(self):
        with patch("roomsense.sources.RadarTcpSource", return_value=SimpleNamespace(
                read=lambda _now: [], close=lambda: None)) as tcp_source:
            hub = build_hub(config())
        tcp_source.assert_called_once_with(config()["radars"][0])
        self.assertEqual(len(hub.radar_sources), 1)


class RoomCoordinatesAndTrackingTests(unittest.TestCase):
    def test_to_room_and_back_for_orientation_and_flip(self):
        radar = config()["radars"][0]
        room_x, room_y = to_room(radar, RadarTarget(1.0, 2.0, 0.0))
        self.assertAlmostEqual(room_x, 3.5)
        self.assertAlmostEqual(room_y, 2.0)
        local_x, local_y = to_radar(radar, room_x, room_y)
        self.assertAlmostEqual(local_x, 1.0)
        self.assertAlmostEqual(local_y, 2.0)
        flipped = dict(radar, flip_x=True)
        self.assertAlmostEqual(to_room(flipped, RadarTarget(1.0, 2.0, 0.0))[0], 1.5)

    def test_filters_reflections_and_applies_active_zone(self):
        cfg = config(ignore_areas=[{"x": 3.0, "y": 1.5, "w": 1.0, "h": 1.0}])
        radar = cfg["radars"][0]
        kept = filter_detections(cfg, radar, [
            RadarTarget(0, 2, 0),
            RadarTarget(0, 7, 0),
            RadarTarget(0, -1, 0),
            RadarTarget(0.8, 2, 0),
        ])
        self.assertEqual([(point.x, point.y) for point in kept], [(2.5, 2.0)])

        active_zone = {
            "enabled": True, "radar_id": "radar1",
            "min_x": -0.5, "max_x": 0.5, "min_y": 1.0, "max_y": 3.0,
        }
        tracks = [SimpleNamespace(x=2.5, y=2.0), SimpleNamespace(x=4.0, y=2.0)]
        self.assertEqual(filter_active_tracks(tracks, active_zone, radar), [tracks[0]])

    def test_hub_tracks_room_coordinate_detections(self):
        cfg = config()

        class Frames:
            def __init__(self):
                self.frames = [[RadarTarget(0.0, 2.0, 0.2)]] * 8

            def read(self, _now):
                return [self.frames.pop(0)] if self.frames else []

            def close(self):
                pass

        hub = Hub(cfg, [(cfg["radars"][0], Frames())])
        states = [hub.tick(step * 0.1) for step in range(8)]
        self.assertEqual(states[-1]["count"], 1)
        self.assertAlmostEqual(states[-1]["tracks"][0]["x"], 2.5)
        self.assertAlmostEqual(states[-1]["tracks"][0]["y"], 2.0)
        self.assertNotIn("wifi", states[-1])
        self.assertNotIn("vitals", states[-1])

    def test_fusion_reports_radar_room_and_zone_events(self):
        cfg = config()
        fusion = Fusion(cfg)
        track = SimpleNamespace(
            slot=0, x=3.0, y=2.0, speed=0.5, confidence=lambda _now: 1.0,
            trail=[(3.0, 2.0)],
        )
        occupied = fusion.update([track], 2.0)
        self.assertTrue(occupied["occupied"])
        self.assertEqual(occupied["zones"], {"left": 0, "right": 1})
        self.assertIn(("room_occupied", "", -1), occupied["events"])
        self.assertIn(("zone_enter", "right", 0), occupied["events"])
        empty = fusion.update([], 3.1)
        self.assertFalse(empty["occupied"])
        self.assertIn(("room_empty", "", -1), empty["events"])


class ConfigTests(unittest.TestCase):
    def test_tcp_defaults_and_validation(self):
        radar = load_config(data={"radars": [{}]})["radars"][0]
        self.assertEqual(radar["transport"], "tcp")
        self.assertEqual((radar["tcp_host"], radar["tcp_port"]), ("192.168.4.1", 9001))
        for invalid in (
            {"transport": "serial"},
            {"transport": "udp"},
            {"tcp_host": ""},
            {"tcp_port": 0},
            {"tcp_port": 65536},
            {"tcp_port": True},
        ):
            with self.assertRaises(ValueError):
                load_config(data={"radars": [invalid]})
        with self.assertRaisesRegex(ValueError, "at least one"):
            load_config(data={"radars": []})

    def test_shipped_config_is_tcp_radar_only(self):
        path = os.path.join(os.path.dirname(__file__), "..", "config.json")
        cfg = load_config(path)
        self.assertEqual(len(cfg["radars"]), 1)
        self.assertEqual(cfg["radars"][0]["transport"], "tcp")
        self.assertTrue(cfg["web"]["enabled"])


class CalibrationTests(unittest.TestCase):
    def test_solves_and_validates_rectangle(self):
        result = solve_rectangle(
            [(-1, 1), (-1, 3), (1, 1), (1, 3)],
            minimum_samples=4,
            boundary_percentile=0,
        )
        self.assertEqual((result.min_x, result.max_x, result.min_y, result.max_y),
                         (-1.0, 1.0, 1.0, 3.0))
        validate_result(result, config()["radars"][0], config()["room"])

    def test_save_active_zone_preserves_other_config(self):
        original = {
            "room": {"width": 5.0, "depth": 4.0},
            "radars": [dict(RADAR)],
            "custom_setting": "keep",
        }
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

    def test_calibration_uses_tcp_source_without_serial(self):
        cfg = config()

        class ReadySource:
            parser = SimpleNamespace(frames_ok=1)
            closed = False

            def read(self, _now):
                return [[RadarTarget(0.0, 1.0, 0.0)]]

            def close(self):
                self.closed = True

        source = ReadySource()
        with patch("roomsense.sources.RadarTcpSource", return_value=source) as tcp_source, \
                patch("builtins.input", return_value="n"):
            from roomsense.calibration import run_calibration
            run_calibration(cfg, "unused-config.json")
        tcp_source.assert_called_once_with(cfg["radars"][0])
        self.assertTrue(source.closed)


class OutputsTests(unittest.TestCase):
    def test_websocket_and_dashboard_are_radar_only(self):
        from websockets.sync.client import connect
        from roomsense.web import WebOutput

        cfg = config(web={
            "enabled": True, "host": "127.0.0.1", "http_port": 8191, "ws_port": 8192,
        })
        web = WebOutput(cfg)
        try:
            with connect("ws://127.0.0.1:8192") as websocket:
                hello = json.loads(websocket.recv(timeout=3))
                self.assertEqual(hello["type"], "hello")
                self.assertNotIn("simulated", hello)
                self.assertNotIn("vitals", hello)
                self.assertEqual(hello["radars"][0]["id"], "radar1")
                web.send(sample_state())
                state = json.loads(websocket.recv(timeout=3))
                self.assertEqual(state["type"], "state")
                self.assertEqual(state["tracks"][0]["x"], 3.0)
                self.assertNotIn("wifi", state)
                self.assertNotIn("vitals", state)
        finally:
            web.close()

    def test_osc_sends_tracks_without_other_sensor_fields(self):
        from pythonosc.dispatcher import Dispatcher
        from pythonosc.osc_server import BlockingOSCUDPServer
        from roomsense.outputs import OscOutput, status_line

        received = {}
        dispatcher = Dispatcher()
        dispatcher.set_default_handler(
            lambda address, *values: received.__setitem__(address, values)
        )
        server = BlockingOSCUDPServer(("127.0.0.1", 9132), dispatcher)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        output = OscOutput("127.0.0.1", 9132, max_tracks=2)
        try:
            output.send(sample_state())
            time.sleep(0.2)
        finally:
            server.shutdown()
            server.server_close()
            output.client._sock.close()

        self.assertEqual(received["/room/count"], (1,))
        self.assertEqual(received["/track/0/active"], (1,))
        self.assertAlmostEqual(received["/track/0/position"][0], 3.0)
        self.assertEqual(received["/track/1/active"], (0,))
        self.assertIn("/event/zone_enter", received)
        self.assertNotIn("/room/wifi_occupied", received)
        self.assertIn("people=1", status_line(sample_state()))


if __name__ == "__main__":
    unittest.main()
