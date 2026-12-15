"""HLK-LD2450 serial byte format and decoded radar targets."""

import struct
from dataclasses import dataclass

LD2450_HEADER = b"\xAA\xFF\x03\x00"
LD2450_FOOTER = b"\x55\xCC"
LD2450_FRAME_LEN = 30


@dataclass
class RadarTarget:
    x: float       # metres, sideways from the radar
    y: float       # metres, straight out from the radar
    speed: float   # metres per second, toward or away from the radar


def _decode_sm(raw):
    value = raw & 0x7FFF
    return value if raw & 0x8000 else -value


def _encode_sm(value):
    value = int(round(value))
    magnitude = min(abs(value), 0x7FFF)
    return magnitude | 0x8000 if value >= 0 else magnitude


class Ld2450Parser:
    """Parse complete LD2450 frames from a byte stream of any chunk size."""

    def __init__(self):
        self.buffer = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while True:
            start = self.buffer.find(LD2450_HEADER)
            if start < 0:
                del self.buffer[:-3]
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < LD2450_FRAME_LEN:
                break
            frame = bytes(self.buffer[:LD2450_FRAME_LEN])
            if frame[-2:] != LD2450_FOOTER:
                self.frames_bad += 1
                del self.buffer[:1]
                continue
            del self.buffer[:LD2450_FRAME_LEN]
            self.frames_ok += 1
            frames.append(self._targets(frame))
        return frames

    @staticmethod
    def _targets(frame):
        targets = []
        for slot in range(3):
            chunk = frame[4 + slot * 8: 12 + slot * 8]
            if not any(chunk):
                continue
            x, y, speed, _resolution = struct.unpack("<HHHH", chunk)
            targets.append(RadarTarget(_decode_sm(x) / 1000.0,
                                       _decode_sm(y) / 1000.0,
                                       _decode_sm(speed) / 100.0))
        return targets


def encode_ld2450(targets):
    """Build a raw LD2450 frame for parser and tracking tests."""
    body = b""
    for x, y, speed in list(targets)[:3]:
        body += struct.pack("<HHHH", _encode_sm(x * 1000), _encode_sm(y * 1000),
                            _encode_sm(speed * 100), 360)
    body += b"\x00" * (24 - len(body))
    return LD2450_HEADER + body + LD2450_FOOTER
