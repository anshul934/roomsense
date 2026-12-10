"""Wire formats: the LD2450 radar's serial frames and the ESP32 CSI UDP packets.

Each format has a parser (used on real data) and an encoder (used by the
simulator and the tests, so simulated data goes through the real parsers).
"""

import struct
from dataclasses import dataclass

import numpy as np

# ----------------------------------------------------------- LD2450 radar
# 30-byte frame at 256000 baud, about 10 per second:
#   AA FF 03 00 | 3 x [x, y, speed, resolution] (each u16, little-endian) | 55 CC
# x and y are millimetres, speed is cm/s. Values are sign-magnitude:
# top bit set = positive, top bit clear = negative. An unused slot is all zeros.

LD2450_HEADER = b"\xAA\xFF\x03\x00"
LD2450_FOOTER = b"\x55\xCC"
LD2450_FRAME_LEN = 30
LD2450_BAUD = 256000

RADAR_CSV_HEADER = (
    "uptime_ms,t1_present,t1_x_mm,t1_y_mm,t1_speed_cm_s,t1_resolution,"
    "t2_present,t2_x_mm,t2_y_mm,t2_speed_cm_s,t2_resolution,"
    "t3_present,t3_x_mm,t3_y_mm,t3_speed_cm_s,t3_resolution"
)
RADAR_CSV_BAUD = 115200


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
    """Feed it raw serial bytes in any chunk size; it returns complete frames."""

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
                del self.buffer[:-3]          # keep a possible partial header
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < LD2450_FRAME_LEN:
                break
            frame = bytes(self.buffer[:LD2450_FRAME_LEN])
            if frame[-2:] != LD2450_FOOTER:
                self.frames_bad += 1
                del self.buffer[:1]           # false header; search again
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


class RadarCsvParser:
    """Parse CSV rows emitted by the RoomSense ESP32 radar bridge."""

    def __init__(self):
        self.buffer = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while True:
            end = self.buffer.find(b"\n")
            if end < 0:
                if len(self.buffer) > 512:
                    self.buffer.clear()
                    self.frames_bad += 1
                break
            line = bytes(self.buffer[:end]).strip()
            del self.buffer[:end + 1]
            if not line:
                continue
            if line.decode("ascii", errors="replace") == RADAR_CSV_HEADER:
                continue
            try:
                values = [int(value) for value in line.decode("ascii").split(",")]
                if len(values) != 16:
                    raise ValueError("unexpected CSV column count")
                targets = []
                for offset in (1, 6, 11):
                    present, x_mm, y_mm, speed_cm_s, _resolution = values[offset:offset + 5]
                    if present not in (0, 1):
                        raise ValueError("invalid target presence flag")
                    if present:
                        targets.append(RadarTarget(x_mm / 1000.0, y_mm / 1000.0,
                                                   speed_cm_s / 100.0))
            except (UnicodeDecodeError, ValueError):
                self.frames_bad += 1
                continue
            self.frames_ok += 1
            frames.append(targets)
        return frames


def encode_ld2450(targets):
    """Build one radar frame from up to three (x_m, y_m, speed_ms) tuples."""
    body = b""
    for x, y, speed in list(targets)[:3]:
        body += struct.pack("<HHHH", _encode_sm(x * 1000), _encode_sm(y * 1000),
                            _encode_sm(speed * 100), 360)
    body += b"\x00" * (24 - len(body))
    return LD2450_HEADER + body + LD2450_FOOTER


# -------------------------------------------------- ESP32 CSI UDP packets
# The RuView esp32-csi-node firmware sends one UDP packet per CSI reading:
#   [0..3]   magic 0xC5110001 (little-endian)
#   [4]      node id          [5]      antennas
#   [6..7]   subcarriers      [8..11]  frequency in MHz
#   [12..15] sequence number  [16]     RSSI   [17] noise floor
#   [18..19] flags            [20..]   I/Q pairs, one signed byte each
# Other packet types from the firmware use other magic numbers and are ignored.

CSI_MAGIC = 0xC5110001
CSI_HEADER_LEN = 20
CSI_DEFAULT_PORT = 5005


@dataclass
class CsiFrame:
    node_id: int
    subcarriers: int
    freq_mhz: int
    sequence: int
    rssi: int
    amplitude: np.ndarray    # signal strength per subcarrier


def parse_csi_packet(data):
    """Return a CsiFrame, or None if the packet is not a CSI data packet."""
    if len(data) < CSI_HEADER_LEN + 2:
        return None
    magic, node_id, _antennas, subcarriers, freq, sequence, rssi, _noise = \
        struct.unpack_from("<IBBHIIbb", data, 0)
    if magic != CSI_MAGIC:
        return None
    iq = np.frombuffer(data, dtype=np.int8, offset=CSI_HEADER_LEN)
    iq = iq[: len(iq) // 2 * 2].astype(np.float32)
    amplitude = np.hypot(iq[0::2], iq[1::2])
    return CsiFrame(node_id, subcarriers, freq, sequence, rssi, amplitude)


def encode_csi_packet(node_id, sequence, iq, freq_mhz=2437, rssi=-50, noise=-92):
    """Build a CSI packet from a signed-byte I/Q array."""
    iq = np.asarray(iq, dtype=np.int8)
    header = struct.pack("<IBBHIIbbH", CSI_MAGIC, node_id, 1, len(iq) // 2,
                         freq_mhz, sequence, rssi, noise, 0)
    return header + iq.tobytes()


# ------------------------------------------- MR60BHA2 vital-signs radar
# Seeed 60 GHz breathing and heartbeat module, 115200 baud. Frame layout:
#   [0]     0x01 (start)
#   [1..2]  frame id          (big-endian)
#   [3..4]  payload length    (big-endian)
#   [5..6]  frame type        (big-endian)
#   [7]     header checksum = NOT(XOR of bytes 0..6)
#   [8..]   payload
#   [last]  payload checksum = NOT(XOR of payload bytes)
# Types used here: 0x0A14 breathing rate, 0x0A15 heart rate (float32,
# little-endian), 0x0A16 distance (u32 flag + float32), 0x0F09 presence (u8).

MR60_BAUD = 115200
MR60_SOF = 0x01
MR60_BREATHING = 0x0A14
MR60_HEART = 0x0A15
MR60_DISTANCE = 0x0A16
MR60_PRESENCE = 0x0F09
MR60_MAX_PAYLOAD = 64


def _mr60_checksum(data):
    value = 0
    for byte in data:
        value ^= byte
    return (~value) & 0xFF


class Mr60Parser:
    """Feed raw serial bytes; returns a list of (kind, value) readings.

    kind is "breathing" or "heart" (per minute), "distance" (the module's
    own unit, taken here as centimetres) or "presence" (True / False).
    """

    def __init__(self):
        self.buffer = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0

    def feed(self, data):
        self.buffer.extend(data)
        readings = []
        while True:
            start = self.buffer.find(bytes([MR60_SOF]))
            if start < 0:
                self.buffer.clear()
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 8:
                break
            header = self.buffer[:8]
            length = (header[3] << 8) | header[4]
            if _mr60_checksum(header[:7]) != header[7] or length > MR60_MAX_PAYLOAD:
                self.frames_bad += 1
                del self.buffer[:1]               # not a real frame start
                continue
            if len(self.buffer) < 8 + length + 1:
                break
            payload = bytes(self.buffer[8:8 + length])
            if _mr60_checksum(payload) != self.buffer[8 + length]:
                self.frames_bad += 1
                del self.buffer[:1]
                continue
            del self.buffer[:8 + length + 1]
            self.frames_ok += 1
            reading = self._decode((header[5] << 8) | header[6], payload)
            if reading is not None:
                readings.append(reading)
        return readings

    @staticmethod
    def _decode(kind, payload):
        if kind == MR60_BREATHING and len(payload) >= 4:
            value = struct.unpack_from("<f", payload)[0]
            return ("breathing", value) if 0.0 <= value <= 60.0 else None
        if kind == MR60_HEART and len(payload) >= 4:
            value = struct.unpack_from("<f", payload)[0]
            return ("heart", value) if 0.0 <= value <= 250.0 else None
        if kind == MR60_DISTANCE and len(payload) >= 8:
            flag, value = struct.unpack_from("<If", payload)
            return ("distance", value) if flag else None
        if kind == MR60_PRESENCE and len(payload) >= 1:
            return ("presence", payload[0] != 0)
        return None


def encode_mr60(kind, value, frame_id=0):
    """Build one vital-signs frame. Used by the simulator and the tests."""
    if kind == "breathing":
        frame_type, payload = MR60_BREATHING, struct.pack("<f", value)
    elif kind == "heart":
        frame_type, payload = MR60_HEART, struct.pack("<f", value)
    elif kind == "distance":
        frame_type, payload = MR60_DISTANCE, struct.pack("<If", 1, value)
    elif kind == "presence":
        frame_type, payload = MR60_PRESENCE, bytes([1 if value else 0])
    else:
        raise ValueError(kind)
    header = struct.pack(">BHHH", MR60_SOF, frame_id & 0xFFFF, len(payload), frame_type)
    return header + bytes([_mr60_checksum(header)]) + payload + bytes([_mr60_checksum(payload)])
