"""Sensor adapters: bring radar and Wi-Fi data into the hub.

Every source has read(now), which returns whatever arrived since the last call.
"""

import socket
import threading

from .protocols import (LD2450_BAUD, MR60_BAUD, Ld2450Parser, Mr60Parser,
                        parse_csi_packet)

LD2450_BRIDGE_BAUD = 115200


class RadarSerialSource:
    """A radar on a serial port (USB-to-serial adapter or ESP32 bridge).

    With the defaults it reads an LD2450 position radar. VitalsSerialSource
    reuses it for the MR60BHA2 breathing and heart-rate radar.
    """

    PARSER = Ld2450Parser
    BAUD = LD2450_BAUD

    def __init__(self, radar):
        import serial                      # imported here so --simulate needs no pyserial
        self.radar = radar
        self.parser = self.PARSER()
        self.port = serial.Serial(radar["port"], radar.get("baud", self.BAUD), timeout=0.1)
        self.lock = threading.Lock()
        self.pending = []
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.running:
            try:
                data = self.port.read(256)
            except Exception as error:     # cable pulled, port closed
                if self.running:
                    print(f"[{self.radar['id']}] serial error: {error}")
                break
            if data:
                frames = self.parser.feed(data)
                if frames:
                    with self.lock:
                        self.pending.extend(frames)

    def read(self, now):
        with self.lock:
            frames, self.pending = self.pending, []
        return frames

    def close(self):
        self.running = False
        try:
            self.port.close()
        except Exception:
            pass


class VitalsSerialSource(RadarSerialSource):
    """An MR60BHA2 vital-signs radar on a serial port. read() returns readings."""

    PARSER = Mr60Parser
    BAUD = MR60_BAUD


class RadarTcpSource:
    """Reconnect to a TCP bridge and parse its raw LD2450 byte stream."""

    def __init__(self, radar):
        self.radar = radar
        self.parser = Ld2450Parser()
        self.lock = threading.Lock()
        self.pending = []
        self.stop_event = threading.Event()
        self.connection = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        last_error = None
        while not self.stop_event.is_set():
            connection = None
            try:
                connection = socket.create_connection(
                    (self.radar["tcp_host"], self.radar["tcp_port"]), timeout=2
                )
                connection.settimeout(0.5)
                self.connection = connection
                self.parser = Ld2450Parser()
                last_error = None
                print(f"[{self.radar['id']}] connected to TCP radar "
                      f"{self.radar['tcp_host']}:{self.radar['tcp_port']}")
                while not self.stop_event.is_set():
                    try:
                        data = connection.recv(4096)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    frames = self.parser.feed(data)
                    if frames:
                        with self.lock:
                            self.pending.extend(frames)
            except OSError as error:
                if not self.stop_event.is_set() and str(error) != last_error:
                    print(f"[{self.radar['id']}] TCP radar connection failed: {error}")
                    last_error = str(error)
            finally:
                self.connection = None
                if connection is not None:
                    connection.close()
            if not self.stop_event.is_set():
                self.stop_event.wait(1.0)

    def read(self, now):
        with self.lock:
            frames, self.pending = self.pending, []
        return frames

    def close(self):
        self.stop_event.set()
        connection = self.connection
        if connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            connection.close()
        self.thread.join(timeout=1.0)


def _sniff(port_name, baud, parser, seconds):
    """Listen on a port briefly and report whether valid frames arrive."""
    import serial
    import time
    try:
        with serial.Serial(port_name, baud, timeout=0.1) as port:
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                parser.feed(port.read(256))
                if parser.frames_ok >= 2:
                    return True
    except Exception:
        return False
    return False


def detect_sensors(port_names=None, progress=None):
    """Find which serial ports have a known sensor attached.

    Returns {"ld2450": [ports], "mr60bha2": [ports], "unknown": [ports]}.
    Only listens; it never writes to a port.
    """
    if port_names is None:
        port_names = [device for device, _ in list_serial_ports()]
    found = {"ld2450": [], "mr60bha2": [], "unknown": []}
    for name in port_names:
        if progress:
            progress(f"checking {name} ...")
        if (_sniff(name, LD2450_BAUD, Ld2450Parser(), 0.8)
                or _sniff(name, LD2450_BRIDGE_BAUD, Ld2450Parser(), 0.8)):
            found["ld2450"].append(name)
        elif _sniff(name, MR60_BAUD, Mr60Parser(), 2.5):
            found["mr60bha2"].append(name)
        else:
            found["unknown"].append(name)
    return found


class CsiUdpSource:
    """Listens for CSI packets sent by the ESP32 nodes."""

    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.2)
        self.lock = threading.Lock()
        self.pending = []
        self.packets = 0
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.running:
            try:
                data, _address = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            frame = parse_csi_packet(data)
            if frame is not None:
                with self.lock:
                    self.pending.append(frame)
                    self.packets += 1

    def read(self, now):
        with self.lock:
            frames, self.pending = self.pending, []
        return frames

    def close(self):
        self.running = False
        self.sock.close()


def list_serial_ports():
    from serial.tools import list_ports
    return [(p.device, p.description) for p in list_ports.comports()]
