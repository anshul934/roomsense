"""TCP input from the ESP32 bridge for HLK-LD2450 radar frames."""

import socket
import threading
import time

from .protocols import Ld2450Parser

FRAME_INTERVAL = 0.1     # the LD2450 sends about 10 frames a second


class RadarTcpSource:
    """Reconnect to a TCP bridge and parse its raw LD2450 byte stream."""

    def __init__(self, radar):
        self.radar = radar
        self.parser = Ld2450Parser()
        self.lock = threading.Lock()
        self.pending = []
        self.stop_event = threading.Event()
        self.connection = None
        self.last_stamp = 0.0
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
                        stamped = self._stamp(frames, time.monotonic())
                        with self.lock:
                            self.pending.extend(stamped)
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

    def _stamp(self, frames, arrival):
        """The newest frame in a chunk gets the arrival time; earlier ones in the
        same chunk are spaced one frame interval apart before it."""
        count, stamped = len(frames), []
        for index, targets in enumerate(frames):
            stamp = arrival - (count - 1 - index) * FRAME_INTERVAL
            stamp = max(stamp, self.last_stamp + 0.001)      # never go backwards
            self.last_stamp = stamp
            stamped.append((stamp, targets))
        return stamped


    def read_stamped(self, now):
        """Every frame since the last call, oldest first, as (time, targets)."""
        with self.lock:
            frames, self.pending = self.pending, []
        return frames

    def read(self, now):
        """Same frames without the times (kept for calibration and the tests)."""
        return [targets for _stamp, targets in self.read_stamped(now)]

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
