"""TCP input from the ESP32 bridge for HLK-LD2450 radar frames."""

import socket
import threading

from .protocols import Ld2450Parser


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
