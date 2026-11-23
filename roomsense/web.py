"""Web output: a WebSocket feed for browsers and React apps, plus a built-in dashboard.

The feed is JSON. On connecting, a client first gets one "hello" message with
the room layout, then a "state" message about 20 times a second.
"""

import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import __version__

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")


def state_message(state):
    message = dict(state, type="state")
    message["events"] = [{"kind": kind, "zone": zone, "slot": slot}
                         for kind, zone, slot in state["events"]]
    message["tracks"] = [dict(track, trail=[[round(x, 2), round(y, 2)] for x, y in track["trail"]])
                         for track in state["tracks"]]
    return message


def hello_message(config, simulated):
    return {"type": "hello", "version": __version__, "simulated": simulated,
            "room": config["room"], "zones": config["zones"],
            "ignore_areas": config["ignore_areas"],
            "radars": [{k: radar[k] for k in ("id", "x", "y", "facing_deg", "fov_deg")}
                       for radar in config["radars"]],
            "vitals": [sensor["id"] for sensor in config["vitals"]],
            "max_tracks": config["tracking"]["max_tracks"]}


class WebOutput:
    def __init__(self, config, simulated):
        from websockets.sync.server import serve
        web = config["web"]
        self.hello = json.dumps(hello_message(config, simulated))
        self.clients = set()
        self.lock = threading.Lock()
        self.latest = None
        self.wake = threading.Event()
        self.running = True

        # Any web page may connect: the feed is read-only room data, and the
        # default address (127.0.0.1) is reachable from this computer only.
        self.ws_server = serve(self._client, web["host"], web["ws_port"])
        threading.Thread(target=self.ws_server.serve_forever, daemon=True).start()
        threading.Thread(target=self._broadcast, daemon=True).start()

        page = self._load_page(web["ws_port"])

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.split("?")[0] in ("/", "/index.html", "/dashboard.html"):
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(page)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(page)
                else:
                    self.send_error(404)

            def log_message(self, *args):       # keep the terminal quiet
                pass

        self.http_server = ThreadingHTTPServer((web["host"], web["http_port"]), Handler)
        threading.Thread(target=self.http_server.serve_forever, daemon=True).start()
        shown = "localhost" if web["host"] in ("127.0.0.1", "0.0.0.0") else web["host"]
        self.dashboard_url = f"http://{shown}:{web['http_port']}"
        self.feed_url = f"ws://{shown}:{web['ws_port']}"

    @staticmethod
    def _load_page(ws_port):
        with open(os.path.join(STATIC_DIR, "dashboard.html"), "r", encoding="utf-8") as handle:
            return handle.read().replace("__WS_PORT__", str(ws_port)).encode("utf-8")

    def _client(self, websocket):
        try:
            websocket.send(self.hello)
            with self.lock:
                self.clients.add(websocket)
            for _message in websocket:          # ignore anything clients send
                pass
        except Exception:
            pass
        finally:
            with self.lock:
                self.clients.discard(websocket)

    def _broadcast(self):
        # Runs apart from the sensing loop, so a slow browser cannot stall it.
        while self.running:
            self.wake.wait(0.5)
            self.wake.clear()
            text, self.latest = self.latest, None
            if text is None:
                continue
            with self.lock:
                clients = list(self.clients)
            for websocket in clients:
                try:
                    websocket.send(text)
                except Exception:
                    with self.lock:
                        self.clients.discard(websocket)

    def send(self, state):
        self.latest = json.dumps(state_message(state))
        self.wake.set()

    def close(self):
        self.running = False
        self.wake.set()
        self.ws_server.shutdown()
        self.http_server.shutdown()
        self.http_server.server_close()
