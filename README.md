# RoomSense LD2450 tracker

RoomSense reads raw HLK-LD2450 radar frames forwarded by an ESP32 over TCP,
converts radar-local positions into room coordinates, tracks people, and
publishes the results to the built-in dashboard, React clients, and OSC.

The ESP32's Wi-Fi access point is only the network link for TCP. RoomSense
does not use Wi-Fi signal measurements or CSI to detect people. No USB serial
connection to the PC is used at runtime.

## Data path

1. The LD2450 sends its 256000-baud UART stream to ESP32 UART2 (GPIO 16/17).
2. The ESP32 forwards the unchanged bytes from its TCP server on port 9001.
3. RoomSense connects to the ESP32, parses LD2450 frames, filters invalid
   detections, converts coordinates to the room frame, and tracks targets.

The TCP source retries after a disconnect. Its connect and reconnect messages
are printed in the RoomSense console; the ESP32 does not need USB serial
diagnostics.

## Run

Use Python 3.9 or newer:

```powershell
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

Set the ESP32 access-point credentials in its local
`include/roomsense_secrets.h`, build/upload the PlatformIO project, then
connect the PC to that access point. Configure the radar in `config.json` with
the ESP32 address and TCP port, then run:

```powershell
python -m roomsense
```

By default the dashboard is at **http://localhost:8080** and the WebSocket
feed is at **ws://localhost:8765**. Set `web.host` to `0.0.0.0` to view the
dashboard from another device on the network; the feed has no authentication,
so use it only on a trusted network.

## Room and radar configuration

All distances are in metres. The room origin is `(0, 0)`, with `x` along its
width and `y` along its depth. The example `config.json` is configured for the
ESP32 access point at `192.168.4.1:9001`.

Each `radars[]` entry has:

| Setting | Meaning |
|---|---|
| `id` | Stable radar identifier |
| `transport` | Must be `"tcp"` |
| `tcp_host`, `tcp_port` | ESP32 TCP server (defaults `192.168.4.1`, `9001`) |
| `x`, `y` | Radar mounting position in the room |
| `facing_deg` | Direction it points, anticlockwise from the room x axis; 90 points along the depth |
| `flip_x` | Set `true` if the radar's sideways direction appears mirrored |
| `max_range`, `fov_deg` | Detection limits used to reject out-of-room reflections |

`zones[]` defines named room rectangles. `ignore_areas[]` defines rectangles
where known radar reflections (for example, from a fan) are discarded.
Tracking confirmation, smoothing, maximum range, and track count are
controlled by `tracking` settings in `config.json`.

RoomSense converts each valid radar-local target into room coordinates using
the radar's configured mounting position, direction, and `flip_x`. Those
room-coordinate detections are then tracked and included in dashboard,
WebSocket, and OSC output.

## Calibration

The LD2450 active-area wizard uses the configured TCP connection:

```powershell
python -m roomsense --calibrate
```

With multiple radars, select one with `--radar radar1`. Confirm the radar's
mounting position and orientation, walk the area to collect samples, inspect
the text preview, then enter `s` to save. The wizard keeps its changes in
`config.json` and backs up the previous file as `config.json.bak`.

Calibration stores a rectangle in radar-local coordinates. During operation,
RoomSense converts detections to room coordinates for tracking and uses the
inverse transform to filter published tracks against that rectangle. At least
50 valid samples are required by default; the configured percentile trims
isolated edge samples.

For a floor projection whose outline is trapezoidal, RoomSense can also fit a
four-corner projector mapping:

```powershell
python -m roomsense --calibrate-projection
```

This enables optional normalized `px`/`py` track coordinates in WebSocket
state messages. Consumers should use them instead of `nx`/`ny` when rendering
onto that projection. They are omitted when `projection.enabled` is false.

## State and outputs

The WebSocket `hello` message contains the room, zones, and configured radar
positions. `state` messages contain:

| Field | Meaning |
|---|---|
| `occupied` | At least one confirmed radar track is present |
| `count` | Number of confirmed people |
| `movement` | Normalized movement derived from tracked radar speeds |
| `tracks[]` | `slot`, room-coordinate `x`/`y`, normalized room `nx`/`ny`, optional projected `px`/`py`, speed, confidence, zone, and trail |
| `zones` | Number of tracked people in each configured zone |
| `events[]` | Room occupied/empty and zone enter/leave events |

### React

Copy the files in `react/` into a React app:

```jsx
import { RoomSenseDashboard } from "./RoomSenseDashboard.jsx";

<RoomSenseDashboard url="ws://localhost:8765" />
```

`useRoomSense` provides the same live state and connection status for a
custom view.

### OSC

OSC messages are sent to `osc.host:osc.port` (default `127.0.0.1:9000`).
Addresses cover room occupancy/count/movement, per-track positions and
normalized positions, per-zone counts, and room/zone events. Use `--no-osc`
to disable OSC output.

## Hardware

Connect the LD2450's TX/RX/GND/5V pins to the ESP32 UART2 pins configured in
`test_esp/src/main.cpp` (GPIO 16/17). The UART runs at 256000 baud; use
appropriate 5 V power for the radar and 3.3 V-compatible data connections.

The ESP32 starts a Wi-Fi access point and a TCP server. The PC must join that
network for RoomSense to reach the radar. During normal operation the ESP32's
USB connection supplies power only; radar data and connection diagnostics
travel over the network.

## Tests

```powershell
python -m unittest discover -s tests -t . -v
```

Tests cover LD2450 frame parsing, TCP stream handling, room-coordinate
conversion, tracking, calibration, WebSocket output, and OSC output. Real
radar placement and room calibration still need to be verified on hardware.
