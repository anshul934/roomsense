# RoomSense hub

Software for a room that reacts to the people in it. Plug in the sensors,
start the hub, and it sends the room's state to a web dashboard, to your own
React or JavaScript app, and to Unreal Engine, TouchDesigner or a lighting
desk.

## Status: read this first

| Part | Status |
|---|---|
| Hub, dashboard, React component, WebSocket and OSC output | Tested with simulated data, including in a real browser |
| Position radar reading (HLK-LD2450) | Tested against the published byte format. **Not yet run on a real radar.** |
| Active-area calibration | Tested with synthetic samples. **Not yet run with real radar data.** |
| Vital-signs radar reading (Seeed MR60BHA2) | Written from two open-source implementations of its format. **Not yet run on a real sensor.** |
| ESP32 Wi-Fi node reading (RuView `esp32-csi-node` firmware) | Tested against the layout in the firmware source. **Not yet run on real nodes.** |
| Sensor auto-detection | Tested on virtual serial ports on Linux. **Not yet run on Windows COM ports.** |
| Wi-Fi "occupied" thresholds | Tuned on simulated signals only. **Expect to retune on real hardware.** |

The simulator invents people and produces the same raw bytes real sensors
send. It shows the software works. It says nothing about how real sensors
behave in your room.

## What it senses

| What | Sensor | Limits |
|---|---|---|
| Where people are | HLK-LD2450 radar | Up to 3 people per radar, about 6 m, 120 degree view |
| Room occupied, movement level | ESP32-S3 Wi-Fi nodes | Whole-room, no positions |
| Breathing and heart rate | Seeed MR60BHA2 radar | **One still person, 0.4 to 1.5 m in front of the sensor.** About a minute to settle |
| Zone and room events | Worked out by the hub | Based on the radar positions |

It does not track body pose, count a crowd, or measure the breathing or
heart rate of people walking around a room.

**Breathing and heart rate are not medical measurements.** Do not use them
for health decisions. Showing someone's heart rate is also personal data:
tell visitors and get their agreement.

## Install (Windows PowerShell)

Needs Python 3.9 or newer.

```
cd $HOME\Desktop\roomsense
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

## Try it now, without hardware

```
python -m roomsense --simulate
```

Then open **http://localhost:8080** in a browser. The dashboard carries a
"SIMULATED DATA" banner. The room stays empty for about 13 seconds while the
Wi-Fi side calibrates, then people walk in and the breathing and heart-rate
panel fills. Press Ctrl+C in the terminal to stop.

The room map mirrors track positions left-to-right by default. Use the
**Mirroring** toggle to change the displayed orientation; it does not change
sensor coordinates or OSC/WebSocket data. Track positions are lightly smoothed
to reduce small jumps.

## Plug and play

```
python -m roomsense
```

With real sensors, that one command:

1. Listens on every serial port and works out which sensor is on which. It
   only listens; it never writes to a port.
2. Assigns the ports to the sensors in `config.json` that say `"port": "auto"`.
3. Adds a vital-signs radar by itself if one is plugged in.
4. Listens for ESP32 Wi-Fi nodes on the network.
5. Starts the dashboard, the WebSocket feed and OSC.

To see what is plugged in without starting the hub:

```
python -m roomsense --detect
```

Position radars still need their place in the room written in `config.json`
(see "Describe your room"), because the hub cannot know where you mounted them.

## Options

| Option | Meaning |
|---|---|
| `--config FILE` | Room description to use (default `config.json`) |
| `--simulate` | Use simulated sensors |
| `--calibrate` | Run the LD2450 active-area calibration wizard |
| `--radar ID` | Select a radar for `--calibrate` when multiple are configured |
| `--detect` | Show which sensors are plugged in, then exit |
| `--list-ports` | List serial ports, then exit |
| `--view` | Also show a desktop map window (needs `pip install opencv-python`) |
| `--no-web` | Do not start the dashboard and WebSocket feed |
| `--no-osc` | Do not send OSC |

## Use it from your own app

### Any browser or JavaScript

The hub serves a WebSocket feed at `ws://localhost:8765`. Every message is
JSON. On connecting you get one `hello` message with the room layout, then a
`state` message about 20 times a second.

```js
import { connectRoomSense } from "./roomsenseClient.js";

const stop = connectRoomSense("ws://localhost:8765", {
  onHello: (hello) => console.log(hello.room, hello.zones),
  onState: (state) => console.log(state.occupied, state.count, state.tracks),
});
```

It reconnects by itself if the hub restarts.

### React

Copy the three files in the `react` folder into your app.

```jsx
import { RoomSenseDashboard } from "./RoomSenseDashboard.jsx";

<RoomSenseDashboard url="ws://localhost:8765" />
```

Or use the hook and draw your own interface:

```jsx
import { useRoomSense } from "./useRoomSense.js";

function Stage() {
  const { connected, hello, state, events } = useRoomSense("ws://localhost:8765");
  if (!state) return null;
  return <p>{state.occupied ? "Someone is here" : "Empty"}, movement {state.movement}</p>;
}
```

Once the hook is in a component, the data arrives and the component
re-renders by itself. There is nothing to poll.

### What a `state` message holds

| Field | Meaning |
|---|---|
| `occupied` | true or false |
| `count` | People the radars can see |
| `movement` | 0 to 1 |
| `unseen_presence` | true when Wi-Fi senses someone the radar cannot see |
| `tracks[]` | `slot`, `x`, `y` in metres, `nx`, `ny` from 0 to 1, `speed`, `confidence`, `zone`, `trail` |
| `zones` | People per zone, by zone name |
| `vitals[]` | `id`, `present`, `breathing_bpm`, `heart_bpm`, `distance_cm`, `quality` |
| `wifi` | `state` (no_data, calibrating, empty, occupied), `level`, `nodes` |
| `events[]` | `kind` (zone_enter, zone_leave, room_occupied, room_empty), `zone`, `slot` |

`vitals[].quality` is `no_data`, `no_person`, `settling`, `ok` or `stale`.
Show the numbers only when it is `ok`. `distance_cm` is the sensor's own
figure and its unit has not been confirmed on a real sensor.

The `hello` message has `simulated`. Check it, so a demo never passes off
simulated data as real.

### Unreal Engine, TouchDesigner, lighting (OSC)

Sent 20 times a second to `osc.host:osc.port` (default 127.0.0.1:9000).

| Address | Value |
|---|---|
| `/room/simulated` | 1 when the data is simulated |
| `/room/occupied`, `/room/count`, `/room/movement` | Room status |
| `/room/unseen_presence`, `/room/wifi_occupied`, `/room/wifi_level` | Wi-Fi sensing |
| `/track/N/active` | 1 or 0, for each slot N from 0 |
| `/track/N/position` | x, y in metres |
| `/track/N/normalized` | x, y from 0 to 1 across the room |
| `/track/N/speed`, `/track/N/confidence` | Per person |
| `/zone/NAME/count`, `/zone/NAME/occupied` | Per zone |
| `/vitals/ID/present`, `/vitals/ID/valid` | 1 or 0 |
| `/vitals/ID/breathing`, `/vitals/ID/heart` | Per minute; 0 when not valid |
| `/event/zone_enter`, `/event/zone_leave` | Zone name, person slot (sent once) |
| `/event/room_occupied`, `/event/room_empty` | Sent once |

A person keeps the same slot number while tracked. If the radar loses them
for more than a second, they may return in another slot.

## Describe your room: `config.json`

All distances are in metres. The room's corner is (0, 0); `x` runs along the
width and `y` along the depth.

| Setting | Meaning |
|---|---|
| `room.width`, `room.depth` | Size of the room |
| `radars[].port` | `"auto"`, or a fixed port such as `COM5` |
| `radars[].protocol` | `"ld2450"` (default), or `"firmware_csv"` for the ESP32 bridge |
| `radars[].x`, `radars[].y` | Where the radar is mounted |
| `radars[].facing_deg` | Direction it points, anticlockwise from the x axis. 90 points along the depth, 0 along the width |
| `radars[].flip_x` | Set `true` if left and right appear swapped |
| `active_zone` | Optional calibrated rectangle in a referenced radar's local coordinates; when enabled, it fills the room map |
| `calibration.minimum_samples` | Valid radar positions required before solving (default 50) |
| `calibration.boundary_percentile` | Tail percentage trimmed at each rectangle edge (default 2) |
| `vitals[]` | Vital-signs radars: `id` and `port`. Leave empty to add them automatically |
| `auto_detect` | `false` to stop the hub scanning serial ports |
| `wifi.enabled` | `false` to run without Wi-Fi nodes |
| `wifi.listen_port` | UDP port the ESP32 nodes send to (firmware default 5005) |
| `wifi.calibration_seconds` | How long the room must stay empty at start |
| `wifi.occupied_ratio` | Raise it if you get false "occupied" |
| `zones[]` | Named rectangles: `name`, `x`, `y`, `w`, `h` |
| `ignore_areas[]` | Rectangles where radar targets are thrown away, for a fan or a curtain |
| `tracking.confirm_seconds` | How long a target must last before it counts (default 0.5) |
| `tracking.max_tracks` | Number of person slots (default 6) |
| `osc.host`, `osc.port` | Where to send OSC |
| `web.host` | `127.0.0.1` keeps the dashboard and feed on this computer only |
| `web.http_port`, `web.ws_port` | Dashboard and feed ports (8080 and 8765) |

### Showing the dashboard on another device

Set `web.host` to `0.0.0.0`, allow ports 8080 and 8765 in Windows Firewall,
and open `http://<this PC's address>:8080` on the other device. The feed has
no password, so do this only on a network you control.

## Hardware

### Position radar: HLK-LD2450

Connect it with a USB-to-serial adapter that supports 256000 baud and gives 5 V.

| Radar pin | Adapter pin |
|---|---|
| 5V | 5V |
| GND | GND |
| TX | RX |
| RX | TX |

The radar needs a 5 V supply of more than 200 mA. Its data pins work at 3.3 V.

The ESP32 bridge in the separate `test_esp` PlatformIO project reads the radar
on UART2 (GPIO 16/17) and sends CSV over its USB serial port at 115200 baud. To use it,
set that radar's `port` to the ESP32's COM port and add
`"protocol": "firmware_csv"` to its config entry. Keep the existing radar
position and orientation settings. This bridge is not auto-detected; configure
its COM port explicitly. The CSV contains signed X/Y millimetres and speed in
centimetres per second, which RoomSense converts to metres and metres per
second.

Setup checks, in this order, with the dashboard open:

1. Stand 2 metres straight in front of the radar. Your dot should be 2 metres
   from the radar on the map.
2. Step to the radar's right. If the dot moves the other way, set `flip_x`
   to `true`.
3. Walk the edges of the room. If the dot leaves the outline, correct the
   radar's position, angle or the room size.
4. Leave the room. If a dot remains, add an `ignore_areas` rectangle there.

### Calibrate a rectangular active area

Calibration lets the installer walk the rectangular area that should count as
an active visitor area, rather than entering its four bounds manually. It uses
the LD2450 serial input already supported by RoomSense. This repository does
not have a receiver for an ESP32-forwarded TCP stream; the radar must appear
as a serial/COM port for this workflow.

1. Configure the radar's installed position, orientation and room as described
   above. Calibration discovers the active area, not the radar's mounting
   coordinates.
2. Check the sensor connection with `python -m roomsense --detect`.
3. Run `python -m roomsense --calibrate`. If more than one radar is configured,
   select one with `python -m roomsense --calibrate --radar radar1`.
4. Confirm the radar is mounted and oriented as configured. When prompted,
   press Enter and walk the intended rectangle twice at a steady pace. Keep
   unrelated moving people out of the radar's view. Press Enter to stop.
5. Inspect the text preview and the printed bounds. Enter `s` to save, `r` to
   repeat, or `q` to cancel. Ctrl+C also cancels without changing the config.
   The preview uses `R` for the radar, `#` for the rectangle, `.` for samples
   and `+` where a sample falls on the rectangle edge.
6. Start normal operation with `python -m roomsense`; only tracked visitors
   within the saved rectangle are published.

The parser reports raw radar X/Y in metres: X is sideways (and can be
negative), Y is forward from the radar, and the origin is the radar.
Calibration stores its axis-aligned rectangle in this radar coordinate system.
During normal operation RoomSense converts tracked positions back to room
coordinates for tracking, filters against the saved rectangle, then maps the
rectangle across the configured room for the dashboard and clients. The
rectangle's minimum X/Y maps to room coordinate `(0, 0)` and its maximum X/Y
maps to `(room.width, room.depth)`. Edges are inclusive.

The solver uses the configured percentile (2% by default) at each end of each
coordinate to reduce sensitivity to isolated extreme samples. This trims the
outermost tails; it can slightly shrink the result, so walk the boundary
carefully and inspect the preview. At least 50 valid samples are required by
default (about five seconds at the LD2450's nominal 10 frames per second).
The rectangle is rejected if it is degenerate or its corners exceed the
configured radar range or field of view. There is no automatic safety margin.

Saving enables `active_zone` in `config.json`, preserves other settings, and
creates/replaces `config.json.bak` with the previous file. A typical saved
entry looks like:

```json
"active_zone": {
  "enabled": true,
  "radar_id": "radar1",
  "min_x": -1.2,
  "max_x": 1.2,
  "min_y": 0.8,
  "max_y": 3.5,
  "calibration": {
    "method": "radar-coordinate percentile bounds",
    "boundary_percentile": 2.0,
    "sample_count": 240,
    "rejected_samples": 3,
    "calibrated_at": "2026-11-19T04:30:00+00:00"
  }
}
```

With `active_zone.enabled` false or absent, the existing visitor behavior is
unchanged. When enabled, RoomSense still tracks targets across the full
configured room, but only tracks inside the rectangle are published; those
positions are scaled so the calibrated rectangle fills the entire room map and
its corners align with the room corners. Room zones and counts use these mapped
positions. This preserves track slots when a person briefly leaves and
re-enters. Wi-Fi occupancy is room-wide and has no position, so it is not
filtered by this rectangle.

### Vital-signs radar: Seeed MR60BHA2

The hub reads the radar module's own serial output at 115200 baud.

The kit is sold with a small ESP32 board carrying other firmware, which does
not pass that serial output to USB as it comes. To use it with this hub you
need one of these, and neither has been tried yet:

- wire the radar module's serial pins to a USB-to-serial adapter, or
- load a small pass-through program on the kit's ESP32 board.

Place it 0.4 to 1.5 m from one person's chest, pointing at them, with the
person sitting or lying still. Expect about a minute before `quality`
becomes `ok`.

### Wi-Fi nodes: ESP32-S3

1. Build the `firmware/esp32-csi-node` firmware from the RuView repository
   from source. Do not flash the ready-made binary files.
2. Follow that firmware's README to give each node your Wi-Fi details, a
   different node ID, and this PC's address as the target, with port 5005.
3. Use a separate router for the nodes, not your office network.
4. Allow incoming UDP on port 5005 in Windows Firewall.
5. Keep the room empty for the first 10 seconds after packets begin.

If the dashboard shows `wifi: no data`, no packets are arriving: check the
target address, the port and the firewall.

That firmware is licensed MIT or Apache-2.0. Keep its licence file if you
copy it into your own project.

## How the fusion works

Plain rules, on purpose:

1. Radar gives positions for the people it can see.
2. Wi-Fi says whether the room as a whole is being disturbed by movement.
3. The room is occupied if either says so. If only Wi-Fi does, someone is
   present outside the radar's view and their position is unknown.
4. Movement is the larger of the radar's average walking speed and the
   Wi-Fi level.
5. Breathing and heart rate are reported per vital-signs sensor. They are
   not matched to a tracked person.

## Known limits

- A person standing very still may fade from Wi-Fi sensing.
- An LD2450 active area is an approximation of the path walked during
  calibration, not a measurement of walls; other moving people can contaminate
  samples.
- Two people crossing close together can swap slots.
- Radar reflections can create false targets inside the room. The
  confirmation delay and `ignore_areas` reduce them; they will not remove all.
- Readings are time-stamped when the hub reads them, so the sensors are
  aligned to within about a twentieth of a second, not exactly.
- Wi-Fi calibration assumes an empty room at start.
- Auto-detection takes a few seconds per serial port.

## Files

| Path | Job |
|---|---|
| `roomsense/protocols.py` | Byte formats of the two radars and the ESP32 packets |
| `roomsense/sources.py` | Serial and network input, sensor auto-detection |
| `roomsense/calibration.py` | LD2450 sampling, rectangular solver, preview and safe config save |
| `roomsense/tracking.py` | Ghost rejection, radar merging, following people |
| `roomsense/wifi.py` | Wi-Fi motion level and occupied state |
| `roomsense/vitals.py` | Breathing and heart-rate quality checks |
| `roomsense/fusion.py` | Zones, events, combined room state |
| `roomsense/outputs.py` | OSC |
| `roomsense/web.py`, `roomsense/static/dashboard.html` | WebSocket feed and built-in dashboard |
| `roomsense/sim.py` | Labelled simulated sensors |
| `roomsense/hub.py` | Main program |
| `react/` | Client, hook and dashboard component for your own app |
| `tests/` | Test suite |

## Tests

```
python -m unittest discover -s tests -t . -v
```

The suite covers the byte formats, geometry, ghost rejection, tracking,
calibration solving and saving, active-zone filtering, Wi-Fi states,
vital-signs checks, auto-detection, fusion events, the WebSocket feed, OSC
output and full simulated runs. Real-radar calibration still requires hardware
testing.
