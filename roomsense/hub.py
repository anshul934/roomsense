"""The hub: reads the sensors, runs quality checks and fusion, sends the result."""

import argparse
import sys
import time

from .config import load_config
from .fusion import Fusion
from .outputs import OscOutput, status_line
from .tracking import (Tracker, filter_active_tracks, filter_detections,
                       merge_detections)
from .vitals import VitalsState
from .wifi import WifiSensing


class Hub:
    def __init__(self, config, radar_sources, csi_source, vitals_sources=()):
        self.config = config
        self.radar_sources = radar_sources       # list of (radar settings, source)
        self.csi_source = csi_source
        self.vitals_sources = list(vitals_sources)   # list of (sensor settings, source)
        self.vitals = {sensor["id"]: VitalsState(sensor["id"])
                       for sensor, _ in self.vitals_sources}
        self.tracker = Tracker(config["tracking"])
        self.wifi = WifiSensing(config["wifi"])
        self.fusion = Fusion(config)
        self.radar_frames = {radar["id"]: 0 for radar, _ in radar_sources}
        self.rejected = 0
        self.active_zone_radar = next(
            (radar for radar in config["radars"]
             if radar["id"] == config["active_zone"].get("radar_id")),
            None,
        )

    def tick(self, now):
        detections = []
        for radar, source in self.radar_sources:
            frames = source.read(now)
            self.radar_frames[radar["id"]] += len(frames)
            if frames:                           # use the newest reading only
                kept = filter_detections(self.config, radar, frames[-1])
                self.rejected += len(frames[-1]) - len(kept)
                detections.extend(kept)
        detections = merge_detections(detections, self.config["tracking"]["merge_m"])
        if self.csi_source is not None:
            for frame in self.csi_source.read(now):
                self.wifi.add(frame, now)
        vitals = []
        for sensor, source in self.vitals_sources:
            state = self.vitals[sensor["id"]]
            state.add(source.read(now), now)
            vitals.append(state.status(now))
        tracks = self.tracker.update(detections, now)
        active_tracks = filter_active_tracks(
            tracks, self.config["active_zone"], self.active_zone_radar
        )
        return self.fusion.update(active_tracks, self.wifi.status(now), now, vitals)

    def close(self):
        for _, source in self.radar_sources + self.vitals_sources:
            source.close()
        if self.csi_source is not None:
            self.csi_source.close()


def build_hub(config, simulate):
    if simulate:
        from .sim import SimCsiSource, SimRadarSource, SimVitalsSource, SimWorld
        world = SimWorld(config)
        if not config["vitals"]:
            config["vitals"] = [{"id": "vitals1", "port": "simulated"}]
        radars = [(radar, SimRadarSource(world, radar)) for radar in config["radars"]]
        csi = SimCsiSource(world) if config["wifi"]["enabled"] else None
        vitals = [(sensor, SimVitalsSource(world)) for sensor in config["vitals"]]
        return Hub(config, radars, csi, vitals)

    from .sources import (CsiUdpSource, RadarSerialSource, RadarTcpSource,
                          VitalsSerialSource)
    assign_ports(config)
    radars, vitals = [], []
    for settings in config["radars"]:
        if settings["transport"] == "tcp":
            source = RadarTcpSource(settings)
            radars.append((settings, source))
            print(f"[{settings['id']}] connecting to TCP radar "
                  f"{settings['tcp_host']}:{settings['tcp_port']}")
            continue
        if not settings["port"] or settings["port"] == "auto":
            print(f"[{settings['id']}] no radar found on any serial port; skipping")
            continue
        try:
            radars.append((settings, RadarSerialSource(settings)))
            print(f"[{settings['id']}] reading radar on {settings['port']}")
        except Exception as error:
            print(f"[{settings['id']}] could not open {settings['port']}: {error}")
    for settings in config["vitals"]:
        if not settings["port"] or settings["port"] == "auto":
            print(f"[{settings['id']}] no vitals sensor found on any serial port; skipping")
            continue
        try:
            vitals.append((settings, VitalsSerialSource(settings)))
            print(f"[{settings['id']}] reading vitals sensor on {settings['port']}")
        except Exception as error:
            print(f"[{settings['id']}] could not open {settings['port']}: {error}")
    csi = None
    if config["wifi"]["enabled"]:
        port = config["wifi"]["listen_port"]
        try:
            csi = CsiUdpSource(port)
            print(f"[wifi] listening for ESP32 packets on UDP port {port}")
        except OSError as error:
            print(f"[wifi] could not listen on UDP port {port}: {error}")
    if not radars and not vitals and csi is None:
        sys.exit("No sensors available. Plug one in, check the config, "
                 "or run with --simulate.")
    return Hub(config, radars, csi, vitals)


def assign_ports(config, detect=None):
    """Plug and play: fill in every "auto" port from what is actually plugged in.

    If a vital-signs radar is plugged in but not listed in the config, it is added.
    """
    serial_radars = [radar for radar in config["radars"]
                     if radar.get("transport", "serial") == "serial"]
    serial_sensors = serial_radars + config["vitals"]
    wants_auto = [s for s in serial_sensors if s["port"] == "auto"]
    if not config["auto_detect"] or (not wants_auto and config["vitals"]):
        return
    if detect is None:
        try:
            from .sources import detect_sensors, list_serial_ports
        except ImportError:
            return

        def detect():
            taken = {s["port"] for s in serial_sensors}
            ports = [device for device, _ in list_serial_ports() if device not in taken]
            return detect_sensors(ports, progress=lambda text: print(f"[auto] {text}"))
    print("[auto] looking for sensors on serial ports (listening only)")
    try:
        found = detect()
    except Exception as error:
        print(f"[auto] could not scan serial ports: {error}")
        return
    fixed = {s["port"] for s in serial_sensors}
    radar_ports = [p for p in found["ld2450"] if p not in fixed]
    vitals_ports = [p for p in found["mr60bha2"] if p not in fixed]
    for radar in serial_radars:
        if radar["port"] == "auto" and radar_ports:
            radar["port"] = radar_ports.pop(0)
    for sensor in config["vitals"]:
        if sensor["port"] == "auto" and vitals_ports:
            sensor["port"] = vitals_ports.pop(0)
    for port in vitals_ports:                    # plugged in but not configured
        config["vitals"].append({"id": f"vitals{len(config['vitals']) + 1}", "port": port})
    for port in radar_ports:
        print(f"[auto] extra position radar on {port} is not in the config; "
              "add it under \"radars\" with its position to use it")
    print(f"[auto] found {len(found['ld2450'])} position radar(s), "
          f"{len(found['mr60bha2'])} vital-signs radar(s)")


def main(argv=None):
    parser = argparse.ArgumentParser(prog="roomsense",
                                     description="RoomSense hub: radar + Wi-Fi sensing to OSC.")
    parser.add_argument("--config", default="config.json", help="room description file")
    parser.add_argument("--simulate", action="store_true",
                        help="use simulated sensors (no hardware needed)")
    parser.add_argument("--calibrate", action="store_true",
                        help="calibrate and save a rectangular active visitor area")
    parser.add_argument("--radar", help="radar id to calibrate when multiple radars are configured")
    parser.add_argument("--view", action="store_true", help="show a top-down map window")
    parser.add_argument("--no-osc", action="store_true", help="do not send OSC")
    parser.add_argument("--no-web", action="store_true",
                        help="do not start the dashboard and WebSocket feed")
    parser.add_argument("--detect", action="store_true",
                        help="show which sensors are plugged in, then exit")
    parser.add_argument("--list-ports", action="store_true",
                        help="list serial ports (to find the radar), then exit")
    args = parser.parse_args(argv)
    if args.radar and not args.calibrate:
        parser.error("--radar can only be used with --calibrate")
    if args.calibrate and (args.simulate or args.detect or args.list_ports):
        parser.error("--calibrate cannot be combined with --simulate, --detect, or --list-ports")

    if args.list_ports:
        from .sources import list_serial_ports
        ports = list_serial_ports()
        for device, description in ports:
            print(f"  {device}: {description}")
        if not ports:
            print("No serial ports found.")
        return

    if args.detect:
        from .sources import detect_sensors
        found = detect_sensors(progress=print)
        print(f"Position radars (LD2450):      {found['ld2450'] or 'none'}")
        print(f"Vital-signs radars (MR60BHA2): {found['mr60bha2'] or 'none'}")
        print(f"Other serial ports:            {found['unknown'] or 'none'}")
        return

    try:
        config = load_config(args.config)
    except FileNotFoundError:
        sys.exit(f"Config file not found: {args.config}\n"
                 "Run this from the project folder, or pass --config with the right path.")
    except ValueError as error:                  # includes badly formed JSON
        sys.exit(f"Problem in {args.config}: {error}")
    if args.calibrate:
        from .calibration import CalibrationError, run_calibration
        try:
            run_calibration(config, args.config, args.radar)
        except CalibrationError as error:
            sys.exit(f"Calibration failed: {error}")
        return
    hub = build_hub(config, args.simulate)
    if args.simulate:
        print("*** SIMULATED DATA: invented people, not real sensors ***")
        if config["wifi"]["enabled"]:
            print(f"    The simulated room stays empty for about "
                  f"{config['wifi']['calibration_seconds'] + 3:.0f} s while Wi-Fi calibrates.")
    elif hub.csi_source is not None:
        print(f"[wifi] keep the room EMPTY for the first "
              f"{config['wifi']['calibration_seconds']:.0f} s after packets start arriving.")

    osc = None
    if not args.no_osc:
        osc = OscOutput(config["osc"]["host"], config["osc"]["port"],
                        config["tracking"]["max_tracks"], simulated=args.simulate)
        print(f"[osc] sending to {config['osc']['host']}:{config['osc']['port']}")

    web = None
    if config["web"]["enabled"] and not args.no_web:
        try:
            from .web import WebOutput
            web = WebOutput(config, args.simulate)
            print(f"[web] dashboard: {web.dashboard_url}")
            print(f"[web] live feed: {web.feed_url}")
        except ImportError:
            print("[web] the dashboard needs the websockets package: pip install websockets")
        except OSError as error:
            print(f"[web] could not start the dashboard: {error}")

    viewer = None
    if args.view:
        try:
            from .viewer import MapViewer
            viewer = MapViewer(config, args.simulate)
        except ImportError:
            print("The map view needs OpenCV. Install it with: pip install opencv-python")

    period = 1.0 / config["rate_hz"]
    last_print = 0.0
    print("Running. Press Ctrl+C to stop.")
    try:
        while True:
            started = time.monotonic()
            state = hub.tick(started)
            if osc:
                osc.send(state)
            if web:
                web.send(state)
            for kind, zone, slot in state["events"]:
                print(f"  event: {kind} {zone} {'' if slot < 0 else 'person #' + str(slot)}".rstrip())
            if started - last_print >= 1.0:
                print(status_line(state, args.simulate), flush=True)
                last_print = started
            if viewer and not viewer.show(state):
                break
            time.sleep(max(0.0, period - (time.monotonic() - started)))
    except KeyboardInterrupt:
        pass
    finally:
        hub.close()
        if web:
            web.close()
        print("Stopped.")
