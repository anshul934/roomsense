"""Read TCP-connected LD2450 radars, track targets, and publish room state."""

import argparse
import sys
import time

from .config import load_config
from .fusion import Fusion
from .outputs import OscOutput, status_line
from .tracking import (Tracker, filter_active_tracks, filter_detections,
                       merge_detections)


class Hub:
    def __init__(self, config, radar_sources):
        self.config = config
        self.radar_sources = radar_sources
        self.tracker = Tracker(config["tracking"])
        self.fusion = Fusion(config)
        self.radar_frames = {radar["id"]: 0 for radar, _ in radar_sources}
        self.rejected = 0
        self.clock = float("-inf")     # time of the newest frame given to the tracker
        self.recorder = None
        self.active_zone_radar = next(
            (radar for radar in config["radars"]
             if radar["id"] == config["active_zone"].get("radar_id")), None
        )

    @staticmethod
    def _read_stamped(source, now):
        reader = getattr(source, "read_stamped", None)
        if reader is not None:
            return reader(now)
        return [(now, frame) for frame in source.read(now)]    # sources without times

    def tick(self, now):
        per_radar = []
        for radar, source in self.radar_sources:
            stamped = self._read_stamped(source, now)
            self.radar_frames[radar["id"]] += len(stamped)
            if self.recorder and stamped:
                self.recorder.write(radar["id"], stamped)
            per_radar.append((radar, stamped))

        # Feed the tracker every frame, oldest first. With several radars, the
        # n-th frame of each is treated as simultaneous and merged.
        rounds = max((len(stamped) for _, stamped in per_radar), default=0)
        for index in range(rounds):
            detections, stamps = [], []
            for radar, stamped in per_radar:
                if index < len(stamped):
                    stamp, targets = stamped[index]
                    kept = filter_detections(self.config, radar, targets)
                    self.rejected += len(targets) - len(kept)
                    detections.extend(kept)
                    stamps.append(stamp)
            detections = merge_detections(detections, self.config["tracking"]["merge_m"])
            frame_time = max(min(sum(stamps) / len(stamps), now), self.clock)
            self.clock = frame_time
            self.tracker.update(detections, frame_time)

        tracks = self.tracker.prune(now)
        active_tracks = filter_active_tracks(
            tracks, self.config["active_zone"], self.active_zone_radar
        )
        return self.fusion.update(active_tracks, now)

    def close(self):
        for _, source in self.radar_sources:
            source.close()
        if self.recorder:
            self.recorder.close()


def build_hub(config):
    from .sources import RadarTcpSource

    radars = []
    for settings in config["radars"]:
        source = RadarTcpSource(settings)
        radars.append((settings, source))
        print(f"[{settings['id']}] connecting to TCP radar "
              f"{settings['tcp_host']}:{settings['tcp_port']}")
    return Hub(config, radars)


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="roomsense", description="Track people from TCP-connected LD2450 radars."
    )
    parser.add_argument("--config", default="config.json", help="room description file")
    parser.add_argument("--calibrate", action="store_true",
                        help="calibrate and save a rectangular active visitor area")
    parser.add_argument("--calibrate-projection", action="store_true",
                        help="walk the border of the floor projection to map room to projector")
    parser.add_argument("--radar", help="radar id to calibrate when multiple radars are configured")
    parser.add_argument("--view", action="store_true", help="show a top-down map window")
    parser.add_argument("--no-osc", action="store_true", help="do not send OSC")
    parser.add_argument("--no-web", action="store_true",
                        help="do not start the dashboard and WebSocket feed")
    parser.add_argument("--record", metavar="FILE",
                        help="save the raw radar frames to FILE so a walk can be replayed")
    args = parser.parse_args(argv)
    if args.radar and not (args.calibrate or args.calibrate_projection):
        parser.error("--radar can only be used with --calibrate")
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
    if args.calibrate_projection:
        from .calibration import CalibrationError
        from .projection_calibration import run_projection_calibration
        try:
            run_projection_calibration(config, args.config, args.radar)
        except CalibrationError as error:
            sys.exit(f"Calibration failed: {error}")
        return
    hub = build_hub(config)
    if args.record:
        from .recording import Recorder
        hub.recorder = Recorder(args.record)
        print(f"[record] saving radar frames to {args.record}")

    osc = None
    if not args.no_osc:
        osc = OscOutput(config["osc"]["host"], config["osc"]["port"],
                        config["tracking"]["max_tracks"])
        print(f"[osc] sending to {config['osc']['host']}:{config['osc']['port']}")

    web = None
    if config["web"]["enabled"] and not args.no_web:
        try:
            from .web import WebOutput
            web = WebOutput(config)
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
            viewer = MapViewer(config)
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
                print(status_line(state), flush=True)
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
