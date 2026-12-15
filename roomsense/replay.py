"""Replay a recorded walk-through and report how steady the tracking is.

    python -m roomsense.replay walk.jsonl [--config config.json] [--speed-sign 1]
    python -m roomsense.replay walk.jsonl --newest-only     # imitate the old hub
"""

import argparse
import json
import math

from .config import load_config
from .protocols import RadarTarget
from .tracking import Tracker, filter_detections, merge_detections


def load(path):
    frames = []
    with open(path, "r", encoding="utf-8") as handle:
        for line in handle:
            row = json.loads(line)
            frames.append((row["t"], row["radar"], [RadarTarget(*t) for t in row["targets"]]))
    frames.sort(key=lambda frame: frame[0])
    return frames


def newest_per_tick(frames, tick=0.05):
    """Keep only the newest frame in each 50 ms tick, as the old hub did (one radar)."""
    ticks = {}
    for stamp, radar_id, targets in frames:
        index = int(stamp / tick)
        ticks[index] = ((index + 1) * tick, radar_id, targets)
    return [ticks[index] for index in sorted(ticks)]


def run(config, frames):
    radars = {radar["id"]: radar for radar in config["radars"]}
    tracker = Tracker(config["tracking"])
    paths, present, started = {}, set(), 0
    for stamp, radar_id, targets in frames:
        kept = filter_detections(config, radars[radar_id], targets)
        detections = merge_detections(kept, config["tracking"]["merge_m"])
        confirmed = tracker.update(detections, stamp)
        slots = {track.slot for track in confirmed}
        started += len(slots - present)
        present = slots
        for track in confirmed:
            paths.setdefault(track.slot, []).append((stamp, track.x, track.y))
    wobble = []
    for path in paths.values():
        for (t0, x0, y0), (t1, x1, y1), (t2, x2, y2) in zip(path, path[1:], path[2:]):
            if t2 - t0 < 0.5:
                wobble.append(math.hypot(x2 - 2 * x1 + x0, y2 - 2 * y1 + y0))
    return started, (100 * sum(wobble) / len(wobble) if wobble else 0.0)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="roomsense.replay", description=__doc__)
    parser.add_argument("recording")
    parser.add_argument("--config", default="config.json")
    parser.add_argument("--newest-only", action="store_true")
    parser.add_argument("--speed-sign", type=int, choices=(-1, 0, 1))
    args = parser.parse_args(argv)
    config = load_config(args.config)
    if args.speed_sign is not None:
        config["tracking"]["speed_sign"] = args.speed_sign
    frames = load(args.recording)
    if args.newest_only:
        frames = newest_per_tick(frames)
    started, wobble = run(config, frames)
    print(f"frames used: {len(frames)}   tracks started: {started}   wobble: {wobble:.1f} cm")


if __name__ == "__main__":
    main()