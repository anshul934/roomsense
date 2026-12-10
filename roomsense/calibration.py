"""Collect and save a rectangular active zone from an LD2450 walk-through."""

import json
import math
import os
import shutil
import tempfile
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone

import numpy as np

from .config import load_config
from .protocols import RadarTarget
from .tracking import to_room


class CalibrationError(ValueError):
    """A calibration cannot produce a safe active-zone rectangle."""


@dataclass(frozen=True)
class CalibrationResult:
    min_x: float
    max_x: float
    min_y: float
    max_y: float
    sample_count: int
    rejected_samples: int
    boundary_percentile: float

    @property
    def width(self):
        return self.max_x - self.min_x

    @property
    def height(self):
        return self.max_y - self.min_y

    @property
    def centre_x(self):
        return (self.min_x + self.max_x) / 2.0

    @property
    def centre_y(self):
        return (self.min_y + self.max_y) / 2.0

    def zone(self, radar_id):
        return {
            "enabled": True,
            "radar_id": radar_id,
            "min_x": self.min_x,
            "max_x": self.max_x,
            "min_y": self.min_y,
            "max_y": self.max_y,
        }


def solve_rectangle(samples, minimum_samples=50, boundary_percentile=2.0):
    """Calculate axis-aligned bounds, trimming the configured tail percentile."""
    if (isinstance(boundary_percentile, bool)
            or not isinstance(boundary_percentile, (int, float))
            or not math.isfinite(boundary_percentile)
            or not 0 <= boundary_percentile < 50):
        raise CalibrationError("boundary percentile must be between 0 and 50")
    if isinstance(minimum_samples, bool) or not isinstance(minimum_samples, int) or minimum_samples < 1:
        raise CalibrationError("minimum sample count must be a positive integer")

    valid, rejected = [], 0
    for sample in samples:
        try:
            if len(sample) != 2:
                raise ValueError("a point must contain two coordinates")
            x, y = float(sample[0]), float(sample[1])
        except (TypeError, ValueError, OverflowError):
            rejected += 1
            continue
        if not math.isfinite(x) or not math.isfinite(y):
            rejected += 1
            continue
        valid.append((x, y))

    if len(valid) < minimum_samples:
        raise CalibrationError(
            f"need at least {minimum_samples} valid samples; collected {len(valid)}"
        )

    points = np.asarray(valid, dtype=float)
    lower, upper = np.percentile(
        points, [boundary_percentile, 100.0 - boundary_percentile], axis=0
    )
    min_x, min_y = (float(value) for value in lower)
    max_x, max_y = (float(value) for value in upper)
    if max_x - min_x <= 1e-6 or max_y - min_y <= 1e-6:
        raise CalibrationError("the collected samples do not form a rectangle with non-zero width and height")
    return CalibrationResult(
        min_x, max_x, min_y, max_y, len(valid), rejected, float(boundary_percentile)
    )


def validate_result(result, radar, room):
    """Check that rectangle corners are visible and map inside the configured room."""
    if result.min_y <= 0:
        raise CalibrationError("the calculated rectangle must be in front of the radar")
    for x in (result.min_x, result.max_x):
        for y in (result.min_y, result.max_y):
            if math.hypot(x, y) > radar["max_range"]:
                raise CalibrationError("the calculated rectangle exceeds the radar's configured range")
            if abs(math.degrees(math.atan2(x, y))) > radar["fov_deg"] / 2:
                raise CalibrationError("the calculated rectangle exceeds the radar's configured field of view")
            room_x, room_y = to_room(radar, RadarTarget(x, y, 0.0))
            if not (0 <= room_x <= room["width"] and 0 <= room_y <= room["depth"]):
                raise CalibrationError("the calculated rectangle extends outside the configured room")


def save_active_zone(config_path, result, radar_id):
    """Validate, back up, and atomically replace only the active-zone config entry."""
    path = os.path.abspath(config_path)
    if not os.path.isfile(path):
        raise OSError(f"configuration file does not exist: {path}")
    with open(path, "r", encoding="utf-8") as handle:
        original = json.load(handle)
    if not isinstance(original, dict):
        raise ValueError("configuration root must be a JSON object")

    metadata = {
        "method": "radar-coordinate percentile bounds",
        "boundary_percentile": result.boundary_percentile,
        "sample_count": result.sample_count,
        "rejected_samples": result.rejected_samples,
        "calibrated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }
    candidate = dict(original)
    candidate["active_zone"] = dict(result.zone(radar_id), calibration=metadata)
    load_config(data=candidate)

    directory = os.path.dirname(path)
    backup_path = path + ".bak"
    shutil.copy2(path, backup_path)
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", newline="\n", dir=directory,
                prefix=os.path.basename(path) + ".", suffix=".tmp", delete=False) as handle:
            temporary_path = handle.name
            json.dump(candidate, handle, indent=2)
            handle.write("\n")
        os.replace(temporary_path, path)
        temporary_path = None
    finally:
        if temporary_path and os.path.exists(temporary_path):
            os.remove(temporary_path)
    return backup_path


def preview_ascii(result, radar, samples=()):
    """Return a dependency-free top-down preview in the radar's local frame."""
    columns, rows = 56, 20
    canvas = [[" " for _ in range(columns)] for _ in range(rows)]
    extent = radar["max_range"]

    def cell(x, y):
        col = round((x + extent) / (2 * extent) * (columns - 1))
        row = rows - 1 - round(y / extent * (rows - 1))
        return min(max(row, 0), rows - 1), min(max(col, 0), columns - 1)

    top_left = cell(result.min_x, result.max_y)
    bottom_right = cell(result.max_x, result.min_y)
    for col in range(top_left[1], bottom_right[1] + 1):
        canvas[top_left[0]][col] = "#"
        canvas[bottom_right[0]][col] = "#"
    for row in range(top_left[0], bottom_right[0] + 1):
        canvas[row][top_left[1]] = "#"
        canvas[row][bottom_right[1]] = "#"
    for row, col in (cell(x, y) for x, y in samples):
        canvas[row][col] = "+" if canvas[row][col] == "#" else "."
    radar_row, radar_col = cell(0.0, 0.0)
    canvas[radar_row][radar_col] = "R"

    lines = ["Radar view (R = radar origin, # = rectangle, . = sample, + = sample on edge)"]
    lines.extend("".join(row) for row in canvas)
    lines.append(f"x: {-extent:.2f} to {extent:.2f} m (sideways); y: 0 to {extent:.2f} m (forward)")
    lines.append(
        f"rectangle: x={result.min_x:.2f}..{result.max_x:.2f} m, "
        f"y={result.min_y:.2f}..{result.max_y:.2f} m"
    )
    lines.append(
        f"size={result.width:.2f} x {result.height:.2f} m; "
        f"centre=({result.centre_x:.2f}, {result.centre_y:.2f}) m"
    )
    lines.append(
        f"valid samples={result.sample_count}; rejected={result.rejected_samples}; "
        f"tail percentile={result.boundary_percentile:g}% per edge"
    )
    return "\n".join(lines)


def _collect_boundary(source, config, radar):
    input("Press Enter to start boundary collection. Walk the rectangle twice, steadily; press Enter to stop. ")
    source.read(time.monotonic())  # discard frames queued before collection became active
    stop = threading.Event()

    def wait_for_enter():
        try:
            input()
        except EOFError:
            pass
        stop.set()

    threading.Thread(target=wait_for_enter, daemon=True).start()
    print("Collecting. Keep the room clear of other moving people; Ctrl+C cancels without saving.")
    samples = []
    rejected = 0
    previous = None
    last_sample_time = None
    last_frame_count = source.parser.frames_ok
    last_frame_time = time.monotonic()
    last_report = last_frame_time
    jump_limit = config["tracking"]["gate_m"]

    while not stop.is_set():
        now = time.monotonic()
        frames = source.read(now)
        frame_count = source.parser.frames_ok
        if frame_count > last_frame_count:
            last_frame_count = frame_count
            last_frame_time = now
        elif now - last_frame_time > 3.0:
            raise CalibrationError("radar data stopped arriving during collection")

        for frame in frames:
            candidates = []
            for target in frame:
                if not _usable_target(target, radar):
                    rejected += 1
                    continue
                candidates.append((target.x, target.y))
            if not candidates:
                continue
            if previous is None:
                chosen = candidates[0]
            else:
                chosen = min(candidates, key=lambda point: math.hypot(
                    point[0] - previous[0], point[1] - previous[1]
                ))
                distance = math.hypot(chosen[0] - previous[0], chosen[1] - previous[1])
                if distance > jump_limit:
                    rejected += len(candidates)
                    if last_sample_time is not None and now - last_sample_time > 1.0:
                        previous = None
                    continue
            previous = chosen
            last_sample_time = now
            samples.append(previous)

        if now - last_report >= 2.0:
            print(f"  collected {len(samples)} samples; rejected {rejected}")
            last_report = now
        time.sleep(0.02)

    return samples, rejected


def _usable_target(target, radar):
    return (math.isfinite(target.x) and math.isfinite(target.y)
            and target.y > 0
            and math.hypot(target.x, target.y) <= radar["max_range"]
            and abs(math.degrees(math.atan2(target.x, target.y))) <= radar["fov_deg"] / 2)


def _wait_for_radar_data(source, radar, timeout=10.0):
    deadline = time.monotonic() + timeout
    valid_target_seen = False
    latest_targets = []
    while not valid_target_seen and time.monotonic() < deadline:
        frames = source.read(time.monotonic())
        latest_targets = [target for frame in frames for target in frame]
        valid_target_seen = any(
            _usable_target(target, radar)
            for target in latest_targets
        )
        time.sleep(0.02)
    if source.parser.frames_ok < 1:
        raise CalibrationError(
            "no valid radar frames received; check the configured protocol, "
            "power, wiring, baud rate, and COM port"
        )
    if not valid_target_seen:
        if latest_targets:
            coordinates = ", ".join(
                f"({target.x:.3f}, {target.y:.3f})"
                for target in latest_targets[:3]
            )
            raise CalibrationError(
                f"radar frames arrived, but no targets are within the configured "
                f"{radar['max_range']:g} m range and field of view; latest radar-local "
                f"coordinates in metres: {coordinates}. Stand within the configured "
                "room area and retry."
            )
        raise CalibrationError("no valid target coordinates received; stand in front of the radar and try again")


def run_calibration(config, config_path, radar_id=None):
    """Run the serial-based installer flow; only an explicit confirmation saves."""
    from .hub import assign_ports
    from .sources import RadarSerialSource

    radars = config["radars"]
    if not radars:
        raise CalibrationError("no radar is configured; add an LD2450 under 'radars' first")
    if radar_id is None:
        if len(radars) != 1:
            raise CalibrationError("multiple radars are configured; choose one with --radar ID")
        radar = radars[0]
    else:
        matches = [item for item in radars if item["id"] == radar_id]
        if not matches:
            raise CalibrationError(f"no configured radar has id {radar_id!r}")
        radar = matches[0]

    assign_ports(config)
    if not radar["port"] or radar["port"] == "auto":
        raise CalibrationError(f"no serial port assigned to {radar['id']}; set its port in config.json")

    try:
        source = RadarSerialSource(radar)
    except (ImportError, OSError, ValueError) as error:
        raise CalibrationError(f"could not open {radar['id']} on {radar['port']}: {error}") from error

    try:
        print(f"Checking LD2450 data on {radar['port']} ...")
        print("Stand in front of the radar so RoomSense can verify target coordinates.")
        _wait_for_radar_data(source, radar)
        print("Valid radar frames and target coordinates received.")
        if input("Confirm the radar is permanently mounted and oriented as configured [y/N]: ").strip().lower() not in ("y", "yes"):
            print("Calibration cancelled; configuration was not changed.")
            return

        while True:
            samples, rejected = _collect_boundary(source, config, radar)
            try:
                result = solve_rectangle(
                    samples,
                    config["calibration"]["minimum_samples"],
                    config["calibration"]["boundary_percentile"],
                )
                result = CalibrationResult(
                    result.min_x, result.max_x, result.min_y, result.max_y,
                    result.sample_count, result.rejected_samples + rejected,
                    result.boundary_percentile
                )
                validate_result(result, radar, config["room"])
            except CalibrationError as error:
                print(f"Calibration could not be calculated: {error}")
                action = input("Enter r to repeat or q to cancel: ").strip().lower()
                if action == "r":
                    continue
                print("Calibration cancelled; configuration was not changed.")
                return

            print(preview_ascii(result, radar, samples))
            action = input("Enter s to save, r to repeat, or q to cancel: ").strip().lower()
            if action == "r":
                continue
            if action != "s":
                print("Calibration cancelled; configuration was not changed.")
                return
            try:
                backup = save_active_zone(config_path, result, radar["id"])
            except (OSError, ValueError) as error:
                raise CalibrationError(f"could not save the active zone: {error}") from error
            print(f"Active zone saved to {os.path.abspath(config_path)}")
            print(f"Previous configuration backed up to {backup}")
            return
    except KeyboardInterrupt:
        print("\nCalibration cancelled; configuration was not changed.")
    finally:
        source.close()
