"""Walk the border of the floor projection; RoomSense fits its four corners."""

import json
import math
import os
import shutil
import tempfile
from datetime import datetime, timezone

from .calibration import CalibrationError, _collect_boundary, _wait_for_radar_data
from .config import load_config
from .protocols import RadarTarget
from .quad import QuadError, solve_quadrilateral
from .tracking import to_room


def save_projection(config_path, corners, meta):
    """Validate, back up, and atomically replace only the projection entry."""
    path = os.path.abspath(config_path)
    with open(path, "r", encoding="utf-8") as handle:
        candidate = dict(json.load(handle))
    candidate["projection"] = {"enabled": True, "room_points": corners, "calibration": meta}
    load_config(data=candidate)
    backup = path + ".bak"
    shutil.copy2(path, backup)
    with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", newline="\n", dir=os.path.dirname(path),
            suffix=".tmp", delete=False) as handle:
        json.dump(candidate, handle, indent=2)
        handle.write("\n")
        temporary = handle.name
    os.replace(temporary, path)
    return backup


def _summary(corners, rms):
    names = ["near-left", "near-right", "far-right", "far-left"]
    lines = [f"  {name:10s} x={x:.2f} y={y:.2f} m" for name, (x, y) in zip(names, corners)]
    sides = [math.dist(corners[i], corners[(i + 1) % 4]) for i in range(4)]
    lines.append(f"  near edge {sides[0]:.2f} m, far edge {sides[2]:.2f} m, "
                 f"left {sides[3]:.2f} m, right {sides[1]:.2f} m")
    lines.append(f"  fit error (rms): {rms * 100:.1f} cm")
    return "\n".join(lines)


def run_projection_calibration(config, config_path, radar_id=None):
    from .sources import RadarTcpSource

    radars = config["radars"]
    if radar_id is None:
        if len(radars) != 1:
            raise CalibrationError("multiple radars are configured; choose one with --radar ID")
        radar = radars[0]
    else:
        matches = [item for item in radars if item["id"] == radar_id]
        if not matches:
            raise CalibrationError(f"no configured radar has id {radar_id!r}")
        radar = matches[0]

    source = RadarTcpSource(radar)
    try:
        print("Checking radar data. Stand in front of the radar.")
        _wait_for_radar_data(source, radar)
        while True:
            print("Put the projector's test image on the floor, then walk its border.")
            samples, rejected = _collect_boundary(source, config, radar)
            room_points = [to_room(radar, RadarTarget(x, y, 0.0)) for x, y in samples]
            try:
                corners, rms = solve_quadrilateral(room_points, radar)
            except QuadError as error:
                print(f"Could not fit the border: {error}")
                if input("Enter r to repeat or q to cancel: ").strip().lower() == "r":
                    continue
                print("Cancelled; configuration was not changed.")
                return
            print(_summary(corners, rms))
            action = input("Enter s to save, r to repeat, or q to cancel: ").strip().lower()
            if action == "r":
                continue
            if action != "s":
                print("Cancelled; configuration was not changed.")
                return
            meta = {"method": "walked border, four-side fit", "samples": len(samples),
                    "rms_m": round(rms, 4),
                    "calibrated_at": datetime.now(timezone.utc).isoformat(timespec="seconds")}
            backup = save_projection(config_path, corners, meta)
            print(f"Saved to {os.path.abspath(config_path)} (previous file: {backup})")
            return
    except KeyboardInterrupt:
        print("\nCancelled; configuration was not changed.")
    finally:
        source.close()
