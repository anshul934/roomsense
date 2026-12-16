"""Map room coordinates (metres) to projector coordinates (0..1) with a homography."""

import math

import numpy as np

# Near-left, near-right, far-right, far-left (v = 1 is the far end of the projection).
SCREEN_CORNERS = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]


def solve_homography(src, dst):
    rows = []
    for (x, y), (u, v) in zip(src, dst):
        rows.append([x, y, 1, 0, 0, 0, -u * x, -u * y, -u])
        rows.append([0, 0, 0, x, y, 1, -v * x, -v * y, -v])
    _, _, vt = np.linalg.svd(np.array(rows, float))
    h = vt[-1].reshape(3, 3)
    return h / h[2, 2]


def make_projector(settings):
    """Return f(x, y) -> (u, v), or None when no projection is configured."""
    if not settings.get("enabled"):
        return None
    h = solve_homography(settings["room_points"], SCREEN_CORNERS)

    def project(x, y):
        p = h @ np.array([x, y, 1.0])
        return float(p[0] / p[2]), float(p[1] / p[2])
    return project


def validate(settings):
    if not isinstance(settings, dict):
        raise ValueError("'projection' must be an object")
    if not settings.get("enabled"):
        return
    points = settings.get("room_points")
    if (not isinstance(points, list) or len(points) != 4
            or any(not isinstance(p, list) or len(p) != 2
                   or any(isinstance(c, bool) or not isinstance(c, (int, float))
                          or not math.isfinite(c) for c in p) for p in points)):
        raise ValueError("projection.room_points must be four [x, y] pairs in metres")
