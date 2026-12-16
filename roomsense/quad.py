"""Fit a four-sided outline (rectangle or trapezoid) to a walked border."""

import numpy as np

from .tracking import to_radar


class QuadError(ValueError):
    """The walked border cannot be turned into a four-sided outline."""


def _hull(points):
    pts = sorted(set(map(tuple, points)))
    if len(pts) < 3:
        raise QuadError("not enough distinct points")

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return [np.array(p, float) for p in lower[:-1] + upper[:-1]]    # counter-clockwise


def _cross2(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _intersect(p1, p2, p3, p4):
    d1, d2 = p2 - p1, p4 - p3
    den = _cross2(d1, d2)
    if abs(den) < 1e-9:
        return None
    return p1 + d1 * (_cross2(p3 - p1, d2) / den)


def _simplify_to_four(poly):
    """Drop the edge whose removal adds the least area, until four corners remain."""
    while len(poly) > 4:
        n, best = len(poly), None
        for i in range(n):
            a, b = poly[i], poly[(i + 1) % n]
            q = _intersect(poly[i - 1], a, b, poly[(i + 2) % n])
            if q is None:
                continue
            side = _cross2(b - a, q - a)
            if side >= 0:                      # new corner must lie outside edge a-b
                continue
            if best is None or -side < best[0]:
                best = (-side, i, q)
        if best is None:
            raise QuadError("the walked outline cannot be reduced to four sides")
        _, i, q = best
        poly = [q if k == i else p for k, p in enumerate(poly) if k != (i + 1) % n]
    return poly


def _drop_isolated(points, radius=0.25, neighbours=4):
    counts = np.empty(len(points), int)
    for start in range(0, len(points), 500):
        block = points[start:start + 500]
        distance = np.linalg.norm(block[:, None, :] - points[None, :, :], axis=2)
        counts[start:start + 500] = (distance < radius).sum(axis=1) - 1
    return points[counts >= neighbours]


def _segment_distance(points, a, b):
    ab = b - a
    t = np.clip(((points - a) @ ab) / (ab @ ab), 0.0, 1.0)
    return np.linalg.norm(points - (a + t[:, None] * ab), axis=1)


def _fit_line(points):
    centre = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - centre)
    return centre, vt[0]


def order_corners(corners, radar):
    """near-left, near-right, far-right, far-left, as the radar sees them."""
    local = [to_radar(radar, float(x), float(y)) for x, y in corners]
    by_depth = sorted(range(4), key=lambda i: local[i][1])
    near = sorted(by_depth[:2], key=lambda i: local[i][0])
    far = sorted(by_depth[2:], key=lambda i: local[i][0])
    return [[round(float(corners[i][0]), 3), round(float(corners[i][1]), 3)]
            for i in (near[0], near[1], far[1], far[0])]


def solve_quadrilateral(samples, radar, reach=0.35, min_per_edge=15):
    """samples: room-coordinate points from walking the border.
    Returns (corners, rms) with corners ordered near-left, near-right, far-right, far-left."""
    points = np.asarray(samples, float)
    if points.ndim != 2 or len(points) < 4 * min_per_edge:
        raise QuadError("not enough samples; walk the whole border at least twice")
    points = _drop_isolated(points)
    if len(points) < 4 * min_per_edge:
        raise QuadError("too many scattered samples; keep other people out and walk steadily")

    corners = _simplify_to_four(_hull(points))
    edges = [(corners[i], corners[(i + 1) % 4]) for i in range(4)]
    distances = np.array([_segment_distance(points, a, b) for a, b in edges])   # 4 x N
    nearest = distances.argmin(axis=0)
    lines, residuals = [], []
    for i in range(4):
        mine = points[(nearest == i) & (distances[i] <= reach)]
        if len(mine) < min_per_edge:
            raise QuadError(f"side {i + 1} has too few samples; walk the whole border")
        centre, direction = _fit_line(mine)
        lines.append((centre, direction))
        offsets = (mine - centre) @ np.array([-direction[1], direction[0]])
        residuals.extend(offsets.tolist())
    fitted = []
    for i in range(4):
        (c1, d1), (c2, d2) = lines[i - 1], lines[i]
        corner = _intersect(c1, c1 + d1, c2, c2 + d2)
        if corner is None:
            raise QuadError("two sides are parallel; the border does not form a four-sided shape")
        fitted.append(corner)
    rms = float(np.sqrt(np.mean(np.square(residuals))))
    return order_corners(fitted, radar), rms
