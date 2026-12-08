"""Pole landmarks from a 2D LiDAR scan (no ROS needed).

The warehouse's support columns are cylinders of known radius (0.25 m). In
a scan a column is a short run of points that stands in front of what is
around it, and whose points lie on an arc of the column's radius. Walls,
racks and pallets are long or flat and fail the arc test.

The columns are deliberately wider than any robot: a few LiDAR points
cannot tell a robot-sized box from a robot-sized cylinder, but a visible arc
wider than the robot's diagonal (min_width) rules robots out.

Returns range and bearing to each column's CENTRE (not its surface), which
is what EKF-SLAM's point-landmark measurement model expects.
"""
from __future__ import annotations

import math
from typing import List, Sequence, Tuple

import numpy as np


def fit_circle(pts: np.ndarray) -> Tuple[float, float, float, float]:
    """Algebraic (Kasa) circle fit: returns centre x, y, radius, rms residual."""
    x, y = pts[:, 0], pts[:, 1]
    A = np.column_stack([x, y, np.ones_like(x)])
    b = x * x + y * y
    (a, c, d), *_ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy = a / 2.0, c / 2.0
    r = math.sqrt(max(d + cx * cx + cy * cy, 0.0))
    rms = float(np.sqrt(np.mean((np.hypot(x - cx, y - cy) - r) ** 2)))
    return cx, cy, r, rms


def fit_known_radius(pts: np.ndarray, radius: float, iters: int = 10) -> Tuple[float, float]:
    """Centre of a circle of KNOWN radius through the points (Gauss-Newton).

    Far more accurate than a free fit on the few, noisy points a LiDAR gets
    from a short arc: the radius is fixed, only the centre is estimated.
    Initial guess: the nearest point pushed back by one radius along its beam.
    """
    near = pts[np.argmin(np.hypot(pts[:, 0], pts[:, 1]))]
    c = near * (1.0 + radius / np.hypot(*near))
    for _ in range(iters):
        d = pts - c
        dist = np.hypot(d[:, 0], d[:, 1])
        res = dist - radius
        J = -d / dist[:, None]                     # d(dist)/d(c)
        step, *_ = np.linalg.lstsq(J, -res, rcond=None)
        c = c + step
        if np.hypot(*step) < 1e-6:
            break
    return float(c[0]), float(c[1])


def extract_poles(ranges: Sequence[float], angle_min: float, angle_increment: float,
                  pole_radius: float = 0.25, radius_tol: float = 0.08,
                  max_rms: float = 0.03, max_range: float = 6.0,
                  jump: float = 0.15, min_points: int = 4,
                  min_width: float = 0.35) -> List[Tuple[float, float]]:
    """(range, bearing) to the centre of every pole-like object in the scan."""
    r = np.asarray(ranges, dtype=float)
    n = len(r)
    valid = np.isfinite(r) & (r > 0.0)
    angles = angle_min + angle_increment * np.arange(n)

    # Split the scan into segments at range discontinuities / invalid beams.
    segments, start = [], None
    for i in range(n):
        if not valid[i] or r[i] > max_range:
            if start is not None:
                segments.append((start, i - 1))
                start = None
            continue
        if start is None:
            start = i
        elif abs(r[i] - r[i - 1]) > jump:
            segments.append((start, i - 1))
            start = i
    if start is not None:
        segments.append((start, n - 1))

    poles = []
    max_width = 2.0 * (pole_radius + radius_tol)
    for a, b in segments:
        if b - a + 1 < min_points:
            continue
        # A pole stands in FRONT of its surroundings: the beams just outside
        # the segment must be farther (or see nothing).
        before, after = (a - 1) % n, (b + 1) % n
        seg_min = r[a:b + 1].min()
        if (valid[before] and r[before] < seg_min + jump) or \
           (valid[after] and r[after] < seg_min + jump):
            continue
        pts = np.column_stack([r[a:b + 1] * np.cos(angles[a:b + 1]),
                               r[a:b + 1] * np.sin(angles[a:b + 1])])
        width = np.hypot(*(pts[-1] - pts[0]))
        if width > max_width or width < min_width:
            continue
        # Classify with a free circle fit (flat or long things fail), then
        # locate the centre with the radius fixed.
        _, _, radius, rms = fit_circle(pts)
        if abs(radius - pole_radius) > radius_tol or rms > max_rms:
            continue
        cx, cy = fit_known_radius(pts, pole_radius)
        # The centre must lie BEHIND the visible arc (convex towards us).
        if math.hypot(cx, cy) < seg_min:
            continue
        poles.append((math.hypot(cx, cy), math.atan2(cy, cx)))
    return poles
