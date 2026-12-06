"""Merge occupancy grids from several robots into one grid (no ROS needed).

Each robot's SLAM map lives in its own frame, anchored in the shared fleet
frame at a known pose (the robot's dock / spawn pose). Merging is then a
resampling problem: every cell of the fleet grid looks up the cell it falls
in on each robot map (nearest neighbour), and the known values are combined.

Combination rule: unknown (-1) never overrides knowledge, and among known
values the highest occupancy wins. That is deliberately conservative for a
fleet: if any robot sees an aisle blocked, every robot plans around it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

UNKNOWN = -1


@dataclass
class GridLayer:
    """One robot's map, already placed in the fleet frame.

    data: (height, width) int8 occupancy, row-major as in OccupancyGrid.
    resolution: metres per cell.
    origin: (x, y, yaw) of cell (0, 0)'s corner in the fleet frame.
    """
    data: np.ndarray
    resolution: float
    origin: Tuple[float, float, float]


@dataclass
class MergedGrid:
    data: np.ndarray                 # (height, width) int8
    resolution: float
    origin: Tuple[float, float]      # fleet frame, yaw 0


def compose(a: Tuple[float, float, float],
            b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Pose composition a * b for 2D poses (x, y, yaw)."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return (ax + c * bx - s * by, ay + s * bx + c * by, ath + bth)


def _corners(layer: GridLayer) -> np.ndarray:
    h, w = layer.data.shape
    ox, oy, th = layer.origin
    c, s = math.cos(th), math.sin(th)
    local = np.array([[0, 0], [w, 0], [0, h], [w, h]], dtype=float) * layer.resolution
    return np.stack([ox + c * local[:, 0] - s * local[:, 1],
                     oy + s * local[:, 0] + c * local[:, 1]], axis=1)


def merge(layers: List[GridLayer], resolution: Optional[float] = None) -> Optional[MergedGrid]:
    """Merge the layers into one axis-aligned grid in the fleet frame."""
    layers = [l for l in layers if l.data.size > 0]
    if not layers:
        return None
    res = resolution or min(l.resolution for l in layers)

    corners = np.concatenate([_corners(l) for l in layers])
    # Snap the bounds to the grid so the merged map does not jitter as the
    # robot maps grow. The tolerance keeps rounding noise (cos(pi/2) is not
    # exactly 0) from adding a spurious row or column.
    eps = 1e-6
    min_x = math.floor(corners[:, 0].min() / res + eps) * res
    min_y = math.floor(corners[:, 1].min() / res + eps) * res
    width = int(math.ceil((corners[:, 0].max() - min_x) / res - eps))
    height = int(math.ceil((corners[:, 1].max() - min_y) / res - eps))

    xs = min_x + (np.arange(width) + 0.5) * res
    ys = min_y + (np.arange(height) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)               # (height, width) cell centres

    merged = np.full((height, width), UNKNOWN, dtype=np.int16)
    for layer in layers:
        ox, oy, th = layer.origin
        c, s = math.cos(th), math.sin(th)
        dx, dy = gx - ox, gy - oy
        col = np.floor((c * dx + s * dy) / layer.resolution).astype(np.int64)
        row = np.floor((-s * dx + c * dy) / layer.resolution).astype(np.int64)
        h, w = layer.data.shape
        inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
        values = np.full((height, width), UNKNOWN, dtype=np.int16)
        values[inside] = layer.data[row[inside], col[inside]]
        # -1 < 0 <= occupancy, so max keeps knowledge over unknown and
        # occupied over free.
        np.maximum(merged, values, out=merged)

    return MergedGrid(merged.astype(np.int8), res, (min_x, min_y))
