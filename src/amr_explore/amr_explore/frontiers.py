"""Frontier detection and fleet goal assignment (no ROS needed).

A frontier is a free cell next to unknown space. Frontier cells are grouped
into 8-connected clusters; each big-enough cluster becomes one candidate goal.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

FREE = 0
UNKNOWN = -1
MIN_FRONTIER_CELLS = 6


@dataclass(frozen=True)
class Frontier:
    x: float          # goal point, fleet frame (m)
    y: float
    size: int         # cells in the cluster


def find_frontiers(data: np.ndarray, resolution: float, origin: Tuple[float, float],
                   min_cells: int = MIN_FRONTIER_CELLS) -> List[Frontier]:
    """Frontier clusters of a (height, width) occupancy grid."""
    free = data == FREE
    unknown = data == UNKNOWN
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    mask = free & near_unknown

    h, w = data.shape
    visited = np.zeros_like(mask)
    frontiers = []
    for r0, c0 in zip(*np.nonzero(mask)):
        if visited[r0, c0]:
            continue
        visited[r0, c0] = True
        queue, cluster = deque([(r0, c0)]), []
        while queue:
            r, c = queue.popleft()
            cluster.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w and mask[nr, nc] and not visited[nr, nc]:
                        visited[nr, nc] = True
                        queue.append((nr, nc))
        if len(cluster) < min_cells:
            continue
        # The average of a cluster's cells need not be a frontier cell itself
        # (a ring-shaped cluster averages to its centre, i.e. on the robot).
        # Snap to the member cell nearest the average.
        cells = np.array(cluster, dtype=float)
        mean = cells.mean(axis=0)
        r, c = cluster[int(np.argmin(((cells - mean) ** 2).sum(axis=1)))]
        frontiers.append(Frontier(origin[0] + (c + 0.5) * resolution,
                                  origin[1] + (r + 0.5) * resolution,
                                  len(cluster)))
    return frontiers


def assign_frontier(
        robot_xy: Tuple[float, float],
        frontiers: Sequence[Frontier],
        resolution: float,
        claimed: Sequence[Tuple[float, float]] = (),
        attempted: Sequence[Tuple[float, float]] = (),
        claim_radius: float = 1.0,
        attempted_radius: float = 0.4,
        size_weight: float = 1.0,
        distance_weight: float = 1.0) -> Optional[Frontier]:
    """Best frontier for one robot, or None.

    Skips frontiers near another robot's current goal (claimed) - so the
    fleet spreads out instead of converging on the same opening - and near
    any goal the fleet has already tried. Score = size gain - travel cost.
    """
    best, best_score = None, -math.inf
    for f in frontiers:
        if any(math.hypot(f.x - cx, f.y - cy) < claim_radius for cx, cy in claimed):
            continue
        if any(math.hypot(f.x - ax, f.y - ay) < attempted_radius for ax, ay in attempted):
            continue
        score = (size_weight * f.size * resolution
                 - distance_weight * math.hypot(f.x - robot_xy[0], f.y - robot_xy[1]))
        if score > best_score:
            best, best_score = f, score
    return best


def assign_all(
        idle_robots: Dict[str, Tuple[float, float]],
        frontiers: Sequence[Frontier],
        resolution: float,
        claimed: Sequence[Tuple[float, float]] = (),
        attempted: Sequence[Tuple[float, float]] = (),
        **kwargs) -> Dict[str, Frontier]:
    """Give each idle robot its own frontier; each pick is claimed for the rest."""
    claimed = list(claimed)
    goals = {}
    for name in sorted(idle_robots):
        f = assign_frontier(idle_robots[name], frontiers, resolution,
                            claimed, attempted, **kwargs)
        if f is not None:
            goals[name] = f
            claimed.append((f.x, f.y))
    return goals
