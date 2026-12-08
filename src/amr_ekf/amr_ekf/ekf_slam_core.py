"""Landmark EKF-SLAM (no ROS needed).

State   mu = [x, y, theta, m1x, m1y, m2x, m2y, ...]
        robot pose in the SLAM frame followed by every landmark's position;
        P is the full joint covariance, so landmark and pose errors stay
        correlated - that correlation is what lets re-observing an old
        landmark correct the robot AND every other landmark.

Prediction, from an odometry increment u = (dx, dy, dtheta) in the robot
frame (nonlinear in theta):
        x'     = x + dx cos(theta) - dy sin(theta)
        y'     = y + dx sin(theta) + dy cos(theta)
        theta' = theta + dtheta
        Jacobians G = df/d(pose), V = df/du; landmarks do not move.

Measurement of landmark j, range and bearing (nonlinear):
        r   = sqrt(qx^2 + qy^2)          q = m_j - [x, y]
        phi = atan2(qy, qx) - theta
        Jacobian H = dh/dmu is non-zero only in the pose and landmark j
        columns.

Data association: nearest landmark by Mahalanobis distance
        d^2 = innov^T S^-1 innov
accepted below a chi-square gate. Measurements far from every landmark are
new-landmark candidates; a candidate must be seen several times at the same
place before it joins the state, so one-off clutter (or another robot
passing by) does not become a landmark.

Known EKF limits, measured by evaluator_node rather than assumed: the
Jacobians are evaluated at the current estimate, so when that estimate is
off (large heading error) the linearization is poor and the filter becomes
overconfident - its covariance shrinks faster than its error does. NEES
(normalized estimation error squared) exposes exactly that.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

CHI2_2DOF_99 = 9.21     # association gate: 99% for a 2D measurement
CHI2_2DOF_NEW = 25.0    # beyond this from every landmark: a new landmark


def wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


@dataclass
class Candidate:
    x: float
    y: float
    hits: int = 1
    last_seen: float = 0.0


@dataclass
class UpdateStats:
    associated: int = 0
    new_landmarks: int = 0
    rejected: int = 0
    nis: List[float] = field(default_factory=list)   # d^2 of associated hits


class EKFSLAM:
    def __init__(self, range_std: float = 0.05, bearing_std: float = math.radians(2.0),
                 trans_noise: float = 0.05, rot_noise: float = 0.05,
                 rot_per_trans: float = 0.02, min_hits: int = 3,
                 candidate_radius: float = 0.3, candidate_timeout: float = 5.0):
        self.mu = np.zeros(3)
        self.P = np.diag([1e-6, 1e-6, 1e-6])
        self.R = np.diag([range_std ** 2, bearing_std ** 2])
        self.trans_noise = trans_noise        # std per metre driven
        self.rot_noise = rot_noise            # std per radian turned
        self.rot_per_trans = rot_per_trans    # heading std per metre driven
        self.min_hits = min_hits
        self.candidate_radius = candidate_radius
        self.candidate_timeout = candidate_timeout
        self.candidates: List[Candidate] = []

    @property
    def num_landmarks(self) -> int:
        return (len(self.mu) - 3) // 2

    def landmark(self, j: int) -> np.ndarray:
        return self.mu[3 + 2 * j: 5 + 2 * j]

    # -- prediction ---------------------------------------------------------
    @staticmethod
    def motion(pose: np.ndarray, u: Sequence[float]) -> np.ndarray:
        x, y, th = pose
        dx, dy, dth = u
        c, s = math.cos(th), math.sin(th)
        return np.array([x + dx * c - dy * s, y + dx * s + dy * c, wrap(th + dth)])

    @staticmethod
    def motion_jacobians(pose: np.ndarray, u: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
        """G = df/d(pose), V = df/du, both at the current estimate."""
        _, _, th = pose
        dx, dy, _ = u
        c, s = math.cos(th), math.sin(th)
        G = np.array([[1.0, 0.0, -dx * s - dy * c],
                      [0.0, 1.0, dx * c - dy * s],
                      [0.0, 0.0, 1.0]])
        V = np.array([[c, -s, 0.0],
                      [s, c, 0.0],
                      [0.0, 0.0, 1.0]])
        return G, V

    def predict(self, u: Sequence[float]) -> None:
        dx, dy, dth = u
        d = math.hypot(dx, dy)
        G, V = self.motion_jacobians(self.mu[:3], u)
        # Odometry noise grows with distance driven and angle turned.
        M = np.diag([(self.trans_noise * d + 1e-4) ** 2,
                     (self.trans_noise * d + 1e-4) ** 2,
                     (self.rot_noise * abs(dth) + self.rot_per_trans * d + 1e-4) ** 2])
        self.mu[:3] = self.motion(self.mu[:3], u)
        # Only the pose rows/columns change: P_rr = G P_rr G^T + V M V^T,
        # P_rm = G P_rm. Landmarks are static.
        P = self.P
        P[:3, :3] = G @ P[:3, :3] @ G.T + V @ M @ V.T
        P[:3, 3:] = G @ P[:3, 3:]
        P[3:, :3] = P[:3, 3:].T

    # -- measurement model ----------------------------------------------------
    def expected(self, j: int) -> Tuple[np.ndarray, np.ndarray]:
        """Predicted measurement h(mu) and its Jacobian H (2 x n) for landmark j."""
        x, y, th = self.mu[:3]
        mx, my = self.landmark(j)
        qx, qy = mx - x, my - y
        q = qx * qx + qy * qy
        r = math.sqrt(q)
        z_hat = np.array([r, wrap(math.atan2(qy, qx) - th)])
        H = np.zeros((2, len(self.mu)))
        H[:, :3] = [[-qx / r, -qy / r, 0.0],
                    [qy / q, -qx / q, -1.0]]
        k = 3 + 2 * j
        H[:, k:k + 2] = [[qx / r, qy / r],
                         [-qy / q, qx / q]]
        return z_hat, H

    def _innovation(self, z, j):
        z_hat, H = self.expected(j)
        innov = np.asarray(z, dtype=float) - z_hat
        innov[1] = wrap(innov[1])
        S = H @ self.P @ H.T + self.R
        return innov, H, S

    def _kalman_update(self, innov, H, S) -> None:
        K = self.P @ H.T @ np.linalg.inv(S)
        self.mu = self.mu + K @ innov
        self.mu[2] = wrap(self.mu[2])
        I_KH = np.eye(len(self.mu)) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T   # Joseph form

    def add_landmark(self, z: Sequence[float]) -> None:
        """Augment the state with a landmark at measurement z = (r, phi)."""
        x, y, th = self.mu[:3]
        r, phi = z
        a = th + phi
        m = np.array([x + r * math.cos(a), y + r * math.sin(a)])
        Gr = np.array([[1.0, 0.0, -r * math.sin(a)],     # dm / d(pose)
                       [0.0, 1.0, r * math.cos(a)]])
        Gz = np.array([[math.cos(a), -r * math.sin(a)],  # dm / dz
                       [math.sin(a), r * math.cos(a)]])
        n = len(self.mu)
        P = np.zeros((n + 2, n + 2))
        P[:n, :n] = self.P
        P[n:, n:] = Gr @ self.P[:3, :3] @ Gr.T + Gz @ self.R @ Gz.T
        P[n:, :n] = Gr @ self.P[:3, :n]
        P[:n, n:] = P[n:, :n].T
        self.mu = np.concatenate([self.mu, m])
        self.P = P

    # -- one scan's worth of landmark observations ------------------------------
    def update(self, observations: Sequence[Tuple[float, float]], t: float = 0.0) -> UpdateStats:
        stats = UpdateStats()
        for z in observations:
            best, best_d2 = None, math.inf
            for j in range(self.num_landmarks):
                innov, H, S = self._innovation(z, j)
                d2 = float(innov @ np.linalg.solve(S, innov))
                if d2 < best_d2:
                    best, best_d2 = (innov, H, S), d2
            if best is not None and best_d2 < CHI2_2DOF_99:
                self._kalman_update(*best)
                stats.associated += 1
                stats.nis.append(best_d2)
            elif best is None or best_d2 > CHI2_2DOF_NEW:
                if self._confirm_candidate(z, t):
                    self.add_landmark(z)
                    stats.new_landmarks += 1
            else:
                stats.rejected += 1               # ambiguous: neither old nor new
        self.candidates = [c for c in self.candidates
                           if t - c.last_seen <= self.candidate_timeout]
        return stats

    def _confirm_candidate(self, z, t) -> bool:
        x, y, th = self.mu[:3]
        r, phi = z
        px, py = x + r * math.cos(th + phi), y + r * math.sin(th + phi)
        for c in self.candidates:
            if math.hypot(px - c.x, py - c.y) < self.candidate_radius:
                c.hits += 1
                c.x += (px - c.x) / c.hits             # running mean
                c.y += (py - c.y) / c.hits
                c.last_seen = t
                if c.hits >= self.min_hits:
                    self.candidates.remove(c)
                    return True
                return False
        self.candidates.append(Candidate(px, py, 1, t))
        return self.min_hits <= 1

    def pose_cov(self) -> np.ndarray:
        return self.P[:3, :3]

    def landmark_cov(self, j: int) -> np.ndarray:
        k = 3 + 2 * j
        return self.P[k:k + 2, k:k + 2]

    def nearest_landmark(self, xy) -> Optional[int]:
        if self.num_landmarks == 0:
            return None
        L = self.mu[3:].reshape(-1, 2)
        return int(np.argmin(((L - np.asarray(xy)) ** 2).sum(axis=1)))
