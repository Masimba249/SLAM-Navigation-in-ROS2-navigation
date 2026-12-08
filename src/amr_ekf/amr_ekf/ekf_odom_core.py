"""EKF for odometry: fuses track odometry and an IMU gyro (no ROS needed).

State   s = [x, y, theta, v, omega]
        position and heading in the odom frame, body forward speed and yaw rate.

Process model (nonlinear, constant velocity, unicycle):
        x'     = x + v cos(theta) dt
        y'     = y + v sin(theta) dt
        theta' = theta + omega dt
        v'     = v            (+ acceleration noise)
        omega' = omega        (+ angular acceleration noise)

The EKF propagates the covariance with the Jacobian F = df/ds evaluated at
the current estimate - the first-order Taylor expansion that lets the Kalman
filter handle the cos/sin of the heading.

Measurements are linear in the state:
        track odometry twist  z = [v, omega]
        IMU gyro              z = omega

Why fuse: track odometry is computed from belt speeds, so it is wrong
whenever the tracks slip (turning on skid-steer, pushing against an
obstacle). The gyro measures the body's real rotation. Giving the gyro the
smaller variance lets it dominate the heading, the source of most dead
reckoning error.
"""
from __future__ import annotations

import math

import numpy as np

X, Y, TH, V, W = range(5)


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class OdomEKF:
    def __init__(self, accel_std: float = 0.5, alpha_std: float = 2.0,
                 odom_v_std: float = 0.02, odom_w_std: float = 0.10,
                 gyro_w_std: float = 0.02):
        self.s = np.zeros(5)
        self.P = np.diag([1e-6, 1e-6, 1e-6, 1e-2, 1e-2])
        self.accel_std = accel_std        # process noise on v (m/s^2)
        self.alpha_std = alpha_std        # process noise on omega (rad/s^2)
        self.R_odom = np.diag([odom_v_std ** 2, odom_w_std ** 2])
        self.R_gyro = np.array([[gyro_w_std ** 2]])
        self.t = None                     # time of the estimate (s)

    # -- prediction ---------------------------------------------------------
    def jacobian(self, dt: float) -> np.ndarray:
        """F = df/ds at the current estimate."""
        _, _, th, v, _ = self.s
        F = np.eye(5)
        F[X, TH] = -v * math.sin(th) * dt
        F[X, V] = math.cos(th) * dt
        F[Y, TH] = v * math.cos(th) * dt
        F[Y, V] = math.sin(th) * dt
        F[TH, W] = dt
        return F

    def predict(self, t: float) -> None:
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0.0:
            return                         # late measurement: update in place
        F = self.jacobian(dt)              # linearize BEFORE moving the state
        x, y, th, v, w = self.s
        self.s = np.array([x + v * math.cos(th) * dt,
                           y + v * math.sin(th) * dt,
                           wrap(th + w * dt), v, w])
        # Velocities are random walks driven by acceleration noise; that noise
        # also reaches the pose through the dt terms.
        Q = np.zeros((5, 5))
        Q[V, V] = (self.accel_std * dt) ** 2
        Q[W, W] = (self.alpha_std * dt) ** 2
        self.P = F @ self.P @ F.T + Q
        self.t = t

    # -- updates --------------------------------------------------------------
    def _update(self, z: np.ndarray, H: np.ndarray, R: np.ndarray) -> None:
        y = z - H @ self.s                              # innovation
        S = H @ self.P @ H.T + R                        # innovation covariance
        K = self.P @ H.T @ np.linalg.inv(S)             # Kalman gain
        self.s = self.s + K @ y
        self.s[TH] = wrap(self.s[TH])
        I_KH = np.eye(5) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T   # Joseph form: stays PSD

    def update_odom(self, t: float, v: float, w: float) -> None:
        self.predict(t)
        H = np.zeros((2, 5))
        H[0, V] = 1.0
        H[1, W] = 1.0
        self._update(np.array([v, w]), H, self.R_odom)

    def update_gyro(self, t: float, w: float) -> None:
        self.predict(t)
        H = np.zeros((1, 5))
        H[0, W] = 1.0
        self._update(np.array([w]), H, self.R_gyro)
