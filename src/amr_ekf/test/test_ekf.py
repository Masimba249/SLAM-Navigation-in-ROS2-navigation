import math

import numpy as np

from amr_ekf.ekf_odom_core import OdomEKF
from amr_ekf.ekf_slam_core import EKFSLAM, wrap
from amr_ekf.landmarks import extract_poles


def numeric_jacobian(f, x, eps=1e-6):
    x = np.asarray(x, dtype=float)
    f0 = np.asarray(f(x))
    J = np.zeros((len(f0), len(x)))
    for i in range(len(x)):
        dx = np.zeros_like(x)
        dx[i] = eps
        J[:, i] = (np.asarray(f(x + dx)) - f0) / eps
    return J


# -- EKF odometry ---------------------------------------------------------------

def test_odom_jacobian_matches_numeric():
    ekf = OdomEKF()
    ekf.s = np.array([1.0, -2.0, 0.7, 0.3, -0.4])
    dt = 0.05

    def f(s):
        x, y, th, v, w = s
        return [x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, th + w * dt, v, w]

    np.testing.assert_allclose(ekf.jacobian(dt), numeric_jacobian(f, ekf.s), atol=1e-6)


def test_odom_straight_line():
    ekf = OdomEKF()
    for k in range(101):                       # 10 s at 0.2 m/s
        ekf.update_odom(k * 0.1, 0.2, 0.0)
    assert abs(ekf.s[0] - 2.0) < 0.05
    assert abs(ekf.s[1]) < 1e-6


def test_gyro_corrects_slipping_tracks():
    # The robot really turns at 0.5 rad/s; the track odometry claims 0.6
    # (slip). The fused heading follows the gyro, not the tracks.
    rng = np.random.default_rng(1)
    ekf, odom_only = OdomEKF(), OdomEKF()
    for k in range(201):                       # 10 s
        t = k * 0.05
        ekf.update_odom(t, 0.1, 0.6)
        ekf.update_gyro(t + 0.01, 0.5 + rng.normal(0, 0.02))
        odom_only.update_odom(t, 0.1, 0.6)
    true_heading = wrap(0.5 * 10.0)
    assert abs(wrap(ekf.s[2] - true_heading)) < 0.15
    assert abs(wrap(odom_only.s[2] - true_heading)) > 0.8


# -- EKF-SLAM -------------------------------------------------------------------

def test_motion_jacobians_match_numeric():
    pose, u = np.array([0.5, 1.0, 2.1]), np.array([0.2, 0.05, 0.1])
    G, V = EKFSLAM.motion_jacobians(pose, u)
    np.testing.assert_allclose(G, numeric_jacobian(lambda p: EKFSLAM.motion(p, u), pose), atol=1e-5)
    np.testing.assert_allclose(V, numeric_jacobian(lambda q: EKFSLAM.motion(pose, q), u), atol=1e-5)


def test_measurement_jacobian_matches_numeric():
    slam = EKFSLAM()
    slam.mu = np.array([0.3, -0.2, 0.4, 2.0, 1.5, -1.0, 3.0])
    slam.P = np.eye(7)
    for j in range(2):
        _, H = slam.expected(j)

        def h(mu, j=j):
            s = EKFSLAM()
            s.mu = mu
            z, _ = s.expected(j)
            return z

        np.testing.assert_allclose(H, numeric_jacobian(h, slam.mu), atol=1e-5)


def test_new_landmark_needs_repeated_sightings():
    slam = EKFSLAM(min_hits=3)
    for t in range(2):
        slam.update([(2.0, 0.3)], t=t)
        assert slam.num_landmarks == 0
    slam.update([(2.0, 0.3)], t=2)
    assert slam.num_landmarks == 1
    np.testing.assert_allclose(slam.landmark(0), [2 * math.cos(0.3), 2 * math.sin(0.3)], atol=1e-9)


def simulate(steps=400, seed=0):
    """Drive a loop among 6 landmarks with biased, noisy odometry."""
    rng = np.random.default_rng(seed)
    landmarks = np.array([[3, 0], [3, 3], [0, 4], [-3, 3], [-3, 0], [0, -2]], dtype=float)
    slam = EKFSLAM(min_hits=2)
    truth = np.zeros(3)
    dead = np.zeros(3)
    pos_err_slam, pos_err_dead = [], []
    for k in range(steps):
        u_true = np.array([0.05, 0.0, 2 * math.pi / 200])       # a circle, 2 laps
        # Odometry: 5% scale error on turning (track slip) plus noise.
        u_odom = u_true * [1.0, 1.0, 1.05] + rng.normal(0, [0.002, 0.002, 0.003])
        truth = EKFSLAM.motion(truth, u_true)
        dead = EKFSLAM.motion(dead, u_odom)
        slam.predict(u_odom)
        obs = []
        for m in landmarks:
            q = m - truth[:2]
            r = math.hypot(*q)
            if r < 4.0:
                obs.append((r + rng.normal(0, 0.03),
                            wrap(math.atan2(q[1], q[0]) - truth[2] + rng.normal(0, 0.02))))
        slam.update(obs, t=k * 0.1)
        pos_err_slam.append(math.hypot(*(slam.mu[:2] - truth[:2])))
        pos_err_dead.append(math.hypot(*(dead[:2] - truth[:2])))
    return slam, landmarks, np.array(pos_err_slam), np.array(pos_err_dead)


def test_ekf_slam_beats_dead_reckoning_and_maps_each_landmark_once():
    slam, landmarks, err_slam, err_dead = simulate()
    assert err_dead[-50:].mean() > 0.5               # odometry drifts away
    assert err_slam[-50:].mean() < 0.15              # EKF-SLAM stays put
    assert slam.num_landmarks == len(landmarks)      # no duplicates
    est = slam.mu[3:].reshape(-1, 2)
    for m in landmarks:
        assert np.min(np.hypot(*(est - m).T)) < 0.2


def test_covariance_stays_symmetric_positive_definite():
    slam, *_ = simulate(steps=200)
    np.testing.assert_allclose(slam.P, slam.P.T, atol=1e-9)
    assert np.all(np.linalg.eigvalsh(slam.P) > 0)


# -- pole extraction --------------------------------------------------------------

N = 360
ANGLE_MIN = -math.pi
INC = 2 * math.pi / N


def raycast(circles=(), segments=(), wall=8.0, noise=0.01, seed=0):
    rng = np.random.default_rng(seed)
    r = np.full(N, wall)
    for i in range(N):
        a = ANGLE_MIN + INC * i
        d = np.array([math.cos(a), math.sin(a)])
        for c, rad in circles:
            c = np.asarray(c, dtype=float)
            b = d @ c
            disc = b * b - (c @ c - rad * rad)
            if disc >= 0 and b - math.sqrt(disc) > 0:
                r[i] = min(r[i], b - math.sqrt(disc))
        for p0, p1 in segments:
            p0, e = np.asarray(p0, float), np.asarray(p1, float) - np.asarray(p0, float)
            M = np.array([d, -e]).T
            if abs(np.linalg.det(M)) > 1e-12:
                t, s = np.linalg.solve(M, p0)
                if t > 0 and 0 <= s <= 1:
                    r[i] = min(r[i], t)
    return r + rng.normal(0, noise, N)


def box(cx, cy, w, h):
    c = [(cx - w / 2, cy - h / 2), (cx + w / 2, cy - h / 2),
         (cx + w / 2, cy + h / 2), (cx - w / 2, cy + h / 2)]
    return [(c[i], c[(i + 1) % 4]) for i in range(4)]


def test_pole_is_found_at_its_centre():
    poles = extract_poles(raycast(circles=[((2.0, 1.0), 0.25)]), ANGLE_MIN, INC)
    assert len(poles) == 1
    r, b = poles[0]
    assert math.hypot(r * math.cos(b) - 2.0, r * math.sin(b) - 1.0) < 0.03


def test_robots_pallets_and_walls_are_not_poles():
    scan = raycast(segments=box(1.5, 0.0, 0.23, 0.2) + box(-2.0, 1.0, 0.6, 0.6)
                   + [((-1.0, -3.0), (3.0, -3.0))])
    assert extract_poles(scan, ANGLE_MIN, INC) == []
