import numpy as np

from amr_explore.frontiers import (FREE, UNKNOWN, Frontier, assign_all,
                                   assign_frontier, find_frontiers)

OCC = 100


def test_no_frontier_in_fully_known_map():
    data = np.full((10, 10), FREE, dtype=np.int8)
    data[0, :] = OCC
    assert find_frontiers(data, 0.1, (0.0, 0.0)) == []


def test_frontier_between_free_and_unknown():
    # Left half free, right half unknown: one frontier along column 4.
    data = np.full((10, 10), UNKNOWN, dtype=np.int8)
    data[:, :5] = FREE
    fs = find_frontiers(data, 0.1, (1.0, 2.0))
    assert len(fs) == 1
    f = fs[0]
    assert f.size == 10
    assert abs(f.x - (1.0 + 4.5 * 0.1)) < 1e-9          # column 4's centre
    assert 2.0 <= f.y <= 3.0


def test_small_clusters_are_ignored():
    data = np.full((10, 10), FREE, dtype=np.int8)
    data[5, 5] = UNKNOWN                                  # 4 frontier cells
    assert find_frontiers(data, 0.1, (0.0, 0.0)) == []


def test_ring_cluster_goal_is_on_the_ring_not_its_centre():
    data = np.full((21, 21), UNKNOWN, dtype=np.int8)
    yy, xx = np.mgrid[:21, :21]
    data[(yy - 10) ** 2 + (xx - 10) ** 2 <= 36] = FREE    # a disc seen by a 360 scan
    (f,) = find_frontiers(data, 1.0, (0.0, 0.0))
    r, c = int(f.y - 0.5), int(f.x - 0.5)
    assert data[r, c] == FREE
    assert (r - 10) ** 2 + (c - 10) ** 2 > 16             # on the rim


def test_assign_prefers_big_and_near():
    # score = frontier length (size * resolution) - distance
    near_small = Frontier(1.0, 0.0, 10)       # from (0, 0): 0.5 - 1 = -0.5
    far_big = Frontier(10.0, 0.0, 100)        # from (0, 0): 5.0 - 10 = -5.0
    assert assign_frontier((0, 0), [near_small, far_big], 0.05) == near_small
    assert assign_frontier((9, 0), [near_small, far_big], 0.05) == far_big


def test_claimed_and_attempted_frontiers_are_skipped():
    a, b = Frontier(1.0, 0.0, 20), Frontier(5.0, 0.0, 20)
    assert assign_frontier((0, 0), [a, b], 0.05, claimed=[(1.2, 0.0)]) == b
    assert assign_frontier((0, 0), [a, b], 0.05, attempted=[(1.1, 0.0)]) == b
    assert assign_frontier((0, 0), [a], 0.05, claimed=[(1.0, 0.0)]) is None


def test_robots_get_different_frontiers():
    fs = [Frontier(0.0, 3.0, 20), Frontier(0.0, -3.0, 20)]
    goals = assign_all({'robot1': (0.0, 2.0), 'robot2': (0.0, 1.0)}, fs, 0.05)
    assert goals['robot1'] == fs[0]
    assert goals['robot2'] == fs[1]                       # fs[0] is claimed
