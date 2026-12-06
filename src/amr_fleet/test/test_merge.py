import math

import numpy as np

from amr_fleet.merge import GridLayer, compose, merge

FREE, OCC, UNK = 0, 100, -1


def grid(h, w, fill=FREE):
    return np.full((h, w), fill, dtype=np.int8)


def test_empty_input_gives_none():
    assert merge([]) is None


def test_single_layer_round_trips():
    data = grid(4, 6)
    data[1, 2] = OCC
    data[3, 5] = UNK
    out = merge([GridLayer(data, 0.5, (1.0, -2.0, 0.0))])
    assert out.origin == (1.0, -2.0)
    assert out.data.shape == (4, 6)
    np.testing.assert_array_equal(out.data, data)


def test_offset_layers_are_placed_side_by_side():
    left = GridLayer(grid(2, 2, FREE), 1.0, (0.0, 0.0, 0.0))
    right = GridLayer(grid(2, 2, OCC), 1.0, (3.0, 0.0, 0.0))
    out = merge([left, right])
    assert out.data.shape == (2, 5)
    np.testing.assert_array_equal(out.data[:, :2], FREE)
    np.testing.assert_array_equal(out.data[:, 2], UNK)      # the gap
    np.testing.assert_array_equal(out.data[:, 3:], OCC)


def test_known_beats_unknown_and_occupied_beats_free():
    a = grid(1, 3, UNK)
    a[0, 1] = FREE
    b = grid(1, 3, FREE)
    b[0, 1] = OCC
    b[0, 2] = UNK
    out = merge([GridLayer(a, 1.0, (0, 0, 0)), GridLayer(b, 1.0, (0, 0, 0))])
    np.testing.assert_array_equal(out.data[0], [FREE, OCC, UNK])


def test_rotated_layer_lands_in_the_right_place():
    # A robot docked at (0, 0) facing +y: its map's +x is the fleet's +y.
    data = grid(1, 4, FREE)
    data[0, 3] = OCC                      # 3.5 m ahead of the robot
    out = merge([GridLayer(data, 1.0, (1.0, 0.0, math.pi / 2))])
    # Rotated, the strip runs along +y from x = 0 .. 1.
    assert out.data.shape == (4, 1)
    np.testing.assert_array_equal(out.data[:, 0], [FREE, FREE, FREE, OCC])


def test_compose():
    x, y, th = compose((1.0, 2.0, math.pi / 2), (1.0, 0.0, 0.1))
    assert math.isclose(x, 1.0, abs_tol=1e-12)
    assert math.isclose(y, 3.0)
    assert math.isclose(th, math.pi / 2 + 0.1)
