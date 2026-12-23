"""Tests for picking lethal costmap cells near the robot."""

import numpy as np
from costmap_obstacles.grid_points import LETHAL, lethal_points


def test_keeps_only_lethal_cells_within_radius() -> None:
    # 4x3 grid, 1 m cells, origin (-2, -1): lethal at (col 0,row 0), (col 3,row 2);
    # an inflated cell (99) at (col 2,row 1) must be ignored.
    data = [0] * 12
    data[0] = LETHAL  # centre (-1.5, -0.5)
    data[2 * 4 + 3] = LETHAL  # centre (1.5, 1.5)
    data[1 * 4 + 2] = 99
    pts = lethal_points(data, 4, 1.0, (-2.0, -1.0), (-1.0, 0.0), 1.0)
    # One cell -> a 3x3 patch spanning 0.45 cell either side of (-1.5, -0.5).
    assert pts.shape == (9, 2)
    assert np.allclose(pts.min(axis=0), [-1.95, -0.95])
    assert np.allclose(pts.max(axis=0), [-1.05, -0.05])


def test_empty_grid_gives_no_points() -> None:
    assert lethal_points([0] * 9, 3, 0.05, (0.0, 0.0), (0.0, 0.0), 2.0).shape == (0, 2)
