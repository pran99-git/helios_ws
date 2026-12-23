"""Lethal costmap cells near the rover, as points the collision monitor can read.

The collision monitor only sees what its sensors see right now. A low object
(under the laser plane) leaves the ZED's view once it is closer than the
camera's 0.3 m depth floor, so the monitor lets the rover drive into it. The
local costmap still holds the object, so its lethal cells are handed to the
monitor as one more source.
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

LETHAL = 100  # nav_msgs/OccupancyGrid value of a lethal cell (inflation is 1-99)


def lethal_points(
    data: Sequence[int],
    width: int,
    resolution: float,
    origin: tuple[float, float],
    robot: tuple[float, float],
    radius: float,
) -> np.ndarray:
    """Points covering each lethal cell within a radius of the robot.

    Each cell becomes a 3x3 patch reaching nearly to its edges, so a single
    cell clears the collision monitor's min_points and contact is predicted
    at the cell's edge, which a 0.20-cell patch missed on a curving approach.

    Args:
        data: Row-major occupancy values, as in OccupancyGrid.data.
        width: Cells per row.
        resolution: Metres per cell.
        origin: Grid corner (x, y) in the grid's frame, metres; rotation is
            assumed zero, as in a rolling costmap.
        robot: Robot (x, y) in the grid's frame, metres.
        radius: Keep cells whose centre is within this distance, metres.

    Returns:
        An (N, 2) float32 array of (x, y) points in the grid's frame.
    """
    grid = np.asarray(data, dtype=np.int16).reshape(-1, width)
    rows, cols = np.nonzero(grid == LETHAL)
    # Cell (row, col) covers [origin + col*res, origin + (col+1)*res); use its centre.
    xs = origin[0] + (cols + 0.5) * resolution
    ys = origin[1] + (rows + 0.5) * resolution
    near = np.hypot(xs - robot[0], ys - robot[1]) <= radius
    centres = np.column_stack((xs[near], ys[near]))
    steps = np.array([-0.45, 0.0, 0.45]) * resolution
    offsets = np.array([(dx, dy) for dx in steps for dy in steps])
    return (centres[:, None, :] + offsets[None, :, :]).reshape(-1, 2).astype(np.float32)
