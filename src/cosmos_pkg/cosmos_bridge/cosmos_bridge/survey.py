"""Spots to visit on a saved map, where frontiers no longer exist. No ROS imports.

A saved map has no unknown edges left, so "explore" instead visits spots spread
over the free space the rover can reach, letting the camera see each area.
"""

from __future__ import annotations

import cv2
import numpy as np

FREE_MAX = 25  # occupancy %, at or below which a cell counts as free


def _room(grid: np.ndarray, resolution: float) -> np.ndarray:
    """Metres from each cell to the nearest occupied or unknown one; 0 if not free."""
    free = ((grid >= 0) & (grid <= FREE_MAX)).astype(np.uint8)
    return cv2.distanceTransform(free, cv2.DIST_L2, 5) * resolution


def open_spot(
    grid: np.ndarray,
    resolution: float,
    origin: tuple[float, float],
    point: tuple[float, float],
    clearance: float,
    reach: float,
) -> tuple[float, float] | None:
    """The cell nearest `point` with room for the rover, within `reach`.

    A goal beside furniture or in a corner can fall where the planner refuses
    it; the nearest roomy cell is the same place for the camera.

    Returns:
        Map-frame (x, y), metres, or None if no cell within reach has room.
    """
    rows, cols = np.nonzero(_room(grid, resolution) >= clearance)
    if rows.size == 0:
        return None
    xs = origin[0] + (cols + 0.5) * resolution
    ys = origin[1] + (rows + 0.5) * resolution
    d2 = (xs - point[0]) ** 2 + (ys - point[1]) ** 2
    best = int(np.argmin(d2))
    if d2[best] > reach**2:
        return None
    return float(xs[best]), float(ys[best])


def survey_points(
    grid: np.ndarray,
    resolution: float,
    origin: tuple[float, float],
    robot: tuple[float, float],
    spacing: float,
    clearance: float,
) -> list[tuple[float, float]]:
    """Spots spread over the free space connected to the robot.

    Args:
        grid: Occupancy values, rows along y, as in nav_msgs/OccupancyGrid
            (-1 unknown, 0-100 occupied %).
        resolution: Metres per cell.
        origin: Map-frame (x, y) of cell (0, 0), metres.
        robot: Map-frame (x, y) of the robot, metres.
        spacing: Distance between neighbouring spots, metres.
        clearance: Smallest distance from a spot to anything not free, metres.

    Returns:
        Map-frame (x, y) spots, in no particular order; empty if the robot is
        off the map.
    """
    open_ = (_room(grid, resolution) >= clearance).astype(np.uint8)
    _, labels = cv2.connectedComponents(open_)
    rows, cols = np.nonzero(open_)
    if rows.size == 0:
        return []
    col = (robot[0] - origin[0]) / resolution
    row = (robot[1] - origin[1]) / resolution
    if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]):
        return []
    # The robot may stand nearer a wall than the clearance, so it joins the
    # region of the nearest open cell.
    nearest = int(np.argmin((rows - row) ** 2 + (cols - col) ** 2))
    region = labels == labels[rows[nearest], cols[nearest]]
    step = max(1, round(spacing / resolution))
    lattice = np.zeros_like(region)
    lattice[step // 2 :: step, step // 2 :: step] = True
    r, c = np.nonzero(region & lattice)
    return [
        (origin[0] + (ci + 0.5) * resolution, origin[1] + (ri + 0.5) * resolution)
        for ri, ci in zip(r.tolist(), c.tolist())
    ]
