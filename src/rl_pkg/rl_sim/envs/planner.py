"""Plans the global route the policy is trained to follow.

On the rover this job belongs to Nav2's Smac planner. The simulator needs its
own, because the policy is rewarded for progress ALONG a route and there is no
route without a planner.

Dijkstra over the occupancy grid, on cells that clear the footprint. Grid
graphs are built once per layout and cached, so a reset only pays for the
search itself.
"""

from __future__ import annotations

import math

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from envs.occupancy import OccupancyGrid
from envs.route import Pose2D

#: 8-connected neighbour offsets with their edge costs in cells. Diagonals
#: cost sqrt(2) so the route does not prefer staircases to straight lines.
_NEIGHBOURS: tuple[tuple[int, int, float], ...] = (
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, np.sqrt(2.0)),
    (-1, 1, np.sqrt(2.0)),
    (1, -1, np.sqrt(2.0)),
    (1, 1, np.sqrt(2.0)),
)


class GridPlanner:
    """Shortest paths over one layout's traversable cells."""

    def __init__(self, grid: OccupancyGrid, clearance: float) -> None:
        """Build the traversability mask and the grid graph.

        Args:
            grid: The layout to plan over.
            clearance: Distance the rover's centre must keep from any
                occupied cell, in metres. Pass the footprint's circumscribed
                radius so the route fits the body, not just its centre.
        """
        self._grid = grid
        rows, cols = grid.shape
        # Padded so the array border reads as wall; see OccupancyGrid for why.
        padded = np.pad(grid.occupied, 1, constant_values=True)
        distance = np.asarray(distance_transform_edt(~padded))[1:-1, 1:-1]
        clear = distance * grid.resolution >= clearance

        # Keep only the LARGEST connected component. At a realistic clearance
        # the clear cells break into pockets the rover cannot drive between,
        # and sampling a start and a goal in different pockets makes an
        # unplannable episode. 8-connectivity matches the planner's own
        # neighbour set, so anything reachable on the graph is in here.
        components, count = label(clear, structure=np.ones((3, 3), dtype=int))
        if count:
            sizes = np.bincount(components.ravel())
            sizes[0] = 0
            self._free = components == int(np.argmax(sizes))
        else:
            self._free = clear

        index = -np.ones((rows, cols), dtype=np.int64)
        free_rc = np.argwhere(self._free)
        index[self._free] = np.arange(len(free_rc))
        self._index = index
        self._cells = free_rc
        self._n = len(free_rc)
        # World coordinates of every traversable cell, vectorised once.
        # to_world in a loop per lookup cost 85 ms a plan on the lab map.
        self._world = np.column_stack(
            (
                grid.origin[0] + free_rc[:, 1] * grid.resolution,
                grid.origin[1] + (rows - 1 - free_rc[:, 0]) * grid.resolution,
            )
        )

        rows_i: list[np.ndarray] = []
        cols_i: list[np.ndarray] = []
        costs: list[np.ndarray] = []
        for dr, dc, cost in _NEIGHBOURS:
            source = index[
                max(0, -dr) : rows - max(0, dr), max(0, -dc) : cols - max(0, dc)
            ]
            target = index[
                max(0, dr) : rows - max(0, -dr), max(0, dc) : cols - max(0, -dc)
            ]
            both = (source >= 0) & (target >= 0)
            rows_i.append(source[both])
            cols_i.append(target[both])
            costs.append(np.full(int(both.sum()), cost * grid.resolution))

        self._graph = coo_matrix(
            (
                np.concatenate(costs),
                (np.concatenate(rows_i), np.concatenate(cols_i)),
            ),
            shape=(self._n, self._n),
        ).tocsr()
        # The last search tree, keyed by its goal node. Every route to one
        # goal reads off the same tree, so replanning from a new start costs
        # a walk back to the goal instead of another Dijkstra.
        self._tree: tuple[int, np.ndarray] | None = None

    @property
    def traversable(self) -> np.ndarray:
        """Boolean grid of cells the rover can occupy AND reach."""
        return self._free

    @property
    def free_world(self) -> np.ndarray:
        """World (x, y) of every reachable cell, for sampling poses.

        Drawing starts and goals from here rather than from raw clearance
        guarantees a route exists between any two of them.
        """
        return self._world

    def _nearest_node(self, point: np.ndarray) -> int:
        """Index of the traversable cell closest to a world position."""
        if self._n == 0:
            raise RuntimeError("no traversable cells in this layout")
        return int(np.argmin(np.linalg.norm(self._world - point[:2], axis=1)))

    def plan(self, start: np.ndarray, goal: np.ndarray) -> list[Pose2D]:
        """Shortest traversable route between two world positions.

        Args:
            start: Start as (x, y) in metres.
            goal: Goal as (x, y) in metres.

        Returns:
            The route as world-frame poses, start first. A two-point straight
            line when start and goal share a cell.

        Raises:
            RuntimeError: If no route exists, which means the goal is walled
                off from the start.
        """
        source = self._nearest_node(goal)
        target = self._nearest_node(start)
        if source == target:
            return [
                Pose2D(float(start[0]), float(start[1]), 0.0),
                Pose2D(float(goal[0]), float(goal[1]), 0.0),
            ]

        # Searched FROM the goal, so predecessors point along the direction of
        # travel and the route is read off by walking from the start.
        if self._tree is None or self._tree[0] != source:
            _, tree = dijkstra(
                self._graph, directed=False, indices=source, return_predecessors=True
            )
            self._tree = (source, tree)
        predecessors = self._tree[1]
        if predecessors[target] < 0:
            raise RuntimeError("goal is unreachable from the start")

        poses = [Pose2D(float(start[0]), float(start[1]), 0.0)]
        node = target
        while node != source:
            r, c = self._cells[node]
            poses.append(Pose2D(*self._grid.to_world(int(r), int(c)), 0.0))
            node = predecessors[node]
            if node < 0:  # pragma: no cover - guarded by the check above
                raise RuntimeError("route trace broke")
        poses.append(Pose2D(float(goal[0]), float(goal[1]), 0.0))
        return _thin(poses)


def _within(poses: list[Pose2D], first: int, last: int, tolerance: float) -> bool:
    """Whether every point between two indices lies on the line joining them.

    Args:
        poses: The dense route.
        first: Index of the line's start.
        last: Index of the line's end.
        tolerance: Largest perpendicular deviation allowed, metres.

    Returns:
        True when the span can be replaced by a single straight segment.
    """
    ax, ay = poses[first].x, poses[first].y
    sx, sy = poses[last].x - ax, poses[last].y - ay
    length = math.hypot(sx, sy)
    if length < 1e-9:
        return True
    for k in range(first + 1, last):
        ox, oy = poses[k].x - ax, poses[k].y - ay
        # Perpendicular distance is the 2D cross product over the span.
        if abs(sx * oy - sy * ox) / length > tolerance:
            return False
    return True


def _thin(poses: list[Pose2D], tolerance: float = 0.02) -> list[Pose2D]:
    """Drop points that lie on the straight line between their neighbours.

    A cell-by-cell route carries a vertex every 5 cm, which makes projection
    and arc length needlessly expensive and tells the policy nothing extra.

    Each kept point anchors a span that is extended as far as it can go
    while EVERY intermediate point stays within tolerance of the straight
    line across it. Comparing only against the next dense neighbour instead
    is not enough: adjacent cells are 5 cm apart, so the deviation never
    reaches the tolerance and the whole route collapses to its endpoints. It
    did exactly that, turning an 88 vertex, 5.63 m path around obstacles
    into a 2 vertex straight line through them.

    Args:
        poses: The dense route.
        tolerance: Largest perpendicular deviation to treat as collinear,
            in metres. It comes straight off the route's clearance, since a
            straightened segment cuts the corner by up to this much.

    Returns:
        The route with interior collinear points removed. Ends are kept.
    """
    if len(poses) <= 2:
        return poses
    out = [poses[0]]
    anchor = 0
    while anchor < len(poses) - 1:
        furthest = anchor + 1
        for candidate in range(anchor + 2, len(poses)):
            if _within(poses, anchor, candidate, tolerance):
                furthest = candidate
            else:
                break
        out.append(poses[furthest])
        anchor = furthest
    return out
