"""Chooses which frontier to explore while the target is out of view.

Frontiers come from the classical detector, which only reports openings with
room for the rover. The reasoner's exploration point, turned into a heading,
only ranks them: it can never send the rover somewhere the detector did not
offer. No ROS imports.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from rl_bridge.poses import wrap_angle


@dataclass(frozen=True)
class Frontier:
    """A boundary between mapped free space and unknown space.

    Attributes:
        x: Map-frame x of the reachable pose at the opening, metres.
        y: Map-frame y, metres.
        yaw: Heading facing into the unknown, radians.
        edge: Length of the opening, metres; 0 when not reported.
    """

    x: float
    y: float
    yaw: float
    edge: float = 0.0


def choose_frontier(
    robot_x: float,
    robot_y: float,
    frontiers: list[Frontier],
    hint_yaw: float | None,
    max_error: float,
    min_range: float,
) -> tuple[Frontier | None, str]:
    """Picks the frontier to drive to next.

    With a hint, the frontier whose bearing from the robot is closest to the
    hinted heading wins, if within max_error. Otherwise, or without a hint,
    the widest opening wins, as the detector already ranks them.

    Args:
        robot_x: Robot map-frame x, metres.
        robot_y: Robot map-frame y, metres.
        frontiers: Candidates from the detector.
        hint_yaw: Heading the reasoner pointed along, radians, or None.
        max_error: Largest bearing difference a hint may bridge, radians.
        min_range: Frontiers nearer than this are where the rover already is.

    Returns:
        The chosen frontier, or None if none is far enough away, and how it
        was chosen.
    """
    far = [
        f for f in frontiers if math.hypot(f.x - robot_x, f.y - robot_y) >= min_range
    ]
    if not far:
        return None, "no frontier left"
    if hint_yaw is not None:

        def error(f: Frontier) -> float:
            return abs(wrap_angle(math.atan2(f.y - robot_y, f.x - robot_x) - hint_yaw))

        best = min(far, key=error)
        if error(best) <= max_error:
            return best, "frontier along the reasoner's heading"
    return max(far, key=lambda f: f.edge), "widest frontier"


@dataclass
class Commitment:
    """Stays with one frontier until it is reached, mapped away, or too old.

    Re-choosing on every decision would bounce the rover between two
    similar openings without reaching either.

    Attributes:
        arrival_radius: Metres from the frontier that count as reached.
        match_radius: Metres a frontier may drift between detections and
            still count as the same one.
        timeout: Seconds before giving up on the frontier.
        rejection_time: Seconds a frontier given up on stays unavailable, so
            the widest-frontier fallback does not pick the same stuck one
            again at once.
    """

    arrival_radius: float
    match_radius: float
    timeout: float
    rejection_time: float
    goal: Frontier | None = None
    since: float = 0.0
    rejected: list[tuple[float, float, float]] = field(default_factory=list)

    def commit(self, frontier: Frontier, now: float) -> None:
        """Starts pursuing a frontier."""
        self.goal, self.since = frontier, now

    def reset(self) -> None:
        """Forgets the current frontier and every rejection."""
        self.goal = None
        self.rejected.clear()

    def release(self) -> None:
        """Stops pursuing the current frontier."""
        self.goal = None

    def reject(self, now: float) -> None:
        """Gives up on the current frontier and keeps it unavailable a while."""
        if self.goal is not None:
            self.rejected.append((self.goal.x, self.goal.y, now + self.rejection_time))
        self.goal = None

    def holds(
        self, robot_x: float, robot_y: float, frontiers: list[Frontier], now: float
    ) -> bool:
        """Whether to keep pursuing the current frontier."""
        g = self.goal
        if g is None:
            return False
        reached = math.hypot(g.x - robot_x, g.y - robot_y) <= self.arrival_radius
        present = any(
            math.hypot(f.x - g.x, f.y - g.y) <= self.match_radius for f in frontiers
        )
        timed_out = now - self.since > self.timeout
        if timed_out:
            self.reject(now)
            return False
        if reached or not present:
            self.goal = None
            return False
        return True

    def available(self, frontiers: list[Frontier], now: float) -> list[Frontier]:
        """The frontiers not near one recently given up on."""
        self.rejected = [r for r in self.rejected if r[2] > now]
        return [
            f
            for f in frontiers
            if all(
                math.hypot(f.x - x, f.y - y) > self.match_radius
                for x, y, _ in self.rejected
            )
        ]
