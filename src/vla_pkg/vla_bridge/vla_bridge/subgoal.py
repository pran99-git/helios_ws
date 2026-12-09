"""Walk a global route, handing the policy a carrot it can actually reach.

The policy predicts about one metre per chunk and holds no map, so a distant
goal makes it drive at the bearing until an obstacle stops it. Giving it a
point a short way along a planned route turns every request into the short-goal
case it handles well, and leaves route choice to the planner.

The route geometry itself (projection, carrot, remaining) is `rl_bridge.routes`;
this module holds what only the walker needs: turn-first maths and progress.
No ROS imports, testable without a ROS context.
"""

from __future__ import annotations

import math
from typing import Final

from rl_bridge.poses import Pose2D, wrap_angle

#: Carrot bearing beyond which the policy cannot be used, radians.
#:
#: The policy only ever proposes forward motion, so a carrot behind the rover
#: produces a chunk pointing the wrong way. RotationShimController cannot
#: rescue that: it sits DOWNSTREAM of the policy and aligns to the chunk, which
#: already reads as straight ahead, so the real heading error is never seen.
#: Above this the walker must turn the rover itself.
DEFAULT_TURN_FIRST: Final[float] = 0.90

#: Forward speed paired with a turn-first rotation, m/s.
#:
#: A pure spin is invisible to slam_toolbox, whose `shouldProcessScan` gates on
#: translation alone, so the yaw error accumulated during one arrives as a lurch
#: when driving resumes. A slow arc keeps scans processing.
DEFAULT_TURN_VX: Final[float] = 0.10


def bearing_to(robot: Pose2D, target: Pose2D) -> float:
    """Signed angle from the robot's heading to the direction OF the target.

    Distinct from `heading_error`, which compares orientations. This is "which
    way must I turn to point at it", which is what decides whether the policy
    can be used at all.
    """
    return wrap_angle(math.atan2(target.y - robot.y, target.x - robot.x) - robot.yaw)


def turn_in_place(
    bearing: float, max_rate: float, max_accel: float, current_rate: float, dt: float
) -> float:
    """Yaw rate to turn toward `bearing`, decelerating so it does not overshoot.

    Ramps down inside the stopping distance `w^2 / 2a`, because a constant-rate
    turn overshoots by exactly that much and then has to come back.
    """
    if max_rate <= 0.0 or max_accel <= 0.0 or dt <= 0.0:
        raise ValueError("max_rate, max_accel and dt must be positive")
    # Fastest rate from which the remaining angle can still be stopped in.
    feasible = math.sqrt(2.0 * max_accel * abs(bearing))
    target = math.copysign(min(max_rate, feasible), bearing)
    # Respect the acceleration limit from whatever we are doing now.
    step = max_accel * dt
    return max(current_rate - step, min(current_rate + step, target))


def turn_arc_speed(bearing: float, max_speed: float) -> float:
    """Forward speed to pair with a turn, so the mapper still sees translation.

    Scaled by `max(0, cos(bearing))`: full speed once aligned, tapering to zero
    at 90 degrees and staying there beyond it. The rover therefore translates
    only once it substantially faces where it is going, never into the space
    behind it, and hands over to the policy already rolling rather than stopped.

    Args:
        bearing: Signed angle to the target, radians.
        max_speed: Speed commanded when perfectly aligned, m/s.

    Returns:
        Forward speed in m/s, never negative.

    Raises:
        ValueError: If `max_speed` is negative.
    """
    if max_speed < 0.0:
        raise ValueError("max_speed must not be negative")
    return max_speed * max(0.0, math.cos(bearing))


class ProgressMonitor:
    """Detects a rover that has stopped advancing TOWARD the goal.

    Distance travelled is the wrong test: a rover circling or hunting covers
    ground without getting closer. Arc length travelled is also wrong, because
    a route replanned from the rover's live pose restarts its arc at zero, so a
    rover making perfect progress would look stalled. Distance still to run is
    anchored at the goal, so it survives replanning and only falls on real
    progress.
    """

    def __init__(self, min_progress: float, window: float) -> None:
        if min_progress <= 0.0 or window <= 0.0:
            raise ValueError("min_progress and window must be positive")
        self._min = min_progress
        self._window = window
        self._best: float | None = None
        self._since: float | None = None

    def update(self, remaining: float, now: float) -> None:
        """Record progress. Call once per cycle with the distance still to run."""
        if self._best is None or remaining < self._best - self._min:
            self._best = remaining
            self._since = now

    def stuck(self, now: float) -> bool:
        """True once `window` seconds have passed with no real advance."""
        if self._since is None:
            return False
        return now - self._since >= self._window

    def reset(self) -> None:
        """Clear state, on a new route or a new goal."""
        self._best = None
        self._since = None
