"""Decides who drives toward a goal: the RL policy, Nav2, or nobody.

The chain is fixed: the RL policy first, Nav2 when the policy fails, and a
stop when Nav2 fails too. A failed controller is not trusted again for the
same goal. Nothing here depends on ROS; the node turns the returned
commands into messages and actions.
"""

import math
from dataclasses import dataclass, field
from enum import Enum

# rl_bridge status words that mean the policy cannot drive right now. Each is
# a fault that only counts after it has persisted for fault_hold seconds,
# so a single late scan does not demote the policy.
RL_FAULTS = (
    "scan stale",
    "odometry stale",
    "pose unavailable",
    "no route",
    "planner unavailable",
    "non-finite command",
)


class Mode(Enum):
    """Who is driving."""

    IDLE = "idle"
    RL = "rl"
    NAV2 = "nav2"
    WAITING = "waiting"  # Nav2 gave up; asking again after retry_period
    STOPPED = "stopped"  # out of options for this goal
    DONE = "done"


class Command(Enum):
    """What the node must do after a call."""

    SEND_RL = "send_rl"
    CANCEL_RL = "cancel_rl"
    SEND_NAV2 = "send_nav2"
    CANCEL_NAV2 = "cancel_nav2"


@dataclass(frozen=True)
class Limits:
    """Thresholds for declaring a controller failed.

    Attributes:
        status_timeout: Seconds without an rl_bridge status before it counts as dead.
        fault_hold: Seconds an rl_bridge fault must persist to count.
        progress_window: Seconds over which the distance to the goal must shrink
            while the RL policy drives.
        nav2_progress_window: The same for Nav2, longer because its own
            recoveries (spin, back up, wait) legitimately pause progress.
        min_progress: Metres the distance must shrink by within the window.
        goal_tolerance: Metres from the goal that count as arrived.
        same_goal_radius: A new goal this close to the current one is an update
            of the same mission, not a new one.
        retry_period: Seconds to wait before asking Nav2 again after it gave up.
        max_nav2_attempts: Nav2 attempts per goal; 0 means keep trying.
    """

    status_timeout: float = 3.0
    fault_hold: float = 2.0
    progress_window: float = 15.0
    nav2_progress_window: float = 30.0
    min_progress: float = 0.3
    goal_tolerance: float = 0.3
    same_goal_radius: float = 1.0
    retry_period: float = 10.0
    max_nav2_attempts: int = 0


@dataclass
class ProgressTracker:
    """Detects when the distance to the goal stops shrinking.

    Keeps the best distance seen and when it was last improved by
    min_progress. If no such improvement happens within the window, the
    controller is making no progress.
    """

    window: float
    min_progress: float
    best: float = math.inf
    since: float = 0.0

    def reset(self, now: float, window: float) -> None:
        """Starts a fresh window of the given length in seconds."""
        self.window = window
        self.best = math.inf
        self.since = now

    def stalled(self, distance: float, now: float) -> bool:
        """Records a distance and reports whether progress has stalled."""
        if distance <= self.best - self.min_progress or math.isinf(self.best):
            self.best = distance
            self.since = now
            return False
        return now - self.since > self.window


@dataclass
class Supervisor:
    """The RL -> Nav2 -> stop state machine."""

    limits: Limits
    mode: Mode = Mode.IDLE
    goal: tuple[float, float] | None = None
    reason: str = ""
    reached: tuple[float, float] | None = None  # goal last arrived at, until the next
    nav2_attempts: int = 0
    rl_status: str = ""
    rl_status_at: float = -math.inf
    fault: str = ""
    fault_since: float = 0.0
    waiting_since: float = 0.0
    progress: ProgressTracker = field(init=False)

    def __post_init__(self) -> None:
        self.progress = ProgressTracker(
            self.limits.progress_window, self.limits.min_progress
        )

    def rl_alive(self, now: float) -> bool:
        """Whether rl_bridge has reported recently."""
        return now - self.rl_status_at <= self.limits.status_timeout

    def on_rl_status(self, text: str, now: float) -> None:
        """Records an rl_bridge status line."""
        self.rl_status = text
        self.rl_status_at = now
        word = next((f for f in RL_FAULTS if text.startswith(f)), "")
        if word != self.fault:
            self.fault = word
            self.fault_since = now

    def on_goal(self, x: float, y: float, now: float) -> list[Command]:
        """Accepts a goal; a non-finite position cancels the current one."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return self._stand_down(Mode.IDLE, "cancelled")
        if self._refines(x, y):
            # Same mission, refined: steer whoever is driving, keep state.
            self.goal = (x, y)
            return {Mode.RL: [Command.SEND_RL], Mode.NAV2: [Command.SEND_NAV2]}.get(
                self.mode, []
            )
        cancel = self._cancel_active()
        self.goal = (x, y)
        self.reached = None
        self.nav2_attempts = 0
        self.progress.reset(now, self.limits.progress_window)
        if self.rl_alive(now):
            self.mode, self.reason = Mode.RL, "rl driving"
            return cancel + [Command.SEND_RL]
        return cancel + self._to_nav2(now, "rl_bridge not running")

    def on_nav2_result(self, succeeded: bool, now: float) -> list[Command]:
        """Handles the end of a Nav2 attempt."""
        if self.mode != Mode.NAV2:
            return []
        # Nav2 has already finished this attempt, so there is nothing to cancel.
        if succeeded:
            self.reached = self.goal
            self.mode, self.reason, self.goal = Mode.DONE, "nav2 reached the goal", None
            return []
        return self._wait_for_retry(now, "nav2 failed")

    def tick(self, distance: float | None, now: float) -> list[Command]:
        """Checks the active controller; distance is to the goal, None if unknown."""
        if self.mode == Mode.RL:
            return self._check_rl(distance, now)
        if self.mode == Mode.NAV2:
            return self._check_nav2(distance, now)
        if (
            self.mode == Mode.WAITING
            and now - self.waiting_since >= self.limits.retry_period
        ):
            return self._to_nav2(now, "retrying nav2")
        return []

    def _check_rl(self, distance: float | None, now: float) -> list[Command]:
        if distance is not None and distance <= self.limits.goal_tolerance:
            return self._stand_down(Mode.DONE, "rl reached the goal")
        failure = ""
        if not self.rl_alive(now):
            failure = "rl_bridge silent"
        elif self.fault and now - self.fault_since >= self.limits.fault_hold:
            failure = f"rl fault: {self.fault}"
        elif distance is not None and self.progress.stalled(distance, now):
            failure = f"rl made under {self.limits.min_progress:.1f} m progress in {self.limits.progress_window:.0f} s"
        if not failure:
            return []
        return [Command.CANCEL_RL] + self._to_nav2(now, failure)

    def _check_nav2(self, distance: float | None, now: float) -> list[Command]:
        # Nav2 can hold a goal indefinitely without moving, for example beside
        # a goal its goal checker never accepts, so a stall counts as a failed
        # attempt even though Nav2 has not reported one.
        if distance is None or not self.progress.stalled(distance, now):
            return []
        why = f"nav2 made under {self.limits.min_progress:.1f} m progress"
        return [Command.CANCEL_NAV2] + self._wait_for_retry(now, why)

    def _wait_for_retry(self, now: float, why: str) -> list[Command]:
        limit = self.limits.max_nav2_attempts
        if limit and self.nav2_attempts >= limit:
            self.mode, self.reason = Mode.STOPPED, f"{why}, no attempts left"
            return []
        self.mode, self.waiting_since = Mode.WAITING, now
        self.reason = f"{why}, retrying in {self.limits.retry_period:.0f} s"
        return []

    def _to_nav2(self, now: float, reason: str) -> list[Command]:
        self.mode, self.reason = Mode.NAV2, f"nav2 driving ({reason})"
        self.nav2_attempts += 1
        self.progress.reset(now, self.limits.nav2_progress_window)
        return [Command.SEND_NAV2]

    def _refines(self, x: float, y: float) -> bool:
        """Whether a goal is an update of the mission in progress."""
        active = self.mode in (Mode.RL, Mode.NAV2, Mode.WAITING)
        return (
            active
            and self.goal is not None
            and math.dist(self.goal, (x, y)) <= self.limits.same_goal_radius
        )

    def _cancel_active(self) -> list[Command]:
        return {Mode.RL: [Command.CANCEL_RL], Mode.NAV2: [Command.CANCEL_NAV2]}.get(
            self.mode, []
        )

    def _stand_down(self, mode: Mode, reason: str) -> list[Command]:
        cancel = self._cancel_active()
        self.mode, self.reason = mode, reason
        self.reached = self.goal if mode is Mode.DONE else None
        if mode in (Mode.IDLE, Mode.DONE):
            self.goal = None
        return cancel
