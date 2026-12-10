"""The target being pursued and when it is finished. No ROS imports."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Mission:
    """One target, from being set to being reached, replaced or cancelled.

    Attributes:
        target: The named target; empty means no mission.
        number: Grows with every change, so work started for an earlier
            mission can be recognised and dropped.
        goal: Map position last sent for the target itself. Frontier goals
            are not recorded: reaching one does not end the mission.
    """

    target: str = ""
    number: int = 0
    goal: tuple[float, float] | None = None

    def start(self, target: str) -> None:
        """Replaces the target; an empty one ends the mission."""
        self.target = target
        self.number += 1
        self.goal = None

    def arrived(self, reached: list[float] | None) -> bool:
        """Whether the position the supervisor reports reached is our goal.

        The comparison is exact: the report echoes the goal it was sent.
        """
        return (
            bool(self.target)
            and reached is not None
            and self.goal is not None
            and tuple(reached) == self.goal
        )
