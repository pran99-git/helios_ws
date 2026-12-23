"""The target being pursued and when it is finished. No ROS imports."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Literal

Point = tuple[float, float]
Kind = Literal["goto", "explore", "home"]


@dataclass
class Mission:
    """One target, from being set to being reached, replaced or cancelled.

    The reasoner judges each frame alone and is sometimes wrong, so this is
    the memory across frames: where the target was seen, and how often.

    Attributes:
        sighting_radius: Sightings within this many metres are the same object.
        target: The named target, or what else the rover is doing; empty
            means no mission.
        kind: Whether to find the target, only explore, or drive home.
        number: Grows with every change, so work started for an earlier
            mission can be recognised and dropped.
        goal: Map position last sent for the target itself. Frontier goals
            are not recorded: reaching one does not end the mission.
        seen: Map position of the target itself, from the latest sighting.
        sightings: Sightings that agree on that position.
        rival: A single sighting elsewhere, waiting for a second to agree.
        blocked: A target position given up on, and the time it may be
            tried again, seconds.
        looks: Frames left to confirm the target after arriving at a goal
            that only one sighting (or memory) backed; 0 when not looking.
        tried: Remembered places already driven to for this target, so a
            failed one is not chosen again.
        recall_spent: Memory has nothing left that could hold the target.
        verified: The reasoner confirmed, asked directly, that the target is
            what it pointed at.
    """

    sighting_radius: float = 1.5
    target: str = ""
    kind: Kind = "goto"
    number: int = 0
    goal: Point | None = None
    seen: Point | None = None
    sightings: int = 0
    rival: Point | None = None
    blocked: tuple[Point, float] | None = None
    looks: int = 0
    tried: list[Point] = field(default_factory=list)
    recall_spent: bool = False
    verified: bool = False

    def start(self, target: str, kind: Kind = "goto") -> None:
        """Replaces the target; an empty one ends the mission."""
        self.target = target
        self.kind = kind
        self.number += 1
        self.blocked = None
        self.tried, self.recall_spent, self.verified = [], False, False
        self.forget()

    def forget(self) -> None:
        """Drops what was seen, so the search starts again."""
        self.goal = self.seen = self.rival = None
        self.sightings = self.looks = 0

    def look_on_arrival(self, frames: int) -> None:
        """Arrived unconfirmed: keep the sighting and let the camera look.

        The goal is cleared, so the same arrival cannot be reported twice.
        """
        self.goal = None
        self.looks = frames

    def missed_look(self) -> bool:
        """Counts a frame without the target; True when looking is over."""
        self.looks = max(self.looks - 1, 0)
        return self.looks == 0

    @property
    def confirmed(self) -> bool:
        """Whether the goal is certain: home, or seen in more than one frame."""
        return self.kind == "home" or self.sightings >= 2

    def sight(self, at: Point) -> bool:
        """Records a sighting of the target.

        Args:
            at: Map position of the sighted object, metres.

        Returns:
            Whether to steer for it. One stray sighting does not pull the
            rover off a confirmed target; a second one that agrees does.
        """
        if self._same(self.seen, at):
            self.sightings += 1
        elif self._same(self.rival, at):
            self.sightings = 2
        elif self.confirmed:
            self.rival = at
            return False
        else:
            self.sightings = 1
        self.seen, self.rival, self.looks = at, None, 0
        return True

    def give_up(self, until: float) -> None:
        """Forgets the target's position and refuses it until the given time."""
        if self.seen is not None:
            self.blocked = (self.seen, until)
        self.forget()

    def is_blocked(self, at: Point, now: float) -> bool:
        """Whether a sighting is at a position recently given up on."""
        return (
            self.blocked is not None
            and now < self.blocked[1]
            and self._same(self.blocked[0], at)
        )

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

    def _same(self, a: Point | None, b: Point) -> bool:
        return a is not None and math.dist(a, b) <= self.sighting_radius
