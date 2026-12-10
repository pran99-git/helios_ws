"""What the reasoner may answer, and how its answer is checked.

The reasoner never drives. It names a target point in the camera image, or
says the target is not in view, and everything downstream treats that as a
suggestion to verify against depth and the map.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Any, Final, Literal

#: Side of the square grid the reasoner reports points on. Cosmos3-Edge uses
#: 0-1000 on both axes regardless of the image's pixel size.
GRID: Final[int] = 1000

#: JSON schema enforced by vLLM's structured outputs, so a malformed answer
#: cannot be produced at all rather than being caught afterwards.
POINT_SCHEMA: Final[dict[str, Any]] = {
    "type": "array",
    "items": {"type": "integer", "minimum": 0, "maximum": GRID},
    "minItems": 2,
    "maxItems": 2,
}

SCHEMA: Final[dict[str, Any]] = {
    "type": "object",
    "properties": {
        "command": {"type": "string", "enum": ["goto", "explore"]},
        "point": POINT_SCHEMA,
    },
    "required": ["command", "point"],
    "additionalProperties": False,
}

#: Exploration answer: a point only. Offered a "none" option, the model chose
#: it for every rover frame, so the question cannot be declined.
EXPLORE_SCHEMA: Final[dict[str, Any]] = {
    "type": "object",
    "properties": {"point": POINT_SCHEMA},
    "required": ["point"],
    "additionalProperties": False,
}

#: Task prompt. "Never guess" keeps the absent-target false positive rate
#: low, at the price of sometimes answering explore while pointing at the
#: target; the point is reported either way.
PROMPT: Final[str] = (
    "You are the navigation reasoner of an indoor ground rover; this is its camera. "
    "Target: {target}. If the target is clearly visible, answer goto with the point "
    "on the target in 0-1000 image coordinates [x, y]. If it is not visible, answer "
    "explore. Never guess a point for something you cannot see."
)


#: Asked only when the target is not in view. On rover frames the answers are
#: centre-biased and sometimes land on furniture, so the point is used only as
#: a direction to rank frontiers the classical stack already found passable.
EXPLORE_PROMPT: Final[str] = (
    "You are the navigation reasoner of an indoor ground rover; this is its camera. "
    "The rover is searching for {target}, which is not in view. Which way should it "
    "explore? Choose the passage, doorway or gap between objects that leads out of "
    "view and is most likely to lead to {target}, and point at the floor at its "
    "entrance in 0-1000 image coordinates [x, y]."
)


#: Image goals: the reference photo becomes a phrase for the text prompt.
#: Matching photo against camera directly found the target in 4 of 14 rover
#: frames; describing first and grounding the phrase found it in 10 of 14.
DESCRIBE_SCHEMA: Final[dict[str, Any]] = {
    "type": "object",
    "properties": {"target": {"type": "string", "minLength": 3, "maxLength": 60}},
    "required": ["target"],
    "additionalProperties": False,
}

DESCRIBE_PROMPT: Final[str] = (
    "This photo shows something an indoor ground rover should drive to. Name it as "
    "a short noun phrase a person would use to point it out, including its colour "
    "or material, for example 'the red fire extinguisher'."
)


class DecisionError(ValueError):
    """The reasoner's answer does not satisfy the schema."""


@dataclass(frozen=True)
class Decision:
    """One answer from the reasoner.

    Attributes:
        command: "goto" when the target is in view, "explore" otherwise.
        point: Target location on the 0-1000 image grid, as (x, y). Present
            for both commands; meaningful only for goto.
    """

    command: Literal["goto", "explore"]
    point: tuple[int, int]

    @property
    def is_goto(self) -> bool:
        """Whether the reasoner claims the target is in view."""
        return self.command == "goto"


def parse_decision(text: str) -> Decision:
    """Validate the reasoner's raw JSON answer.

    Structured outputs already constrain the server, so this guards against a
    server started without them, or a change to the schema on one side only.

    Args:
        text: The message content returned by the server.

    Returns:
        The validated decision.

    Raises:
        DecisionError: If the text is not JSON or breaks the schema.
    """
    try:
        raw = json.loads(text)
    except json.JSONDecodeError as exc:
        raise DecisionError(f"not JSON: {exc}") from exc
    if not isinstance(raw, dict) or set(raw) != {"command", "point"}:
        raise DecisionError(f"unexpected keys: {raw!r}")
    command = raw["command"]
    if command not in ("goto", "explore"):
        raise DecisionError(f"unknown command: {command!r}")
    return Decision(command=command, point=_grid_point(raw["point"]))


def parse_explore_point(text: str) -> tuple[int, int]:
    """Validate the reasoner's raw JSON answer to the exploration question.

    Args:
        text: The message content returned by the server.

    Returns:
        The point on the 0-1000 grid, as (x, y).

    Raises:
        DecisionError: If the text is not JSON or breaks the schema.
    """
    try:
        raw = json.loads(text)
    except json.JSONDecodeError as exc:
        raise DecisionError(f"not JSON: {exc}") from exc
    if not isinstance(raw, dict) or set(raw) != {"point"}:
        raise DecisionError(f"unexpected keys: {raw!r}")
    return _grid_point(raw["point"])


def parse_target_name(text: str) -> str:
    """Validate the reasoner's description of a reference photo.

    Args:
        text: The message content returned by the server.

    Returns:
        The phrase, without surrounding whitespace or a trailing full stop.

    Raises:
        DecisionError: If the text is not JSON, breaks the schema, or is blank.
    """
    try:
        raw = json.loads(text)
    except json.JSONDecodeError as exc:
        raise DecisionError(f"not JSON: {exc}") from exc
    if (
        not isinstance(raw, dict)
        or set(raw) != {"target"}
        or not isinstance(raw["target"], str)
    ):
        raise DecisionError(f"unexpected answer: {raw!r}")
    phrase = raw["target"].strip().rstrip(".").strip()
    if not phrase:
        raise DecisionError("blank description")
    return phrase


def _grid_point(point: Any) -> tuple[int, int]:
    """Checks a point is two integers on the 0-1000 grid."""
    if (
        not isinstance(point, list)
        or len(point) != 2
        or not all(isinstance(v, int) and not isinstance(v, bool) for v in point)
        or not all(0 <= v <= GRID for v in point)
    ):
        raise DecisionError(f"point off the 0-{GRID} grid: {point!r}")
    return point[0], point[1]
