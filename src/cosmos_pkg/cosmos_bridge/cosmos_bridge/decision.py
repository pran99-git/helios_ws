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


def scan_schema(max_items: int) -> dict[str, Any]:
    """Answer schema for the scan: a caption and up to max_items named points."""
    return {
        "type": "object",
        "properties": {
            "scene": {"type": "string", "minLength": 10, "maxLength": 200},
            "visible": {
                "type": "array",
                # Allowed an empty list, the model always gives one, even
                # facing furniture; a forced guess must still be seen twice.
                "minItems": 1,
                "maxItems": max_items,
                "items": {
                    "type": "object",
                    "properties": {
                        "name": {"type": "string", "minLength": 2, "maxLength": 40},
                        "point": POINT_SCHEMA,
                    },
                    "required": ["name", "point"],
                    "additionalProperties": False,
                },
            },
        },
        "required": ["scene", "visible"],
        "additionalProperties": False,
    }


#: Asked every decision while surveying a saved map, to fill the memory.
SCAN_PROMPT: Final[str] = (
    "You are the navigation reasoner of an indoor ground rover; this is its camera. "
    "List up to {max_items} objects that are clearly visible, each with a short name "
    "and the point on it in 0-1000 image coordinates [x, y]. Never guess. "
    "Also give the scene: one sentence on what kind of place this is and what "
    "is in it, e.g. 'kitchen corner with a fridge and a sink beside a doorway'."
)


#: Asked once per new target with thinking on, for people to read; the rover
#: never acts on the answer.
EXPLAIN_PROMPT: Final[str] = (
    "You are the navigation reasoner of an indoor ground rover; this is its camera. "
    "The rover was asked to go to {target}. In two or three sentences: is it in "
    "view, and if not, where in a building like this would it most likely be?"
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


def parse_scan(text: str) -> tuple[str, list[tuple[str, tuple[int, int]]]]:
    """Validate the reasoner's scan answer.

    Args:
        text: The message content returned by the server.

    Returns:
        The scene caption ("" if missing), and (name, grid point) for each
        object listed, each name at most once.

    Raises:
        DecisionError: If the text is not JSON or breaks the schema.
    """
    try:
        raw = json.loads(text)
    except json.JSONDecodeError as exc:
        raise DecisionError(f"not JSON: {exc}") from exc
    if not isinstance(raw, dict) or not isinstance(raw.get("visible"), list):
        raise DecisionError(f"unexpected answer: {raw!r}")
    seen: dict[str, tuple[int, int]] = {}
    for item in raw["visible"]:
        if not isinstance(item, dict) or not isinstance(item.get("name"), str):
            raise DecisionError(f"unexpected item: {item!r}")
        seen.setdefault(item["name"].strip().lower(), _grid_point(item.get("point")))
    scene = raw.get("scene")
    return (scene.strip() if isinstance(scene, str) else ""), list(seen.items())


#: Asked when the target is not in view. Text only: the remembered places are
#: the evidence. Measured in sim: a ranked top 3 led to the target 8 of 13
#: times against 6 for a single pick, at the same ~1.2 s.
RECALL_PROMPT: Final[str] = (
    "A home rover must find: {target}. It is not in view. Places the rover "
    "remembers:\n{places}\n"
    "List the 3 numbered places, best first, most likely to have {target} or be "
    "next to it. Prefer an object whose name or colour matches; otherwise a view "
    "whose description mentions it or a likely room."
)

RECALL_MAX = 3  # places ranked per answer


def recall_schema(count: int) -> dict[str, Any]:
    """Answer schema for recall: up to RECALL_MAX place numbers, best first."""
    return {
        "type": "object",
        "properties": {
            "places": {
                "type": "array",
                "minItems": 1,
                "maxItems": RECALL_MAX,
                "items": {"type": "integer", "minimum": 0, "maximum": count - 1},
            }
        },
        "required": ["places"],
        "additionalProperties": False,
    }


def parse_recall(text: str, count: int) -> list[int]:
    """Validate the recall answer.

    Args:
        text: The reasoner's JSON answer.
        count: How many places it was shown.

    Returns:
        The chosen places' indices, best first, each once.

    Raises:
        DecisionError: If the text is not JSON or a number is out of range.
    """
    try:
        raw = json.loads(text)
    except json.JSONDecodeError as exc:
        raise DecisionError(f"not JSON: {exc}") from exc
    picks = raw.get("places") if isinstance(raw, dict) else None
    if not isinstance(picks, list) or not all(
        isinstance(i, int) and not isinstance(i, bool) and 0 <= i < count for i in picks
    ):
        raise DecisionError(f"unexpected answer: {raw!r}")
    return list(dict.fromkeys(picks))


#: Asked once per mission before the target counts as found: the pointing
#: answer always names some object, and in sim it named the wrong one often.
VERIFY_PROMPT: Final[str] = (
    "This is a ground rover's camera. Is {target} clearly visible in this image? "
    "Answer false if you are not sure or it is only something similar."
)

VERIFY_SCHEMA: Final[dict[str, Any]] = {
    "type": "object",
    "properties": {"present": {"type": "boolean"}},
    "required": ["present"],
    "additionalProperties": False,
}


def parse_verify(text: str) -> bool:
    """Validate the verify answer.

    Raises:
        DecisionError: If the text is not JSON or breaks the schema.
    """
    try:
        raw = json.loads(text)
    except json.JSONDecodeError as exc:
        raise DecisionError(f"not JSON: {exc}") from exc
    present = raw.get("present") if isinstance(raw, dict) else None
    if not isinstance(present, bool):
        raise DecisionError(f"unexpected answer: {raw!r}")
    return present
