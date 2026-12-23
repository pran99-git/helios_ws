"""Turns typed or spoken words into a rover command. No ROS imports.

Stopping is matched generously and going strictly. A false stop costs a
repeated sentence; a false goal sends the rover somewhere nobody asked for.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Literal

# Leading words that address the rover rather than say anything.
_ADDRESS = ("hey rover", "ok rover", "okay rover", "rover", "ok", "okay", "please")

_STOP = (
    "stop",
    "halt",
    "hold",
    "wait",
    "pause",
    "cancel",
    "abort",
    "stand down",
    "never mind",
    "freeze",
    "don't move",
)

# Whisper hears "stop" as "top". Matched whole, so "top shelf" stays a target.
_MISHEARD_STOP = ("top", "top the rover")

# A goal needs one of these verbs first; anything else is ignored.
_GO = (
    "go",
    "go to",
    "go find",
    "go and find",
    "go and look for",
    "go stand next to",
    "go next to",
    "stand next to",
    "drive to",
    "head to",
    "navigate to",
    "take me to",
    "find",
    "look for",
    "search for",
)

_POLITE = ("please", "thanks", "thank you")

# Words that refer back to the previous target, as in "go stand next to it".
_PRONOUNS = ("it", "that", "that one", "there")

# Directions, not objects: "go left" must never start a search for "left".
_DIRECTIONS = re.compile(
    r"(the |a )?(left|right|forward|forwards|back|backward|backwards|straight|around)"
    r"( slightly| a bit| a little)?"
)

# Small fixed moves, for nudging the rover out of a tight spot by voice. Turns
# are radians, positive to the left; drives are metres, negative backwards.
_SMALL = r"( slightly| a bit| a little)?"
_FULL_TURN = re.compile(
    r"(rotate|spin|turn)( on the spot| in place)?"
    r"( (360|three sixty|a full (circle|turn))( degrees?)?)?"
)
_HALF_TURN = re.compile(r"turn around")
_SIDE_TURN = re.compile(r"(take a|turn|go|rotate|move)( to the)? (left|right)" + _SMALL)
_DRIVE = re.compile(
    r"(go |move |drive )?(back up|back|backward|backwards|reverse|forward|forwards|ahead)"
    + _SMALL
)
_TURN = math.pi / 2  # rad, "take a left"
_NUDGE_TURN = math.pi / 6  # rad, "turn left slightly"
_STEP = 0.30  # m, "go back"
_NUDGE_STEP = 0.15  # m, "go back a bit"

# Several instructions in one utterance; only the last one is acted on.
_CLAUSES = re.compile(r"[,.;!?]|\band then\b|\bthen\b")

# Where the rover was at its first goal. Matched whole, so "go to the home
# button" stays a target.
_HOME = re.compile(
    r"(go|come|head|drive|return)( back)?( to)?( the| your)?"
    r" (home|start|starting (point|position|place))"
)


@dataclass(frozen=True)
class Command:
    """What a transcript asks for.

    Attributes:
        kind: "goto" with a target, "explore", "home", "stop", "turn" or
            "drive" by a fixed amount, or "ignore" for anything else.
        target: The named target for goto, otherwise empty.
        amount: For turn, radians, positive to the left; for drive, metres,
            negative backwards.
    """

    kind: Literal["goto", "explore", "home", "stop", "turn", "drive", "ignore"]
    target: str = ""
    amount: float = 0.0


# How cosmos_bridge's acknowledgement of an image goal starts.
IMAGE_RECEIPT = "received goal image"


def receipt(text: str) -> str:
    """How cosmos_bridge's acknowledgement of a text goal starts."""
    return f"received {text!r}"


def normalise(transcript: str) -> str:
    """Lower-cases and strips punctuation, keeping words and spaces."""
    words = re.sub(r"[^a-z0-9' ]+", " ", transcript.lower())
    return " ".join(words.split())


def _strip_prefix(text: str, prefixes: tuple[str, ...]) -> tuple[str, str]:
    """Removes the longest matching whole-word prefix; returns (prefix, rest)."""
    for p in sorted(prefixes, key=len, reverse=True):
        if text == p or text.startswith(p + " "):
            return p, text[len(p) :].strip()
    return "", text


def parse_command(transcript: str, previous: str = "") -> Command:
    """Interprets one push-to-talk utterance.

    "Go to the shredder, go stand next to it" is split into clauses, each
    parsed in turn; the last one that is not ignored wins, and "it" names
    the target before it.

    Args:
        transcript: What the speech-to-text server heard.
        previous: The target being pursued, for "it" and "that".

    Returns:
        The command. A goal's target keeps the speaker's wording, minus
        politeness, e.g. "rover, find the blue bin please" -> "the blue bin".
    """
    command = Command("ignore")
    for clause in _CLAUSES.split(transcript.lower()):
        parsed = _parse_clause(clause, previous)
        if parsed.kind != "ignore":
            command = parsed
            previous = parsed.target or previous
    return command


def _parse_clause(clause: str, previous: str) -> Command:
    """Interprets one instruction; see parse_command."""
    text = normalise(clause)
    address = "any"
    while address:
        address, text = _strip_prefix(text, _ADDRESS)
    if text in _MISHEARD_STOP or _strip_prefix(text, _STOP)[0]:
        return Command("stop")
    for word in _POLITE:
        text = text.removesuffix(" " + word)
    if _strip_prefix(text, ("explore",))[0]:
        return Command("explore")
    if _HOME.fullmatch(text):
        return Command("home")
    move = _parse_move(text)
    if move is not None:
        return move
    verb, target = _strip_prefix(text, _GO)
    if not verb or not target or _DIRECTIONS.fullmatch(target):
        return Command("ignore")
    if target in _PRONOUNS:
        return Command("goto", previous) if previous else Command("ignore")
    return Command("goto", target)


def _parse_move(text: str) -> Command | None:
    """A fixed turn or short drive, or None if the text is not one."""
    if _FULL_TURN.fullmatch(text):
        return Command("turn", amount=2 * math.pi)
    if _HALF_TURN.fullmatch(text):
        return Command("turn", amount=math.pi)
    side = _SIDE_TURN.fullmatch(text)
    if side:
        angle = _NUDGE_TURN if side.group(4) else _TURN
        return Command("turn", amount=angle if side.group(3) == "left" else -angle)
    drive = _DRIVE.fullmatch(text)
    if drive:
        step = _NUDGE_STEP if drive.group(3) else _STEP
        forward = drive.group(2) in ("forward", "forwards", "ahead")
        return Command("drive", amount=step if forward else -step)
    return None
