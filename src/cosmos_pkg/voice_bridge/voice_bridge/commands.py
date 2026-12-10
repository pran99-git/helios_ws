"""Turns a transcript into a rover command. No ROS imports.

Stopping is matched generously and going strictly. A false stop costs a
repeated sentence; a false goal sends the rover somewhere nobody asked for.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Literal

# Leading words that address the rover rather than say anything.
_ADDRESS = ("hey rover", "ok rover", "okay rover", "rover")

# Whisper hears a lone "stop" as "top" and "halt" as "hold", measured on
# synthesised commands, so those count as stop too.
_STOP = (
    "stop",
    "top",
    "halt",
    "hold",
    "cancel",
    "abort",
    "stand down",
    "never mind",
    "freeze",
)

# A goal needs one of these verbs first; anything else is ignored.
_GO = (
    "go to",
    "go find",
    "drive to",
    "head to",
    "navigate to",
    "take me to",
    "find",
    "look for",
    "search for",
)

_POLITE = ("please", "thanks", "thank you")


@dataclass(frozen=True)
class Command:
    """What a transcript asks for.

    Attributes:
        kind: "goto" with a target, "stop", or "ignore" for anything else.
        target: The named target for goto, otherwise empty.
    """

    kind: Literal["goto", "stop", "ignore"]
    target: str = ""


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


def parse_command(transcript: str) -> Command:
    """Interprets one push-to-talk utterance.

    Args:
        transcript: What the speech-to-text server heard.

    Returns:
        The command. A goal's target keeps the speaker's wording, minus
        politeness, e.g. "rover, find the blue bin please" -> "the blue bin".
    """
    text = normalise(transcript)
    _, text = _strip_prefix(text, _ADDRESS)
    if _strip_prefix(text, _STOP)[0]:
        return Command("stop")
    verb, target = _strip_prefix(text, _GO)
    if not verb:
        return Command("ignore")
    for word in _POLITE:
        if target.endswith(" " + word):
            target = target[: -len(word)].strip()
    return Command("goto", target) if target else Command("ignore")
