"""Turns typed or spoken words into a rover command. No ROS imports.

Stopping is matched generously and going strictly. A false stop costs a
repeated sentence; a false goal sends the rover somewhere nobody asked for.
"""

from __future__ import annotations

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
        kind: "goto" with a target, "explore", "home", "stop", or "ignore"
            for anything else.
        target: The named target for goto, otherwise empty.
    """

    kind: Literal["goto", "explore", "home", "stop", "ignore"]
    target: str = ""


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


def parse_command(transcript: str) -> Command:
    """Interprets one push-to-talk utterance.

    Args:
        transcript: What the speech-to-text server heard.

    Returns:
        The command. A goal's target keeps the speaker's wording, minus
        politeness, e.g. "rover, find the blue bin please" -> "the blue bin".
    """
    text = normalise(transcript)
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
    verb, target = _strip_prefix(text, _GO)
    if not verb:
        return Command("ignore")
    return Command("goto", target) if target else Command("ignore")
