"""What the rover saw on one map, kept on disk. No ROS imports.

Two kinds of record: named objects where they were confirmed, and views, a
one-sentence caption of what the camera saw from a pose.
"""

from __future__ import annotations

import json
import math
import os
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

from cosmos_bridge.commands import normalise

Point = tuple[float, float]

# Words that do not change which object is meant: "my laundry basket" and
# "the laundry basket" are one entry.
_FILLER = {"a", "an", "the", "my", "our", "your"}

# Never saved, judged by the last word: people move, and the rest are
# everywhere. "Wall clock" is kept, "white wall" is not.
_NEVER_SAVED = {
    "person",
    "people",
    "man",
    "woman",
    "boy",
    "girl",
    "child",
    "human",
    "hand",
    "wall",
    "floor",
    "ceiling",
    "ground",
    "carpet",
    "tile",
    "tiles",
    "light",
    "lights",
    "shadow",
    "reflection",
    "window",
    "room",
    "building",
    "sky",
    "terrain",
    "grass",
    "structure",
    "archway",
    "doorway",
    "beam",
}
_MAX_WORDS = 4  # longer names are descriptions, not objects
_MAX_VIEWS = 60  # at ~40 tokens each, keeps the layout prompt far below 8k
_SAME_VIEW_M = 0.75  # a view this close to an older one...
_SAME_VIEW_RAD = math.radians(45)  # ...and facing this similarly replaces it

# Indices into a row-major 6x6 pose covariance (x, y, z, roll, pitch, yaw).
_XX, _YY, _YAW = 0, 7, 35


def key(name: str) -> str:
    """The entry an object name is stored under."""
    return " ".join(w for w in normalise(name).split() if w not in _FILLER)


_VAGUE = {"somewhere", "something", "anywhere", "anything", "where", "what", "place"}


def worth_saving(name: str) -> bool:
    """Whether a freely named object belongs in memory.

    A goal like "somewhere to sit" is a need, not an object: what answered it
    is found again by asking, so it is not saved under that phrase.
    """
    words = key(name).split()
    return (
        0 < len(words) <= _MAX_WORDS
        and words[-1] not in _NEVER_SAVED
        and not _VAGUE.intersection(words)
    )


def is_localized(
    covariance: list[float] | tuple[float, ...],
    max_position_std: float,
    max_yaw_std: float,
) -> bool:
    """Whether a localizer's pose is certain enough to trust map positions.

    Args:
        covariance: Row-major 6x6 pose covariance.
        max_position_std: Largest x or y standard deviation allowed, metres.
        max_yaw_std: Largest yaw standard deviation allowed, radians.
    """
    position = max(covariance[_XX], covariance[_YY])
    return (
        math.sqrt(max(position, 0.0)) <= max_position_std
        and math.sqrt(max(covariance[_YAW], 0.0)) <= max_yaw_std
    )


@dataclass(frozen=True)
class Place:
    """A remembered record the rover can drive to.

    Attributes:
        label: The object's name, or the caption of a view.
        at: Map position, metres: the object itself, or where the view was taken.
        yaw: Heading the view was taken at, radians; None for an object.
    """

    label: str
    at: Point
    yaw: float | None = None


class Memory:
    """Named objects and captioned views, in one map's frame.

    The file belongs to one saved map, so its positions mean nothing on any
    other map. An empty path keeps memory off.
    """

    def __init__(self, path: str) -> None:
        self._path = Path(path) if path else None
        self._objects: dict[str, list[float]] = {}
        self._views: list[list] = []  # [x, y, yaw, stamp, caption]
        if self._path is not None and self._path.exists():
            data = json.loads(self._path.read_text())
            if isinstance(data.get("objects"), dict):
                self._objects, self._views = data["objects"], data.get("views", [])
            else:  # the older file held only the objects
                self._objects = data

    @property
    def enabled(self) -> bool:
        """Whether a file backs this memory."""
        return self._path is not None

    def recall(self, name: str) -> tuple[Point, float] | None:
        """The object's position and when it was confirmed (Unix time), if known."""
        found = self._find(name)
        if found is None:
            return None
        x, y, stamp = self._objects[found]
        return (x, y), stamp

    def remember(self, name: str, at: Point) -> None:
        """Stores where the object was confirmed and saves; the newest wins."""
        if self.enabled and key(name):
            self._objects[key(name)] = [at[0], at[1], time.time()]
            self._save()

    def describe(self, pose: tuple[float, float, float], caption: str) -> None:
        """Stores what the camera saw from a pose; a near repeat replaces the older.

        Args:
            pose: Map x, y in metres and yaw in radians the frame was taken at.
            caption: One sentence describing the scene.
        """
        caption = caption.strip()
        if not self.enabled or not caption:
            return
        x, y, yaw = pose
        self._views = [
            v
            for v in self._views
            if math.dist((v[0], v[1]), (x, y)) > _SAME_VIEW_M
            # Angle between headings, wrapped to [0, pi].
            or abs(math.remainder(v[2] - yaw, math.tau)) > _SAME_VIEW_RAD
        ]
        self._views.append([x, y, yaw, time.time(), caption])
        self._views = self._views[-_MAX_VIEWS:]
        self._save()

    def places(self) -> list[Place]:
        """Every object and view, for the reasoner to choose from."""
        objects = [Place(k, (v[0], v[1])) for k, v in sorted(self._objects.items())]
        views = [Place(v[4], (v[0], v[1]), v[2]) for v in self._views]
        return objects + views

    def forget(self, name: str) -> None:
        """Drops the object, for when it is no longer where it was."""
        found = self._find(name)
        if found is not None:
            del self._objects[found]
            self._save()

    def _find(self, name: str) -> str | None:
        """The entry a name refers to.

        The reasoner names objects in its own words, so without an exact match
        the newest entry ending in the same word counts: "document shredder"
        finds "paper shredder".
        """
        wanted = key(name)
        if not wanted or wanted in self._objects:
            return wanted or None
        last = wanted.split()[-1]
        alike = [k for k in self._objects if k.split()[-1] == last]
        return max(alike, key=lambda k: self._objects[k][2], default=None)

    def _save(self) -> None:
        assert self._path is not None
        # Write a temporary file and rename it, so a crash mid-write never
        # leaves a half-written memory behind.
        fd, tmp = tempfile.mkstemp(dir=self._path.parent, suffix=".tmp")
        with os.fdopen(fd, "w") as f:
            json.dump({"objects": self._objects, "views": self._views}, f, indent=1)
        os.replace(tmp, self._path)


class Candidates:
    """Watch-list sightings waiting for a second, agreeing one.

    shortcut: one pending spot per name, so two objects of the same kind seen
    in turn keep replacing each other; upgrade when plural targets are needed.
    """

    def __init__(self, radius: float) -> None:
        """Args: radius: Metres two sightings may differ and agree."""
        self._radius = radius
        self._pending: dict[str, tuple[float, float]] = {}

    def sight(self, name: str, at: tuple[float, float]) -> bool:
        """Record a sighting; True when it confirms an earlier one nearby."""
        before = self._pending.get(name)
        if before is not None and math.dist(before, at) <= self._radius:
            del self._pending[name]
            return True
        self._pending[name] = at
        return False
