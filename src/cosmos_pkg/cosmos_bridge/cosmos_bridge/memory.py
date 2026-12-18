"""Where named objects were last confirmed, kept on disk per map. No ROS imports."""

from __future__ import annotations

import json
import math
import os
import tempfile
import time
from pathlib import Path

from cosmos_bridge.commands import normalise

Point = tuple[float, float]

# Words that do not change which object is meant: "my laundry basket" and
# "the laundry basket" are one entry.
_FILLER = {"a", "an", "the", "my", "our", "your"}

# Indices into a row-major 6x6 pose covariance (x, y, z, roll, pitch, yaw).
_XX, _YY, _YAW = 0, 7, 35


def key(name: str) -> str:
    """The entry an object name is stored under."""
    return " ".join(w for w in normalise(name).split() if w not in _FILLER)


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


class Memory:
    """Named objects and where they were confirmed, in one map's frame.

    The file belongs to one saved map, so its positions mean nothing on any
    other map. An empty path keeps memory off.
    """

    def __init__(self, path: str) -> None:
        self._path = Path(path) if path else None
        self._objects: dict[str, list[float]] = {}
        if self._path is not None and self._path.exists():
            self._objects = json.loads(self._path.read_text())

    @property
    def enabled(self) -> bool:
        """Whether a file backs this memory."""
        return self._path is not None

    def recall(self, name: str) -> tuple[Point, float] | None:
        """The object's position and when it was confirmed (Unix time), if known."""
        entry = self._objects.get(key(name))
        return ((entry[0], entry[1]), entry[2]) if entry else None

    def remember(self, name: str, at: Point) -> None:
        """Stores where the object was confirmed and saves; the newest wins."""
        if self.enabled and key(name):
            self._objects[key(name)] = [at[0], at[1], time.time()]
            self._save()

    def forget(self, name: str) -> None:
        """Drops the object, for when it is no longer where it was."""
        if self._objects.pop(key(name), None) is not None:
            self._save()

    def _save(self) -> None:
        assert self._path is not None
        # Write a temporary file and rename it, so a crash mid-write never
        # leaves a half-written memory behind.
        fd, tmp = tempfile.mkstemp(dir=self._path.parent, suffix=".tmp")
        with os.fdopen(fd, "w") as f:
            json.dump(self._objects, f, indent=1, sort_keys=True)
        os.replace(tmp, self._path)
