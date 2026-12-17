"""Planar poses and angle helpers.

Body frames follow REP-103 (x forward, y left), which is what `base_link`
already is. Stdlib only, so the training venv imports it unchanged.
"""

from __future__ import annotations

import math
from typing import NamedTuple


class Pose2D(NamedTuple):
    """A planar pose. Frame is whatever the caller is working in."""

    x: float
    y: float
    yaw: float


def wrap_angle(angle: float) -> float:
    """Fold an angle into (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract the yaw of a quaternion, discarding roll and pitch.

    Standard ZYX extraction. The rover is planar, so the other two axes carry
    only sensor noise.
    """
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
