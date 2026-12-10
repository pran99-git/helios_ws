"""Turns detected people into obstacle points that keep the rover at a distance.

Nothing here depends on ROS. The node converts messages to and from these
plain types.
"""

import math
from collections.abc import Iterable
from dataclasses import dataclass

# ZED SDK OBJECT_TRACKING_STATE values: TERMINATE means the tracker has dropped
# the object for good. OFF (tracking disabled), OK and SEARCHING (briefly lost,
# position predicted) all describe someone who may still be there.
TRACKING_TERMINATE = 3

Point3 = tuple[float, float, float]


@dataclass(frozen=True)
class Detection:
    """One object reported by the camera, in the camera's frame.

    Attributes:
        label: Class name, e.g. "Person".
        confidence: Detection confidence, 0 to 100.
        position: Object centre (x, y, z) in metres, camera frame.
        tracking_state: ZED SDK tracking state code.
    """

    label: str
    confidence: float
    position: Point3
    tracking_state: int


def select_people(
    detections: Iterable[Detection],
    label: str,
    min_confidence: float,
    max_range: float,
) -> list[Point3]:
    """Keeps the detections that are people worth avoiding.

    Args:
        detections: Everything the camera reported in one frame.
        label: Class name that means a person, matched ignoring case.
        min_confidence: Lowest confidence accepted, 0 to 100.
        max_range: Farthest distance from the camera accepted, in metres.

    Returns:
        Positions of the accepted people, in the camera frame.
    """
    people = []
    wanted = label.casefold()
    for d in detections:
        if d.label.casefold() != wanted or d.confidence < min_confidence:
            continue
        if d.tracking_state == TRACKING_TERMINATE:
            continue
        if not all(math.isfinite(v) for v in d.position):
            continue
        if math.hypot(*d.position) > max_range:
            continue
        people.append(d.position)
    return people


def disk_points(
    cx: float, cy: float, radius: float, spacing: float, z: float
) -> list[Point3]:
    """Fills a horizontal disk with points no farther apart than spacing.

    Concentric rings every spacing metres out to radius, each ring with enough
    points that neighbours are at most spacing apart along its circumference
    (n = ceil(2 pi r / spacing)). With spacing at or below the costmap cell
    size, every cell of the disk receives a point.

    Args:
        cx: Disk centre x, metres.
        cy: Disk centre y, metres.
        radius: Disk radius, metres.
        spacing: Largest gap between neighbouring points, metres.
        z: Height given to every point, metres.

    Returns:
        The points, centre first.
    """
    points: list[Point3] = [(cx, cy, z)]
    rings = math.ceil(radius / spacing)
    for i in range(1, rings + 1):
        r = min(i * spacing, radius)
        n = math.ceil(2.0 * math.pi * r / spacing)
        for k in range(n):
            a = 2.0 * math.pi * k / n
            points.append((cx + r * math.cos(a), cy + r * math.sin(a), z))
    return points


def clearing_fan(radius: float, spacing: float, z: float) -> list[Point3]:
    """Points on a circle around the origin, for costmap rays to clear through.

    A costmap clears the cells along each ray from the sensor to a point. Rays
    to points spaced at most one cell apart on the circle sweep every cell
    inside it, so stale person disks are erased each cycle and only the
    current detections are marked again.

    Args:
        radius: Circle radius, metres.
        spacing: Largest gap between neighbouring points, metres.
        z: Height given to every point, metres.

    Returns:
        The points, evenly spaced in angle.
    """
    n = math.ceil(2.0 * math.pi * radius / spacing)
    return [
        (
            radius * math.cos(2.0 * math.pi * k / n),
            radius * math.sin(2.0 * math.pi * k / n),
            z,
        )
        for k in range(n)
    ]
