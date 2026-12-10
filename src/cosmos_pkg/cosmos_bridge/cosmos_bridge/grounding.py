"""Turn a point on the reasoner's image grid into a reachable goal.

No ROS imports. Frames follow the camera convention for the projection
(optical frame: x right, y down, z forward) and REP-103 for the goal.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from rl_bridge.poses import Pose2D

from cosmos_bridge.decision import GRID


@dataclass(frozen=True)
class Intrinsics:
    """Pinhole intrinsics of the image the depth map is aligned to.

    Attributes:
        fx: Focal length along x, pixels.
        fy: Focal length along y, pixels.
        cx: Principal point x, pixels.
        cy: Principal point y, pixels.
        width: Image width the values above refer to, pixels.
        height: Image height the values above refer to, pixels.
    """

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def scaled(self, width: int, height: int) -> Intrinsics:
        """The same camera at another resolution.

        Focal lengths and principal point scale linearly with the image, so a
        depth map published at a different size than camera_info still
        back-projects correctly.
        """
        sx, sy = width / self.width, height / self.height
        return Intrinsics(
            self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, width, height
        )


def depth_in_metres(depth: np.ndarray, encoding: str) -> np.ndarray:
    """Convert a depth image to float32 metres.

    Args:
        depth: The image as decoded from the message.
        encoding: The message's encoding. 16-bit depth (the ZED in OpenNI
            mode) is millimetres; float depth is already metres.

    Returns:
        Depth in metres; 0 stays 0, meaning no reading.
    """
    if encoding in ("16UC1", "mono16"):
        return depth.astype(np.float32) / 1000.0
    return depth.astype(np.float32)


def grid_to_pixel(point: tuple[int, int], width: int, height: int) -> tuple[int, int]:
    """Map a 0-1000 grid point to the pixel it falls in, clamped to the image."""
    u = min(width - 1, int(point[0] / GRID * width))
    v = min(height - 1, int(point[1] / GRID * height))
    return u, v


def sample_depth(
    depth: np.ndarray,
    u: int,
    v: int,
    radius: int,
    min_depth: float,
    max_depth: float,
    min_valid: int,
) -> float | None:
    """Robust depth at a pixel: the median of the valid values around it.

    One pixel is unreliable: the reasoner's point can sit on an object's edge,
    and stereo depth has holes (NaN or inf) on texture-less surfaces. The
    median over a window ignores both.

    Args:
        depth: Depth image in metres, shape (height, width).
        u: Column of the centre pixel.
        v: Row of the centre pixel.
        radius: Half-size of the square window, pixels.
        min_depth: Closest depth accepted, metres.
        max_depth: Farthest depth accepted, metres.
        min_valid: Fewest valid pixels required to trust the window.

    Returns:
        The depth in metres, or None if too few pixels are valid.
    """
    h, w = depth.shape
    window = depth[
        max(0, v - radius) : min(h, v + radius + 1),
        max(0, u - radius) : min(w, u + radius + 1),
    ]
    values = window[np.isfinite(window)]
    values = values[(values >= min_depth) & (values <= max_depth)]
    if values.size < min_valid:
        return None
    return float(np.median(values))


def back_project(
    u: float, v: float, z: float, k: Intrinsics
) -> tuple[float, float, float]:
    """Lift a pixel at depth z into the camera's optical frame.

    Inverts the pinhole projection u = fx * X / Z + cx, v = fy * Y / Z + cy:

        X = (u - cx) * Z / fx,  Y = (v - cy) * Z / fy
    """
    return (u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z


def standoff_goal(
    robot: Pose2D, target_x: float, target_y: float, standoff: float
) -> Pose2D | None:
    """A goal short of the target, facing it.

    The reasoner points AT the object, so driving to that point means driving
    into it. The goal is pulled back toward the robot by `standoff` along the
    straight line between them, and oriented to face the target.

    Args:
        robot: Robot pose in the goal frame.
        target_x: Target x in the same frame, metres.
        target_y: Target y in the same frame, metres.
        standoff: Distance to stop short of the target, metres.

    Returns:
        The goal pose, or None if the robot is already within `standoff`.
    """
    dx, dy = target_x - robot.x, target_y - robot.y
    distance = math.hypot(dx, dy)
    if distance <= standoff:
        return None
    # Move along the unit vector from the target back toward the robot.
    scale = (distance - standoff) / distance
    return Pose2D(robot.x + dx * scale, robot.y + dy * scale, math.atan2(dy, dx))


def ray_heading(
    camera_x: float, camera_y: float, point_x: float, point_y: float
) -> float | None:
    """Map-frame heading from the camera through a point on its viewing ray.

    Args:
        camera_x: Camera position x in the map frame, metres.
        camera_y: Camera position y, metres.
        point_x: Any point along the pixel's ray, map frame x, metres.
        point_y: Its y, metres.

    Returns:
        The heading in radians, or None for a ray pointing straight up or down.
    """
    dx, dy = point_x - camera_x, point_y - camera_y
    if math.hypot(dx, dy) < 1e-6:
        return None
    return math.atan2(dy, dx)
