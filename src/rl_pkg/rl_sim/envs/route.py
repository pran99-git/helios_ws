"""Route geometry, shared with the rover through `rl_bridge.routes`.

`rl_bridge` is the package that ships on the robot, and its `poses` and
`routes` modules are stdlib only, so the training venv imports them unchanged.
One definition of route geometry serves the robot and the simulator; a second
copy would drift.

The simulator reaches into the robot package, never the reverse. The path
insert is confined to this module, and `test_route.py` fails loudly if the
import breaks or if ROS leaks into those files.
"""

from __future__ import annotations

import sys
from pathlib import Path

#: src/rl_pkg/rl_bridge, which is where the `rl_bridge` package lives.
RL_BRIDGE = Path(__file__).resolve().parents[2] / "rl_bridge"

if not RL_BRIDGE.is_dir():  # pragma: no cover - a broken checkout
    raise ImportError(f"rl_bridge not found at {RL_BRIDGE}")
if str(RL_BRIDGE) not in sys.path:
    sys.path.insert(0, str(RL_BRIDGE))

from rl_bridge.poses import Pose2D, wrap_angle
from rl_bridge.routes import (
    Projection,
    carrot,
    heading_error,
    point_at_arc,
    project,
    remaining,
    route_length,
)

__all__ = [
    "Pose2D",
    "Projection",
    "carrot",
    "heading_error",
    "point_at_arc",
    "project",
    "remaining",
    "route_length",
    "wrap_angle",
]
