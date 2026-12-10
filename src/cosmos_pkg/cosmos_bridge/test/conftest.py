"""Makes `cosmos_bridge` and `rl_bridge` importable without a colcon build.

The package root (src/cosmos_pkg/cosmos_bridge) is one level up from this
file; `rl_bridge`, which owns Pose2D, sits in src/rl_pkg.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parents[1] / "rl_pkg" / "rl_bridge"))
sys.path.insert(0, str(ROOT))
