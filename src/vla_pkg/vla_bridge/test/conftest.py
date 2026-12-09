"""Makes `vla_bridge` and `rl_bridge` importable without a colcon build.

The package root (src/vla_pkg/vla_bridge) is one level up from this file, and
`rl_bridge`, which owns the pose and route geometry, sits in src/rl_pkg.
Without this, running pytest against this directory only works when an install
overlay happens to be sourced.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parents[1] / "rl_pkg" / "rl_bridge"))
sys.path.insert(0, str(ROOT))
