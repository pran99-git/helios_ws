"""Tests for how the training script reads its config."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest
import yaml
from envs.deploy import REMAINING_SCALE
from envs.rover_env import RoverEnv

TRAIN = Path(__file__).resolve().parents[1] / "train"
CONFIG = TRAIN / "config" / "rover_ppo.yaml"

# Loaded by path: train/ is a script folder, not a package, and importing it
# as one would give mypy the same file under two module names.
_spec = importlib.util.spec_from_file_location("ppo", TRAIN / "ppo.py")
assert _spec is not None and _spec.loader is not None
ppo = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ppo)
long_route_scenario = ppo.long_route_scenario


def test_long_route_workers_are_off_when_zero() -> None:
    assert long_route_scenario({"long_route_envs": 0}) is None


def test_long_route_map_produces_routes_past_the_saturation_length() -> None:
    """The point of the long-route workers is a saturated remaining channel."""
    run_cfg = yaml.safe_load(CONFIG.read_text())["run"]
    if not Path(run_cfg["long_route_map"]).is_file():
        pytest.skip("Nav2 demo maps not installed")
    scenario = long_route_scenario(run_cfg)
    assert scenario is not None
    env = RoverEnv(scenario=scenario, seed=0)
    lengths = [env.reset(seed=s)[1]["route_length"] for s in range(20)]
    assert max(lengths) > REMAINING_SCALE
