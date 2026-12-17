"""The driver and wheel odometry must agree on the wheel geometry.

Each loads its own YAML, so a wheel swap edited in one file only would turn
velocity commands into one distance and odometry into another. The invert_*
flags are not compared: each node's sign convention is independent.
"""

from pathlib import Path

import pytest
import yaml

SRC = Path(__file__).resolve().parents[2]
DRIVER = SRC / "low_level_control_pkg/config/roboclaw.yaml"
ODOMETRY = SRC / "perception_pkg/wheel_odometry/config/wheel_odometry.yaml"


def params(path: Path, node: str) -> dict:
    return yaml.safe_load(path.read_text())[node]["ros__parameters"]


@pytest.mark.parametrize(
    "key", ["wheel_radius", "wheelbase", "track_width", "counts_per_rev"]
)
def test_driver_and_odometry_share_geometry(key: str) -> None:
    driver = params(DRIVER, "roboclaw_driver")
    odometry = params(ODOMETRY, "wheel_odometry")
    assert driver[key] == odometry[key], f"{key} differs between the two configs"
