"""Tests for the exact world map rasteriser."""

import math
from pathlib import Path

import pytest
from sim_pkg.world_map import (
    FREE,
    OCCUPIED,
    Pose2D,
    Shape,
    load_shapes,
    rasterise,
    write_map,
)

WORLD = """<?xml version="1.0"?>
<sdf version="1.9"><world name="t">
  <model name="wall"><static>true</static><pose>0 1 0.5 0 0 0</pose>
    <link name="link"><collision name="c"><geometry><box><size>2 0.1 1</size></box></geometry></collision></link></model>
  <model name="table"><static>true</static><pose>0 -1 0 0 0 1.5708</pose>
    <link name="link">
      <collision name="leg"><pose>0.5 0 0.36 0 0 0</pose><geometry><cylinder><radius>0.02</radius><length>0.72</length></cylinder></geometry></collision>
      <collision name="top"><pose>0 0 0.74 0 0 0</pose><geometry><box><size>1.2 0.7 0.04</size></box></geometry></collision>
    </link></model>
  <model name="robot"><pose>0 0 0 0 0 0</pose>
    <link name="link"><collision name="c"><geometry><box><size>1 1 1</size></box></geometry></collision></link></model>
</world></sdf>
"""


@pytest.fixture
def world(tmp_path: Path) -> Path:
    path = tmp_path / "t.sdf"
    path.write_text(WORLD)
    return path


def cell(grid: list[list[int]], origin: tuple[float, float], x: float, y: float) -> int:
    col = math.floor((x - origin[0]) / 0.05)
    row = len(grid) - 1 - math.floor((y - origin[1]) / 0.05)
    return grid[row][col]


def test_poses_compose_through_model_yaw(world: Path) -> None:
    leg = next(s for s in load_shapes(world) if s.cylinder)
    # The table is turned 90 deg, so the leg's +x offset lands on world +y.
    assert (leg.pose.x, leg.pose.y, leg.pose.z) == pytest.approx(
        (0.0, -0.5, 0.36), abs=1e-4
    )


def test_non_static_models_are_skipped(world: Path) -> None:
    assert len(load_shapes(world)) == 3


def test_only_the_scan_plane_is_drawn(world: Path) -> None:
    grid, origin = rasterise(load_shapes(world), 0.05, 0.2)
    assert cell(grid, origin, 0.0, 1.0) == OCCUPIED  # wall
    assert cell(grid, origin, 0.0, -0.5) == OCCUPIED  # thin leg kept
    assert cell(grid, origin, 0.3, -1.0) == FREE  # table top is above the plane


def test_bounds_follow_the_shapes(world: Path) -> None:
    grid, origin = rasterise(load_shapes(world), 0.05, 0.2, margin=0.5)
    assert origin == pytest.approx((-1.5, -1.02), abs=0.01)
    assert len(grid[0]) == 60  # 2 m wall + 2 x 0.5 m margin


def test_rotated_box_footprint() -> None:
    box = Shape(Pose2D(0.0, 0.0, 0.5, math.pi / 4), (2.0, 0.2, 1.0), cylinder=False)
    assert box.contains(0.6, 0.6)
    assert not box.contains(0.6, -0.6)
    assert box.half_extents() == pytest.approx((0.7778, 0.7778), abs=1e-3)


def test_empty_plane_is_rejected(world: Path) -> None:
    with pytest.raises(ValueError):
        rasterise(load_shapes(world), 0.05, 5.0)


def test_written_map_loads_back(world: Path, tmp_path: Path) -> None:
    grid, origin = rasterise(load_shapes(world), 0.05, 0.2)
    write_map(grid, origin, 0.05, tmp_path / "m")
    raw = (tmp_path / "m.pgm").read_bytes()
    header = f"P5\n{len(grid[0])} {len(grid)}\n255\n".encode()
    assert raw.startswith(header)
    assert len(raw) == len(header) + len(grid) * len(grid[0])
    assert "image: m.pgm" in (tmp_path / "m.yaml").read_text()
