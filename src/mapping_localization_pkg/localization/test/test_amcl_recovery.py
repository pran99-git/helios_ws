"""Tests for the lost-robot recovery logic."""

from __future__ import annotations

import math

import pytest
from amcl_recovery import (
    UNKNOWN_COST,
    CostmapView,
    HeadingScore,
    choose_heading,
    is_converged,
    is_lift_event,
    is_traction_loss,
    rank_headings,
    ray_clearance,
)

LETHAL = 90


def grid(size: int = 41, fill: int = 0) -> list[int]:
    """A square grid of `fill`, centred on the origin."""
    return [fill] * (size * size)


def view(cells: list[int], size: int = 41, resolution: float = 0.1) -> CostmapView:
    half = size * resolution / 2.0
    return CostmapView(size, size, resolution, -half, -half, cells)


def wall_at_x(cells: list[int], col: int, size: int = 41) -> list[int]:
    """Fill one column with a lethal cost."""
    for row in range(size):
        cells[row * size + col] = 100
    return cells


class TestRayClearance:
    def test_stops_at_a_wall(self) -> None:
        # Origin is cell 20; a wall at column 30 sits about 1.0 m ahead.
        g = view(wall_at_x(grid(), 30))
        assert ray_clearance(g, 0.0, 0.0, 0.0, 1.8, LETHAL, True) == pytest.approx(
            1.0, abs=0.1
        )

    def test_open_ray_reaches_full_range(self) -> None:
        g = view(grid())
        assert ray_clearance(g, 0.0, 0.0, 0.0, 1.5, LETHAL, True) == 1.5

    def test_unknown_blocks_only_when_asked(self) -> None:
        g = view(grid(fill=UNKNOWN_COST))
        assert ray_clearance(g, 0.0, 0.0, 0.0, 1.5, LETHAL, True) < 0.1
        assert ray_clearance(g, 0.0, 0.0, 0.0, 1.5, LETHAL, False) == 1.5

    def test_leaving_the_grid_is_not_clearance(self) -> None:
        # The grid ends 2.05 m out; a 5 m ray must not report 5 m.
        g = view(grid())
        assert ray_clearance(g, 0.0, 0.0, 0.0, 5.0, LETHAL, True) < 2.1


def test_rank_headings_sees_the_open_side() -> None:
    g = view(wall_at_x(grid(), 25))
    scores = rank_headings(g, 0.0, 0.0, 4, 1.8, LETHAL, True)
    assert [s.heading for s in scores] == pytest.approx(
        [0.0, math.pi / 2, math.pi, -math.pi / 2]
    )
    ahead, _, behind, _ = (s.clearance for s in scores)
    assert ahead < 0.6 and behind == 1.8


class TestChooseHeading:
    def test_boxed_in_returns_none(self) -> None:
        scores = [HeadingScore(0.0, 0.2), HeadingScore(math.pi, 0.3)]
        assert choose_heading(scores, 0.5, 0.0, None, 0.3, 1.5, 0.6) is None

    def test_prefers_room_over_a_small_turn(self) -> None:
        scores = [HeadingScore(0.0, 0.6), HeadingScore(math.pi / 2, 1.8)]
        assert choose_heading(scores, 0.5, 0.0, None, 0.3, 1.5, 0.6) == math.pi / 2

    def test_does_not_retrace_the_last_leg(self) -> None:
        # Facing -x with more room that way, but the last leg came from there
        # (it went +x), so the penalty must send the robot on, not back.
        scores = [HeadingScore(0.0, 1.5), HeadingScore(math.pi, 1.8)]
        chosen = choose_heading(scores, 0.5, math.pi / 2, 0.0, 0.3, 1.5, 0.6)
        assert chosen == 0.0
        assert choose_heading(scores, 0.5, math.pi / 2, None, 0.3, 1.5, 0.6) == math.pi


def test_converged_needs_all_three_within_limits() -> None:
    assert is_converged(0.04, 0.04, 0.01, 0.25, 0.15)
    assert not is_converged(0.09, 0.04, 0.01, 0.25, 0.15)  # x std 0.3 m
    assert not is_converged(0.04, 0.04, 0.09, 0.25, 0.15)  # yaw std 0.3 rad
    assert is_converged(-0.0, 0.0, 0.0, 0.25, 0.15)  # negative zero noise


def test_lift_and_traction_loss_are_opposite_disagreements() -> None:
    # Wheels still, camera moving: lifted and carried.
    assert is_lift_event(0.0, 0.3, 0.02, 0.15)
    assert not is_traction_loss(0.0, 0.3, 0.1, 0.03)
    # Wheels turning, camera still: spinning in place.
    assert is_traction_loss(0.3, 0.0, 0.1, 0.03)
    assert not is_lift_event(0.3, 0.0, 0.02, 0.15)
