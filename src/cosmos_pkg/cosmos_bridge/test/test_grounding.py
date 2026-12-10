"""Tests for grid-to-goal geometry. No ROS context."""

import math

import numpy as np
import pytest
from cosmos_bridge.grounding import (
    Intrinsics,
    back_project,
    depth_in_metres,
    grid_to_pixel,
    ray_heading,
    sample_depth,
    standoff_goal,
)
from rl_bridge.poses import Pose2D

K = Intrinsics(fx=500.0, fy=500.0, cx=640.0, cy=360.0, width=1280, height=720)


def test_grid_corners_map_inside_the_image() -> None:
    assert grid_to_pixel((0, 0), 1280, 720) == (0, 0)
    assert grid_to_pixel((1000, 1000), 1280, 720) == (1279, 719)
    assert grid_to_pixel((500, 500), 1280, 720) == (640, 360)


def test_scaled_intrinsics_follow_the_image() -> None:
    half = K.scaled(640, 360)
    assert (half.fx, half.fy, half.cx, half.cy) == (250.0, 250.0, 320.0, 180.0)


def test_the_principal_point_projects_straight_ahead() -> None:
    assert back_project(640.0, 360.0, 2.0, K) == pytest.approx((0.0, 0.0, 2.0))


def test_back_projection_signs_follow_the_optical_frame() -> None:
    """Right of centre is +x, below centre is +y, in the optical frame."""
    x, y, z = back_project(640.0 + 250.0, 360.0 + 100.0, 2.0, K)
    assert (x, y, z) == pytest.approx((1.0, 0.4, 2.0))


def test_depth_median_ignores_holes_and_out_of_range_values() -> None:
    depth = np.full((20, 20), 2.0, dtype=np.float32)
    depth[8:12, 8:12] = np.nan
    depth[0:3, :] = 50.0
    assert sample_depth(depth, 10, 10, 5, 0.3, 8.0, 10) == pytest.approx(2.0)


def test_too_few_valid_depth_pixels_gives_none() -> None:
    depth = np.full((20, 20), np.inf, dtype=np.float32)
    depth[10, 10] = 2.0
    assert sample_depth(depth, 10, 10, 5, 0.3, 8.0, 10) is None


def test_depth_window_is_clipped_at_the_image_edge() -> None:
    depth = np.full((20, 20), 3.0, dtype=np.float32)
    assert sample_depth(depth, 0, 0, 5, 0.3, 8.0, 10) == pytest.approx(3.0)


def test_standoff_stops_short_and_faces_the_target() -> None:
    goal = standoff_goal(Pose2D(0.0, 0.0, 0.0), 3.0, 0.0, 0.6)
    assert goal is not None
    assert (goal.x, goal.y, goal.yaw) == pytest.approx((2.4, 0.0, 0.0))


def test_standoff_works_off_axis() -> None:
    goal = standoff_goal(Pose2D(1.0, 1.0, 0.0), 1.0, 4.0, 1.0)
    assert goal is not None
    assert (goal.x, goal.y, goal.yaw) == pytest.approx((1.0, 3.0, math.pi / 2))


def test_inside_the_standoff_there_is_no_goal() -> None:
    assert standoff_goal(Pose2D(0.0, 0.0, 0.0), 0.5, 0.0, 0.6) is None


def test_ray_heading_points_from_camera_through_the_point() -> None:
    assert ray_heading(1.0, 1.0, 1.0, 2.0) == pytest.approx(math.pi / 2)
    assert ray_heading(0.0, 0.0, 0.0, 0.0) is None


def test_openni_millimetre_depth_becomes_metres() -> None:
    mm = np.array([[4058, 0]], dtype=np.uint16)
    assert depth_in_metres(mm, "mono16")[0].tolist() == pytest.approx([4.058, 0.0])
    assert depth_in_metres(np.array([[1.5]], np.float32), "32FC1").tolist() == [[1.5]]
