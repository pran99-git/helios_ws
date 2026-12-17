"""Unit tests for the angle helpers. Pure pytest, no ROS."""

import math

import pytest
from rl_bridge.poses import wrap_angle, yaw_from_quaternion


@pytest.mark.parametrize("angle", [0.0, math.pi, -math.pi, 7.0, -7.0, 100.0])
def test_wrap_angle_stays_in_range(angle):
    assert -math.pi <= wrap_angle(angle) <= math.pi


def test_yaw_from_quaternion_identity():
    assert yaw_from_quaternion(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0)


@pytest.mark.parametrize("angle", [0.0, 0.5, -1.2, math.pi / 2, -math.pi / 2])
def test_yaw_from_quaternion_round_trips(angle):
    """Build a planar quaternion for `angle` and read it back."""
    z, w = math.sin(angle / 2.0), math.cos(angle / 2.0)
    assert yaw_from_quaternion(0.0, 0.0, z, w) == pytest.approx(angle)
