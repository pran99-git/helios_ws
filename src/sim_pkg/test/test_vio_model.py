"""Tests for the simulated ZED visual-inertial odometry."""

import math

import pytest
from sim_pkg.vio_model import VioModel, VioNoise


def test_zero_noise_is_exact() -> None:
    model = VioModel(VioNoise(0.0, 0.0), seed=1)
    assert model.measure(0.3, -0.1, 0.2) == (0.3, -0.1, 0.2)


def test_noise_has_requested_spread() -> None:
    model = VioModel(VioNoise(0.01, 0.02), seed=7)
    samples = [model.measure(0.0, 0.0, 0.0) for _ in range(20000)]
    sd_vx = math.sqrt(sum(s[0] ** 2 for s in samples) / len(samples))
    sd_wz = math.sqrt(sum(s[2] ** 2 for s in samples) / len(samples))
    assert sd_vx == pytest.approx(0.01, rel=0.05)
    assert sd_wz == pytest.approx(0.02, rel=0.05)


def test_same_seed_repeats() -> None:
    a = VioModel(VioNoise(0.01, 0.01), seed=3)
    b = VioModel(VioNoise(0.01, 0.01), seed=3)
    assert a.measure(0.1, 0.0, 0.0) == b.measure(0.1, 0.0, 0.0)


def test_constant_twist_traces_a_circle() -> None:
    # 0.2 m/s at 0.2 rad/s is a 1 m radius circle; a full turn returns home.
    model = VioModel(VioNoise(0.0, 0.0), seed=0)
    dt = 0.02
    for _ in range(round(math.tau / 0.2 / dt)):
        model.integrate(0.2, 0.0, 0.2, dt)
    assert (model.x, model.y) == pytest.approx((0.0, 0.0), abs=1e-3)


def test_strafe_is_rotated_into_odom() -> None:
    model = VioModel(VioNoise(0.0, 0.0), seed=0)
    model.yaw = math.pi / 2
    model.integrate(0.0, 1.0, 0.0, 1.0)
    assert (model.x, model.y) == pytest.approx((-1.0, 0.0), abs=1e-9)


def test_negative_noise_is_rejected() -> None:
    with pytest.raises(ValueError):
        VioModel(VioNoise(-0.1, 0.0))
