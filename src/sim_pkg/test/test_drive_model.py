"""Tests for the simulated drivetrain."""

import math

import pytest
from sim_pkg.drive_model import (
    CORNERS,
    DelayLine,
    DriveConfig,
    Drivetrain,
    clamp_twist,
    ramp_toward,
)
from wheel_odometry.mecanum_odometry import body_displacement

CONFIG = DriveConfig(
    wheelbase=0.220,
    track_width=0.330,
    wheel_radius=0.076,
    counts_per_rev=2448.0,
    max_vx=0.40,
    max_vy=0.40,
    max_omega=0.8,
    max_qpps=7590.0,
    drive_accel=5000.0,
    yaw_gain=1.0,
)


def settle(
    drive: Drivetrain, twist: tuple[float, float, float], seconds: float
) -> None:
    """Holds one command long enough for the ramp to finish."""
    targets = drive.target_speeds(*twist)
    for _ in range(int(seconds / 0.02)):
        drive.step(targets, 0.02)


def test_clamp_limits_each_axis() -> None:
    assert clamp_twist(1.0, -1.0, 2.0, CONFIG) == (0.40, -0.40, 0.8)


def test_clamp_rejects_non_finite() -> None:
    assert clamp_twist(math.nan, 0.0, 0.0, CONFIG) is None
    assert clamp_twist(0.0, math.inf, 0.0, CONFIG) is None


def test_ramp_is_bounded_and_reaches_target() -> None:
    assert ramp_toward(0.0, 1000.0, 100.0) == 100.0
    assert ramp_toward(950.0, 1000.0, 100.0) == 1000.0
    assert ramp_toward(0.0, -1000.0, 100.0) == -100.0


@pytest.mark.parametrize("twist", [(0.3, 0.0, 0.0), (0.0, 0.2, 0.0), (0.0, 0.0, 0.5)])
def test_settled_body_twist_matches_command(twist: tuple[float, float, float]) -> None:
    drive = Drivetrain(CONFIG)
    settle(drive, twist, 2.0)
    assert drive.body_twist() == pytest.approx(twist, abs=1e-9)


def test_yaw_gain_scales_only_rotation() -> None:
    turning = Drivetrain(DriveConfig(**{**CONFIG.__dict__, "yaw_gain": 1.032}))
    settle(turning, (0.2, 0.1, 0.5), 2.0)
    vx, vy, wz = turning.body_twist()
    assert (vx, vy) == pytest.approx((0.2, 0.1))
    assert wz == pytest.approx(0.5 * 1.032)


def test_ramp_takes_the_rovers_braking_time() -> None:
    # roboclaw.yaml documents ~0.41 s to brake from 0.40 m/s at 5000 counts/s^2.
    drive = Drivetrain(CONFIG)
    settle(drive, (0.40, 0.0, 0.0), 2.0)
    stop = drive.target_speeds(0.0, 0.0, 0.0)
    steps = 0
    while drive.body_twist()[0] > 1e-9:
        drive.step(stop, 0.01)
        steps += 1
    assert steps * 0.01 == pytest.approx(0.41, abs=0.02)


def test_encoders_round_trip_through_wheel_odometry() -> None:
    # The counts must integrate, through the real wheel_odometry kinematics,
    # back to the distance the body travelled.
    drive = Drivetrain(CONFIG)
    settle(drive, (0.3, 0.0, 0.0), 1.0)
    before = drive.counts
    settle(drive, (0.3, 0.0, 0.0), 2.0)
    after = drive.counts
    mpc = CONFIG.meters_per_count
    travel = {c: (after[c] - before[c]) * mpc for c in CORNERS}
    dx, dy, dtheta = body_displacement(travel, CONFIG.lever_arm)
    assert (dx, dy, dtheta) == pytest.approx((0.6, 0.0, 0.0), abs=1e-6)


def test_combined_command_scales_to_ceiling_without_changing_direction() -> None:
    tight = DriveConfig(**{**CONFIG.__dict__, "max_qpps": 1000.0})
    drive = Drivetrain(tight)
    targets = drive.target_speeds(0.4, 0.4, 0.0)
    assert max(abs(v) for v in targets.values()) == pytest.approx(1000.0)
    settle(drive, (0.4, 0.4, 0.0), 2.0)
    vx, vy, _ = drive.body_twist()
    assert vx == pytest.approx(vy)


def test_invalid_geometry_is_rejected() -> None:
    with pytest.raises(ValueError):
        Drivetrain(DriveConfig(**{**CONFIG.__dict__, "drive_accel": 0.0}))


def test_delay_line_holds_commands_back() -> None:
    line = DelayLine(0.06)
    line.push(0.0, (0.3, 0.0, 0.0))
    assert line.output(0.05) == (0.0, 0.0, 0.0)
    assert line.output(0.06) == (0.3, 0.0, 0.0)


def test_delay_line_zero_is_pass_through() -> None:
    line = DelayLine(0.0)
    line.push(1.0, (0.1, 0.2, 0.3))
    assert line.output(1.0) == (0.1, 0.2, 0.3)


def test_delay_line_rejects_negative() -> None:
    with pytest.raises(ValueError):
        DelayLine(-0.1)
