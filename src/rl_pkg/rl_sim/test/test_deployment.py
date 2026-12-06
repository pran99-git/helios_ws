"""Guards the parts of the env that reproduce rl_bridge's behaviour.

A policy is only as good as the match between what it trained on and what
the robot hands it, and none of these show up in a reward curve.
"""

from __future__ import annotations

from typing import Any

import numpy as np
import pytest
from envs import scenarios
from envs.reward import RewardWeights
from envs.rover_env import RoverEnv

OPEN = scenarios.Scenario(bounds=(8.0, 8.0))
FORWARD_LEFT = np.array([1.0, 0.0, 1.0], dtype=np.float32)


def drive(env: RoverEnv, steps: int) -> None:
    for _ in range(steps):
        env.step(FORWARD_LEFT)


def test_the_leash_scales_the_wheels_but_not_the_commanded_channel() -> None:
    """rl_bridge scales what it publishes, not what the policy asked for."""
    env = RoverEnv(scenario=OPEN, speed_scale=(0.5, 0.5), seed=0)
    env.reset(seed=0)
    drive(env, 60)
    assert env.commanded[2] == pytest.approx(0.80)
    assert env._true_twist()[2] == pytest.approx(0.40, abs=0.02)


def test_the_leash_is_drawn_inside_its_range() -> None:
    env = RoverEnv(scenario=OPEN, speed_scale=(0.6, 1.0), seed=0)
    draws = [env.reset(seed=s)[1]["speed_scale"] for s in range(30)]
    assert min(draws) >= 0.6
    assert max(draws) <= 1.0
    assert max(draws) - min(draws) > 0.2


def test_yaw_is_delayed_longer_than_the_linear_axes() -> None:
    env = RoverEnv(scenario=OPEN, seed=0)
    for seed in range(20):
        vx, _vy, wz = env.reset(seed=seed)[1]["delay_steps"]
        assert wz >= 4
        assert vx <= 5


def test_no_replanning_keeps_the_first_route() -> None:
    env = RoverEnv(scenario=OPEN, seed=0)
    env.reset(seed=3)
    first = env.route
    drive(env, 60)
    assert env.route == first


def test_replanning_starts_the_route_at_the_estimated_pose() -> None:
    env = RoverEnv(scenario=OPEN, replan_period=1.0, seed=0)
    env.reset(seed=3)
    first = env.route
    for step in range(40):
        env.step(FORWARD_LEFT)
        if env.route != first:
            break
    # The first replan falls due once 1.0 s of 48 ms steps has elapsed.
    assert step == 20
    start = env.route[0]
    # Planned from the estimate, which sits within the jitter of the truth.
    truth = env._true_pose()
    assert start.x == pytest.approx(truth[0], abs=0.05)
    assert start.y == pytest.approx(truth[1], abs=0.05)


def run_follower(env: RoverEnv, steps: int) -> tuple[float, dict[str, Any]]:
    """Drive a carrot follower and total the progress term."""
    total: float = 0.0
    info: dict[str, Any] = {}
    for _ in range(steps):
        bearing = env._carrot_bearing
        action = np.array([1.0, 0.0, np.clip(2.6 * bearing, -1, 1)], dtype=np.float32)
        _obs, _r, term, trunc, info = env.step(action)
        total += info["reward_terms"]["progress"]
        if term or trunc:
            break
    return total, info


def test_progress_telescopes_across_replans() -> None:
    """Summed progress must be the start length minus what is left."""
    weight = RewardWeights().progress
    for seed in range(5):
        env = RoverEnv(scenario=OPEN, replan_period=0.5, seed=0)
        env.reset(seed=seed)
        start = env._previous_remaining
        total, info = run_follower(env, 150)
        assert total / weight == pytest.approx(
            start - info["route_remaining"], abs=1e-6
        )


def test_standing_still_across_replans_earns_nothing() -> None:
    env = RoverEnv(scenario=OPEN, replan_period=0.1, seed=0)
    env.reset(seed=3)
    still = np.array([-1.0, 0.0, 0.0], dtype=np.float32)  # -1 is standstill
    total = 0.0
    for _ in range(100):
        _obs, _r, _term, _trunc, info = env.step(still)
        total += info["reward_terms"]["progress"]
    # Each new route starts at the jittered estimate, so a little noise
    # leaks through, but nothing that accumulates into a reason to wait.
    assert abs(total) < 0.05


def test_every_command_stays_inside_the_safety_envelope() -> None:
    """Whatever the policy outputs, the wheels get an enveloped, ramped twist."""
    env = RoverEnv(scenario=OPEN, seed=0)
    env.reset(seed=1)
    limits, dt = env.limits, env.dt
    rng = np.random.default_rng(0)
    previous = env.commanded.copy()
    for _ in range(300):
        env.step(rng.uniform(-5.0, 5.0, size=3).astype(np.float32))
        sent = env.commanded
        assert np.all(sent <= np.asarray(limits.max_velocity) + 1e-9)
        assert np.all(sent >= np.asarray(limits.min_velocity) - 1e-9)
        change = sent - previous
        # Speeding up is bounded by accel, slowing down by decel.
        assert np.all(np.abs(change) <= np.asarray(limits.accel) * dt + 1e-9)
        previous = sent.copy()


def test_bad_leash_rejected() -> None:
    with pytest.raises(ValueError, match="speed_scale"):
        RoverEnv(scenario=OPEN, speed_scale=(1.0, 0.5))


def test_slip_is_drawn_per_episode_and_loses_motion() -> None:
    env = RoverEnv(scenario=OPEN, seed=0)
    draws = np.array([env.reset(seed=s)[1]["slip"] for s in range(30)])
    assert np.all(draws > 0.0) and np.all(draws <= 1.0)
    # Sideways loses most, as mecanum rollers do.
    assert draws[:, 1].min() < draws[:, 0].min()


def test_range_noise_stays_inside_the_sensor_range() -> None:
    from envs.lidar import apply_range_noise

    rng = np.random.default_rng(0)
    ranges = np.array([0.0, 0.01, 5.0, 10.0])
    noisy = apply_range_noise(ranges, 0.02, 10.0, rng)
    assert np.all(noisy >= 0.0) and np.all(noisy <= 10.0)
    assert not np.allclose(noisy, ranges)
