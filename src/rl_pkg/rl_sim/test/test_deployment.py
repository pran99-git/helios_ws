"""Guards the parts of the env that reproduce rl_bridge's behaviour.

A policy is only as good as the match between what it trained on and what
the robot hands it, and none of these show up in a reward curve.
"""

from __future__ import annotations

import numpy as np
import pytest
from envs import scenarios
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
    assert start.x == pytest.approx(env._last_estimate[0])
    assert start.y == pytest.approx(env._last_estimate[1])


def test_replanning_does_not_pay_for_the_route_moving() -> None:
    """Standing still across a replan must earn no progress."""
    env = RoverEnv(scenario=OPEN, replan_period=0.1, seed=0)
    env.reset(seed=3)
    still = np.array([-1.0, 0.0, 0.0], dtype=np.float32)  # vx floors at zero
    for _ in range(20):
        _obs, _r, _term, _trunc, info = env.step(still)
        assert info["reward_terms"]["progress"] == pytest.approx(0.0, abs=1e-3)


def test_bad_leash_rejected() -> None:
    with pytest.raises(ValueError, match="speed_scale"):
        RoverEnv(scenario=OPEN, speed_scale=(1.0, 0.5))
