"""Check a policy against the results that are already banked.

Four reward changes once cost 68 points of lab-map success before anyone
noticed, because every run was judged on the scenario it trained on. This
runs the checks that matter and says plainly whether a policy is worse than
what `policies/` already holds.

A scenario fails only when its floor sits above the WHOLE 95% interval, not
merely above the measured rate. At the episode counts that run in minutes
the point estimate wobbles by several points, and a gate that false-alarms
on that is a gate nobody reads.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from envs import scenarios
from envs.rover_env import RoverEnv

#: Floors a new policy has to clear, pinned to FROZEN scenario definitions
#: below. The SUITE entries are tuning knobs and drift: `cluttered` grew
#: staleness 0.5/0.3 after tracker_v1 was measured at 100% there, which
#: silently changed what the name meant. Each floor's provenance:
#:
#:   lab              tracker_v1 scores 93.6% over 500 episodes, 95% interval
#:                    91.1 to 95.4; the achievable ceiling is 94%
#:   cluttered-clean  tracker_v1 scored 100% with staleness off
#:   cluttered-stale  tracker_v1 scores ~63%; a blind carrot-follower 70%.
#:                    The floor only says "no worse than the tracker" - the
#:                    POINT of a new run is to clear the blind 70% too.
#:   corridor         tracker_v1 scored 96%
BASELINE: dict[str, float] = {
    "lab": 0.90,
    "cluttered-clean": 0.85,
    "cluttered-stale": 0.60,
    "corridor": 0.85,
}

#: The policy every floor above was measured from, and the one a new run has
#: to beat before it may be deployed.
CHAMPION: str = "tracker_v1.zip"

LAB_MAP = (
    Path(__file__).resolve().parents[3]
    / "mapping_localization_pkg/slam_toolbox/maps"
    / "slam_toolbox_lab_indoor_run_with_VIO_feed.yaml"
)


def score(
    policy,
    scenario: scenarios.Scenario,
    episodes: int,
    options: dict[str, Any] | None = None,
) -> tuple[int, float]:
    """Run a policy and report its wins and mean cross-track.

    Args:
        policy: Anything with SB3's `predict`.
        scenario: What to run it on.
        episodes: Episodes to run.
        options: Extra RoverEnv arguments, for the deployed configuration.

    Returns:
        Wins, and mean absolute cross-track in metres.
    """
    env = RoverEnv(scenario=scenario, seed=0, **(options or {}))
    wins, offsets = 0, []
    for episode in range(episodes):
        obs, _info = env.reset(seed=9000 + episode)
        while True:
            action = policy.predict(obs, deterministic=True)[0]
            obs, _reward, terminated, truncated, info = env.step(action)
            offsets.append(abs(info["cross_track"]))
            if terminated or truncated:
                break
        wins += info["is_success"]
    return wins, float(np.mean(offsets))


def wilson(wins: int, trials: int, z: float = 1.96) -> tuple[float, float]:
    """A 95% interval for a success rate, by Wilson's score method.

    Used instead of comparing the point estimate to the floor, because the
    point estimate is noisy enough to cry wolf on its own. A policy truly at
    94% fails a 90% floor about one run in ten at forty episodes, purely by
    sampling, and a gate that false-alarms that often stops being read.

    Wilson rather than the normal approximation: near a rate of 1.0 the
    normal interval runs past 100% and goes to zero width, which is exactly
    the region every one of these floors sits in.

    Args:
        wins: Successes observed.
        trials: Episodes run.
        z: Standard deviations for the interval, 1.96 being 95%.

    Returns:
        The lower and upper bounds, each in 0..1.
    """
    if trials <= 0:
        return (0.0, 1.0)
    rate = wins / trials
    denominator = 1.0 + z**2 / trials
    centre = (rate + z**2 / (2 * trials)) / denominator
    spread = (
        z * np.sqrt(rate * (1.0 - rate) / trials + z**2 / (4 * trials**2)) / denominator
    )
    return (max(0.0, centre - spread), min(1.0, centre + spread))


#: Largest acceptable wz sign-reversal rate on an empty room, 1/s. The
#: dither that per-step pose jitter taught reached 3.8; a clean controller
#: under held jitter sits near 1.0. Above this the rover visibly weaves.
WEAVE_LIMIT: float = 1.5

#: Largest acceptable wz RMS on an empty room, rad/s.
#:
#: A rate limit alone is blind to amplitude, which is the half a person
#: actually sees: tracker_v1 passes on hardware at 1.27 reversals/s while
#: visibly serpentining, because its wz p95 is 0.48 rad/s, or 27 deg/s, to
#: hold four centimetres of cross-track. tracker_v1 measures 0.213 here, so
#: this asks for a third off rather than for perfection.
WEAVE_RMS_LIMIT: float = 0.14


def weave(
    policy, episodes: int = 12, options: dict[str, Any] | None = None
) -> tuple[float, float]:
    """Yaw reversal rate and RMS on open_room, start transient excluded.

    Both, because the rate alone cannot see amplitude. A fast small dither
    and a slow wide swing score alike on reversals, and only the second is
    what a person watching calls a serpentine.

    Args:
        policy: Anything with SB3's `predict`.
        episodes: Episodes to average over.
        options: Extra RoverEnv arguments, for the deployed configuration.
            None scores the configuration the banked floors were measured
            in.

    Returns:
        Reversals per second, and wz RMS in rad/s.
    """
    env = RoverEnv(
        scenario=next(s for s in scenarios.SUITE if s.name == "open_room"),
        seed=0,
        **(options or {}),
    )
    rates = []
    for episode in range(episodes):
        obs, _info = env.reset(seed=9000 + episode)
        step = 0
        while True:
            action = policy.predict(obs, deterministic=True)[0]
            obs, _reward, terminated, truncated, _i = env.step(action)
            step += 1
            if step > 60:
                rates.append(env._true_twist()[2])
            if terminated or truncated:
                break
    wz = np.array(rates)
    sign = np.sign(wz[np.abs(wz) > 0.02])
    reversals = float(np.sum(np.diff(sign) != 0) / (len(wz) * env.dt))
    return reversals, float(np.sqrt(np.mean(wz**2)))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("policy", type=Path)
    ap.add_argument("--episodes", type=int, default=50)
    ap.add_argument(
        "--blind",
        action="store_true",
        help="zero the two yaw-feedback channels, as rl_bridge does",
    )
    ap.add_argument(
        "--replan",
        type=float,
        default=None,
        metavar="SECONDS",
        help="replan from the estimated pose this often, as rl_bridge does",
    )
    ap.add_argument(
        "--speed-scale",
        type=float,
        default=1.0,
        help="rl_bridge's speed_scale leash; the weave is in delivered rad/s, "
        "so compare policies at the SAME value",
    )
    args = ap.parse_args()
    # The banked floors were measured with none of these, so a comparison
    # between policies is only fair with the same flags on both.
    options: dict[str, Any] = {
        "blind_yaw_feedback": args.blind,
        "replan_period": args.replan,
        "speed_scale": (args.speed_scale, args.speed_scale),
    }

    from stable_baselines3 import PPO

    model = PPO.load(args.policy, device="cpu")
    suite = {s.name: s for s in scenarios.SUITE}
    base = suite["cluttered"]
    # Frozen here, deliberately NOT read from the SUITE: these definitions
    # are what the floors were measured against and must never drift.
    cases = {
        "lab": scenarios.map_scenario(LAB_MAP),
        "cluttered-clean": scenarios.Scenario(
            name="cluttered-clean",
            bounds=base.bounds,
            n_random=8,
            n_low=3,
            time_limit=60.0,
        ),
        "cluttered-stale": scenarios.Scenario(
            name="cluttered-stale",
            bounds=base.bounds,
            n_random=8,
            n_low=3,
            time_limit=60.0,
            stale_moved=0.5,
            stale_unmapped=0.3,
        ),
        "corridor": suite["corridor"],
    }

    print(f"{args.policy}   {args.episodes} episodes each\n")
    print(
        f"  {'scenario':16s} {'success':>9s} {'95% interval':>16s} "
        f"{'floor':>7s} {'xtrack':>8s}   verdict"
    )
    failed = []
    for name, scenario in cases.items():
        wins, offset = score(model, scenario, args.episodes, options)
        rate = wins / args.episodes
        low, high = wilson(wins, args.episodes)
        # Fails only on a shortfall the episode count can actually support:
        # the floor has to sit above the whole interval, not just above the
        # point estimate.
        ok = high >= BASELINE[name]
        failed += [] if ok else [name]
        print(
            f"  {name:16s} {100 * rate:8.0f}% "
            f"{100 * low:7.0f}% to {100 * high:3.0f}% "
            f"{100 * BASELINE[name]:6.0f}% "
            f"{offset:8.3f}   {'ok' if ok else 'REGRESSED'}"
        )
    reversals, wz_rms = weave(model, options=options)
    ok = reversals <= WEAVE_LIMIT and wz_rms <= WEAVE_RMS_LIMIT
    failed += [] if ok else ["weave"]
    # No interval on this one: it is a mean over thousands of control steps,
    # and every policy measured so far misses the limit by more than twice.
    print(
        f"  {'weave (open)':16s} {reversals:7.2f}/s {'':>16s} "
        f"{WEAVE_LIMIT:6.1f}/s {'':>8s}   {'ok' if ok else 'WEAVING'}\n"
        f"  {'wz rms (open)':16s} {wz_rms:7.3f}   {'':>16s} "
        f"{WEAVE_RMS_LIMIT:6.2f}   {'':>8s}   "
        f"{'ok' if wz_rms <= WEAVE_RMS_LIMIT else 'TOO WIDE'}"
    )

    if failed:
        print(f"\n  below the banked result on: {', '.join(failed)}")
        # The champion cannot be told to defer to itself, and it misses the
        # weave limit too, so running it through here must not print that.
        if args.policy.name != CHAMPION:
            print(f"  policies/{CHAMPION} is still the better policy.")
        return 1
    print("\n  clears every banked result.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
