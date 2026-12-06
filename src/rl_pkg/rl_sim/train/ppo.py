"""Train a point-goal navigation policy with PPO.

    env -u PYTHONPATH ../../../.venvs/rl_train/bin/python train/ppo.py
    env -u PYTHONPATH ../../../.venvs/rl_train/bin/python train/ppo.py \
        --config train/config/rover_ppo.yaml --timesteps 200000

Everything lands in runs/<name>_<timestamp>/, which is gitignored:

    config.yaml          the exact config this run used
    best/best_model.zip  best mean eval reward so far
    checkpoints/         periodic snapshots
    tb/                  tensorboard event files
    final.zip            the policy at the end of training
"""

from __future__ import annotations

import argparse
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import yaml

# The package root is two levels up. Same reason as test/conftest.py: this
# script is run directly, so `envs` is not otherwise importable.
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from envs import scenarios
from envs.lidar import LidarSpec
from envs.reward import RewardWeights
from envs.rover_env import RoverEnv

DEFAULT_CONFIG = ROOT / "train" / "config" / "rover_ppo.yaml"
RUNS = ROOT / "runs"


def find_scenario(name: str) -> scenarios.Scenario:
    """Resolve a scenario by suite name or by path to a saved map.

    A name ending in .yaml is treated as a slam_toolbox map, so training can
    run in the real room without the path being baked into the suite.

    Args:
        name: Suite name such as "sparse", or a path to a map yaml.

    Returns:
        The matching scenario.

    Raises:
        ValueError: If no scenario has that name.
        FileNotFoundError: If a map path does not exist.
    """
    if name.endswith(".yaml"):
        return scenarios.map_scenario(Path(name).expanduser().resolve())
    for scenario in scenarios.SUITE:
        if scenario.name == name:
            return scenario
    known = ", ".join(s.name for s in scenarios.SUITE)
    raise ValueError(f"unknown scenario {name!r}; known: {known}, or a map .yaml")


def long_route_scenario(run_cfg: dict[str, Any]) -> scenarios.Scenario | None:
    """The map that trains routes longer than REMAINING_SCALE, if configured.

    Without it the training rooms never produce a route long enough to
    saturate the remaining-route channel, so "far from the goal" is a value
    the policy has not learned to read.

    Args:
        run_cfg: The config's `run` section.

    Returns:
        The long-route scenario, or None when `long_route_envs` is 0.
    """
    if int(run_cfg.get("long_route_envs", 0)) <= 0:
        return None
    return scenarios.map_scenario(
        Path(str(run_cfg["long_route_map"])).expanduser().resolve(),
        time_limit=float(run_cfg["long_route_time_limit"]),
        min_goal_distance=float(run_cfg["long_route_min_goal"]),
    )


def make_env(cfg: dict[str, Any], scenario: str | scenarios.Scenario, seed: int):
    """Build a thunk that constructs one environment.

    SubprocVecEnv needs a callable per worker rather than an instance, since
    each environment is constructed inside its own process.

    Args:
        cfg: The parsed config.
        scenario: Scenario, or its suite name or map path.
        seed: Seed for this worker, offset per worker by the caller.

    Returns:
        A zero-argument callable returning a fresh environment.
    """
    env_cfg = cfg["env"]
    # Any subset of RewardWeights' fields; the rest keep their defaults. Read
    # here rather than in reward.py so the run folder's copied config records
    # which weights produced the policy.
    weights = RewardWeights(**cfg.get("reward", {}))

    def _init() -> RoverEnv:
        return RoverEnv(
            scenario=(
                find_scenario(scenario) if isinstance(scenario, str) else scenario
            ),
            lidar_spec=LidarSpec(beams=int(env_cfg["lidar_beams"])),
            decimation=int(env_cfg["decimation"]),
            mass_randomisation=float(env_cfg["mass_randomisation"]),
            weights=weights,
            blind_yaw_feedback=bool(env_cfg.get("blind_yaw_feedback", False)),
            speed_scale=tuple(env_cfg.get("speed_scale", (1.0, 1.0))),
            replan_period=env_cfg.get("replan_period"),
            seed=seed,
        )

    return _init


def apply_overrides(cfg: dict[str, Any], settings: list[str]) -> None:
    """Apply `section.key=value` overrides in place, for sweeps.

    Values are parsed as YAML, so `-0.06` arrives as a float and `false` as
    a bool rather than as strings the env would then misread. The key must
    already exist: a typo in a sweep would otherwise run the default and
    look like a null result.

    Args:
        cfg: The parsed config, modified in place.
        settings: Strings of the form `section.key=value`.

    Raises:
        ValueError: On a malformed setting or an unknown key.
    """
    for setting in settings:
        if "=" not in setting:
            raise ValueError(f"expected section.key=value, got {setting!r}")
        path, raw = setting.split("=", 1)
        keys = path.split(".")
        node = cfg
        for key in keys[:-1]:
            if key not in node:
                raise ValueError(f"no section {key!r} in the config")
            node = node[key]
        if keys[-1] not in node:
            raise ValueError(f"no key {path!r} in the config")
        node[keys[-1]] = yaml.safe_load(raw)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    ap.add_argument(
        "--timesteps", type=int, default=None, help="override run.total_timesteps"
    )
    ap.add_argument("--name", type=str, default=None, help="override run.name")
    ap.add_argument(
        "--init",
        type=Path,
        default=None,
        help="a trained .zip to start from instead of random weights; the "
        "next curriculum stage continues from the last one's policy",
    )
    ap.add_argument(
        "--set",
        dest="settings",
        action="append",
        default=[],
        metavar="section.key=value",
        help="override one config value, repeatable; for sweeps",
    )
    args = ap.parse_args()

    cfg: dict[str, Any] = yaml.safe_load(args.config.read_text())
    apply_overrides(cfg, args.settings)
    if args.init is not None:
        if not args.init.is_file():
            raise FileNotFoundError(f"--init {args.init} does not exist")
        # Recorded so the run folder says which policy it continued from.
        cfg["run"]["init"] = str(args.init.resolve())
    run_cfg, ppo_cfg = cfg["run"], cfg["ppo"]
    timesteps = args.timesteps or int(run_cfg["total_timesteps"])
    name = args.name or str(run_cfg["name"])
    seed = int(run_cfg["seed"])
    n_envs = int(run_cfg["n_envs"])

    # UTC then converted to local, so the folder name reads as wall clock
    # while the call itself stays timezone aware.
    stamp = datetime.now(timezone.utc).astimezone()
    out = RUNS / f"{name}_{stamp:%Y%m%d_%H%M%S}"
    (out / "checkpoints").mkdir(parents=True, exist_ok=True)
    # The EFFECTIVE config, not the file: a copy would omit --set overrides
    # and the run folder would claim settings that never ran.
    (out / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))

    # Imported here, not at module scope: SB3 pulls in torch, which takes
    # seconds, and --help should not pay for it.
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import (
        BaseCallback,
        CheckpointCallback,
        EvalCallback,
    )
    from stable_baselines3.common.logger import configure
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    # The last `long_route_envs` workers drive the long-route map instead.
    long_route = long_route_scenario(run_cfg)
    n_long = int(run_cfg.get("long_route_envs", 0)) if long_route else 0
    if n_long >= n_envs:
        raise ValueError("long_route_envs must leave at least one room worker")
    train_env = VecMonitor(
        SubprocVecEnv(
            [
                make_env(
                    cfg,
                    long_route
                    if long_route and i >= n_envs - n_long
                    else str(run_cfg["scenario"]),
                    seed + i,
                )
                for i in range(n_envs)
            ]
        )
    )
    # One process for eval: it runs rarely and sequentially, so the worker
    # overhead buys nothing.
    eval_env = Monitor(make_env(cfg, str(cfg["eval"]["scenario"]), seed + 10_000)())

    model = PPO(
        "MlpPolicy",
        train_env,
        n_steps=int(ppo_cfg["n_steps"]),
        batch_size=int(ppo_cfg["batch_size"]),
        n_epochs=int(ppo_cfg["n_epochs"]),
        learning_rate=float(ppo_cfg["learning_rate"]),
        gamma=float(ppo_cfg["gamma"]),
        gae_lambda=float(ppo_cfg["gae_lambda"]),
        clip_range=float(ppo_cfg["clip_range"]),
        ent_coef=float(ppo_cfg["ent_coef"]),
        vf_coef=float(ppo_cfg["vf_coef"]),
        max_grad_norm=float(ppo_cfg["max_grad_norm"]),
        policy_kwargs={"net_arch": list(ppo_cfg["net_arch"])},
        tensorboard_log=str(out / "tb"),
        device=str(run_cfg["device"]),
        seed=seed,
        verbose=1,
    )
    # progress.csv beside the checkpoints keeps the training-health numbers
    # (train/explained_variance, train/approx_kl) readable without TensorBoard.
    model.set_logger(configure(str(out), ["stdout", "csv", "tensorboard"]))
    if args.init is not None:
        # Weights only: the hyperparameters and reward are this run's own.
        model.set_parameters(str(args.init), exact_match=True, device=model.device)

    class SaturationCallback(BaseCallback):
        """Logs the share of raw vx samples below -1 after each rollout.

        Those all clip to standstill and earn the same reward, so a growing
        share means the policy is drifting into a region with no gradient
        back out: the stall seen at the start of long routes.
        """

        def _on_step(self) -> bool:
            return True

        def _on_rollout_end(self) -> None:
            vx = self.model.rollout_buffer.actions[..., 0]
            self.logger.record("health/vx_below_min", float((vx < -1.0).mean()))

    callbacks = [
        SaturationCallback(),
        EvalCallback(
            eval_env,
            best_model_save_path=str(out / "best"),
            log_path=str(out / "best"),
            # Divided by n_envs because SB3 counts callback frequency in
            # per-worker steps, not total steps.
            eval_freq=max(1, int(cfg["eval"]["every"]) // n_envs),
            n_eval_episodes=int(cfg["eval"]["episodes"]),
            deterministic=True,
        ),
        CheckpointCallback(
            save_freq=max(1, int(cfg["checkpoint"]["every"]) // n_envs),
            save_path=str(out / "checkpoints"),
            name_prefix="rover",
        ),
    ]

    print(f"run dir: {out}")
    print(f"tensorboard --logdir {out / 'tb'}")
    try:
        model.learn(total_timesteps=timesteps, callback=callbacks, progress_bar=False)
    except KeyboardInterrupt:
        print("\ninterrupted, saving what we have")
    finally:
        model.save(str(out / "final"))
        train_env.close()
        eval_env.close()

    print(f"saved {out / 'final.zip'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
