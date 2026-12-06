"""Watch a trained policy drive, in MuJoCo's viewer.

    env -u PYTHONPATH ../../../.venvs/rl_train/bin/python eval/play.py \
        runs/rover_ppo_20261111_220000/best/best_model.zip

Add `--blind --speed-scale 0.6` to drive it as `rl_bridge` does on the rover.

Training itself cannot be watched: it runs 12 subprocess workers, each with
its own model and its own episode, so there is no single thing to look at.
Watch a checkpoint instead. Checkpoints land every 250 k steps, so a run can
be inspected while it is still going.

Needs the Jetson's own display. Over SSH the viewer has no GL context; use
`--frames` to write PNGs instead.

Keys in the viewer: space pauses, and the usual MuJoCo bindings apply.
Press Tab for the UI panels.

The bottom-left overlay carries the commanded and measured BODY twist. Read
that rather than MuJoCo's own panels: the rover runs on world-frame slide
joints, so the `qvel` in those panels swaps x for y as it turns.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from dataclasses import replace
from itertools import pairwise
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from envs import scenarios
from envs.lidar import LidarSpec
from envs.rover_env import RoverEnv

#: Route drawn slightly above the floor so it is not hidden by it.
ROUTE_Z: float = 0.02
ROUTE_RGBA: tuple[float, float, float, float] = (0.1, 0.8, 0.3, 1.0)
GOAL_RGBA: tuple[float, float, float, float] = (0.9, 0.2, 0.8, 1.0)


#: Below this a twist reads as standing still rather than drifting, m/s and
#: rad/s. Just above the measured noise floor from the bags.
STILL: float = 0.005


def _sense(value: float, positive: str, negative: str) -> str:
    """Name the direction of one axis, or "-" when it is not moving."""
    if value > STILL:
        return positive
    return negative if value < -STILL else "-"


def twist_overlay(env: RoverEnv) -> list[tuple]:
    """Both body twists and the envelope, as viewer overlay text.

    BODY frame, unlike MuJoCo's own panels. The rover is modelled on
    world-frame slide joints, so the `qvel` those panels show swaps x for y
    as the rover turns and reads as motion that is not happening.

    Signs follow REP-103: +vx ahead, +vy to the rover's left, +wz
    counterclockwise seen from above. Reading only, so nothing here can
    affect what the policy sees or what the reward scores.
    """
    commanded, measured = env.commanded, env.measured
    low, high = env.limits.min_velocity, env.limits.max_velocity
    values = (
        f"vx {commanded[0]:+.3f}   vy {commanded[1]:+.3f}   wz {commanded[2]:+.3f}\n"
        f"vx {measured[0]:+.3f}   vy {measured[1]:+.3f}   wz {measured[2]:+.3f}\n"
        f"{_sense(measured[0], 'forward', 'back'):<9}"
        f"{_sense(measured[1], 'left', 'right'):<9}"
        f"{_sense(measured[2], 'ccw', 'cw')}\n"
        f"vx {low[0]:+.2f} to {high[0]:+.2f}   vy +/-{high[1]:.2f}   "
        f"wz +/-{high[2]:.2f}   (no reverse)"
    )
    return [
        (
            mujoco.mjtFontScale.mjFONTSCALE_150,
            mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
            "commanded\nmeasured\nmoving\nenvelope",
            values,
        )
    ]


def draw_route(scene: mujoco.MjvScene, route: list, goal: np.ndarray) -> None:
    """Add the planned route and goal to the viewer's user scene.

    Without this the rover appears to wander: the route it is being rewarded
    for following is otherwise invisible, which makes the behaviour impossible
    to judge.

    Args:
        scene: The viewer's `user_scn`, cleared and refilled each frame.
        route: Route poses to connect.
        goal: Goal position as (x, y).
    """
    for a, b in pairwise(route):
        if scene.ngeom >= scene.maxgeom:
            break
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            np.zeros(3),
            np.zeros(3),
            np.zeros(9),
            np.array(ROUTE_RGBA, dtype=np.float32),
        )
        mujoco.mjv_connector(
            geom,
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            0.015,
            np.array([a.x, a.y, ROUTE_Z]),
            np.array([b.x, b.y, ROUTE_Z]),
        )
        scene.ngeom += 1

    if scene.ngeom < scene.maxgeom:
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_SPHERE,
            np.array([0.10, 0.10, 0.10]),
            np.array([goal[0], goal[1], 0.10]),
            np.eye(3).ravel(),
            np.array(GOAL_RGBA, dtype=np.float32),
        )
        scene.ngeom += 1


def build_env(args: argparse.Namespace) -> RoverEnv:
    """Construct the environment named on the command line."""
    if args.scenario.endswith(".yaml"):
        scenario = scenarios.map_scenario(Path(args.scenario).expanduser().resolve())
    else:
        scenario = (
            next((s for s in scenarios.SUITE if s.name == args.scenario), None)
            or scenarios.Scenario()
        )
    if args.time_limit is not None:
        scenario = replace(scenario, time_limit=args.time_limit)
    return RoverEnv(
        scenario=scenario,
        lidar_spec=LidarSpec(beams=args.beams),
        blind_yaw_feedback=args.blind,
        speed_scale=(args.speed_scale, args.speed_scale),
        seed=args.seed,
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "policy", type=Path, nargs="?", help="a saved .zip; random if omitted"
    )
    ap.add_argument("--scenario", default="cluttered", help="suite name or map .yaml")
    ap.add_argument("--beams", type=int, default=60)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--episodes", type=int, default=5)
    ap.add_argument("--speed", type=float, default=1.0, help="x real time")
    ap.add_argument(
        "--time-limit",
        type=float,
        default=None,
        help="episode cap in seconds; large maps need more than the default 60 s",
    )
    ap.add_argument(
        "--blind",
        action="store_true",
        help="zero the two yaw-feedback channels, as rl_bridge does",
    )
    ap.add_argument(
        "--speed-scale",
        type=float,
        default=1.0,
        help="rl_bridge's speed_scale leash on the delivered twist, 0..1",
    )
    ap.add_argument(
        "--camera", default="chase", help="model camera name, or -1 for free"
    )
    ap.add_argument(
        "--stride",
        type=int,
        default=2,
        help="write every Nth frame; 2 gives ~10 fps from the 20.8 Hz loop",
    )
    ap.add_argument(
        "--frames",
        type=Path,
        default=None,
        help="write PNGs here instead of opening a window, for headless use",
    )
    args = ap.parse_args()

    env = build_env(args)
    predict = None
    if args.policy:
        from stable_baselines3 import PPO

        model = PPO.load(str(args.policy), device="cpu")
        predict = lambda obs: model.predict(obs, deterministic=True)[0]
        print(f"policy: {args.policy}")
    else:
        print("no policy given, driving randomly")

    if args.frames:
        return _record(env, predict, args)
    return _watch(env, predict, args)


def _outcome(info: dict, truncated: bool) -> str:
    """One line describing how an episode ended."""
    if info["is_success"]:
        verdict = "SUCCESS"
    elif info["collided"]:
        verdict = "COLLISION"
    else:
        verdict = "timeout" if truncated else "ended"
    return (
        f"{verdict}, route left {info['route_remaining']:.2f} m, "
        f"cross-track {info['cross_track']:+.2f} m"
    )


def _step(env: RoverEnv, predict, obs: np.ndarray) -> tuple:
    action = predict(obs) if predict else env.action_space.sample()
    return env.step(action)


def _watch(env: RoverEnv, predict, args: argparse.Namespace) -> int:
    """Drive every episode in ONE viewer window.

    The env compiles its model once and repositions obstacles in place, so
    the MjModel and MjData handed to the viewer stay valid for the whole run
    and the window does not have to be reopened per episode.

    Args:
        env: The environment to drive.
        predict: Maps an observation to an action.
        args: Parsed command line, for episode count and playback speed.

    Returns:
        Process exit status.
    """
    import mujoco.viewer

    obs, _info = env.reset(seed=args.seed)
    results: list[tuple[int, str]] = []
    with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
        for episode in range(args.episodes):
            if episode:
                obs, _info = env.reset(seed=args.seed + episode)
            # Redrawn per episode: the route and goal are new each time.
            viewer.user_scn.ngeom = 0
            draw_route(viewer.user_scn, env.route, env.goal)
            steps = 0
            while viewer.is_running():
                started = time.perf_counter()
                obs, _reward, terminated, truncated, info = _step(env, predict, obs)
                steps += 1
                viewer.set_texts(twist_overlay(env))
                viewer.sync()
                if terminated or truncated:
                    outcome = _outcome(info, truncated)
                    print(f"  episode {episode}: {steps} steps, {outcome}")
                    results.append((steps, outcome))
                    break
                # Pace to wall clock so the motion is readable.
                lag = env.dt / args.speed - (time.perf_counter() - started)
                if lag > 0:
                    time.sleep(lag)
            if not viewer.is_running():
                print("  window closed")
                break

    _summarise(results)
    return 0


def _summarise(results: list[tuple[int, str]]) -> None:
    """Print a tally, so a long run does not have to be read line by line."""
    if not results:
        return
    wins = sum("SUCCESS" in o for _, o in results)
    crashes = sum("COLLISION" in o for _, o in results)
    timeouts = sum("timeout" in o for _, o in results)
    mean = sum(s for s, _ in results) / len(results)
    print(
        f"\n  {len(results)} episodes: {wins} success, {crashes} collision, "
        f"{timeouts} timeout  ({100 * wins / len(results):.0f}% success, "
        f"mean {mean:.0f} steps)"
    )


def _record(env: RoverEnv, predict, args: argparse.Namespace) -> int:
    """Write PNG frames offscreen, for when there is no display."""
    args.frames.mkdir(parents=True, exist_ok=True)
    obs, _info = env.reset(seed=args.seed)
    written = 0
    with mujoco.Renderer(env.model, 720, 1280) as renderer:
        for episode in range(args.episodes):
            obs, info = env.reset(seed=args.seed + episode)
            step = 0
            while True:
                obs, _reward, terminated, truncated, info = _step(env, predict, obs)
                step += 1
                if step % args.stride == 0:
                    renderer.update_scene(env.data, camera=args.camera)
                    # The renderer's scene takes the same user geoms the
                    # viewer's does, so the route shows in recordings too.
                    draw_route(renderer.scene, env.route, env.goal)
                    _save(renderer.render(), args.frames / f"f{written:05d}.png")
                    written += 1
                if terminated or truncated:
                    print(f"  episode {episode}: {_outcome(info, truncated)}")
                    break
    print(f"wrote {written} frames to {args.frames}")
    return 0


def _save(pixels: np.ndarray, path: Path) -> None:
    """Write an RGB array as a PNG, without pulling in a video stack."""
    from PIL import Image

    Image.fromarray(pixels).save(path)


if __name__ == "__main__":
    status = main()
    # MuJoCo's passive viewer leaves a render thread that does not join before
    # interpreter teardown on aarch64, and it faults on memory freed out from
    # under it. Reproduced with a single viewer over a model that never
    # changes, so it is not about this script's model handling. Exiting
    # without teardown avoids the race; everything this tool produces is
    # already written and flushed by here.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(status)
