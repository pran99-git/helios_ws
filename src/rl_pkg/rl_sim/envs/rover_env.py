"""Gymnasium environment: drive the Helios rover to a point goal.

The action is a body twist, the same quantity `/cmd_vel` carries, so a trained
policy deploys without reinterpreting its own output. Commands pass through
the same acceleration limiter Nav2's `velocity_smoother` applies on hardware.

Imports nothing from ROS. The only MuJoCo use is the simulation itself.
"""

from __future__ import annotations

from typing import Any, ClassVar

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from envs import scenarios
from envs.deploy import (
    LOOKAHEADS,
    YAW_FEEDBACK_CHANNELS,
    ObservationContract,
    RateLimiter,
    VelocityLimits,
    assemble,
    blind,
    scale_action,
)
from envs.hardware import (
    CommandDelay,
    HardwareModel,
    PoseEstimator,
    TwistEstimator,
)
from envs.lidar import (
    UST10LX_DROPOUT,
    DepthFan,
    Lidar,
    LidarSpec,
    apply_dropout,
    forward_clearance,
    fuse,
)
from envs.reward import RewardWeights, step_reward
from envs.route import Pose2D, project, route_length

#: Physics steps per control step. The model runs at 4 ms, so 12 gives a
#: 48 ms control period, close to the 20 Hz the real controller runs at.
DEFAULT_DECIMATION: int = 12


class RoverEnv(gym.Env[np.ndarray, np.ndarray]):
    """Point-goal navigation with a downsampled laser scan.

    Observation is one flat vector, which is what SB3's MlpPolicy expects:

        [ fused scan / max_range   beams values, 1.0 is open space    ]
        [ route carrots            2 per lookahead, body frame, /L    ]
        [ remaining route / diag   1 value                            ]
        [ commanded twist          3 values, normalised               ]
        [ measured twist           3 values, normalised               ]

    THE POLICY SEES A ROUTE, NOT A GOAL. A distant goal bearing points through
    walls, and a policy steering by it drives into dead ends with no way to
    learn otherwise, because "this is a dead end" is not in the observation.
    Carrots along a planned route are what Nav2 will hand the real node, and
    what `subgoal_walker_node` already feeds the VLA policy.

    Each carrot is the body-frame offset to the route point that far ahead,
    divided by its own lookahead, so every component stays in -1..1 and a
    carrot never dominates the vector by being distant.

    The scan FUSES laser and depth, because Nav2's costmap does. Commanded
    and measured twist are both present: the gap between them is slip, load
    and latency, and a policy that cannot see it cannot compensate for it.

    REWARD IS COMPUTED ON TRUTH, OBSERVATION ON THE ESTIMATE. The policy sees
    the pose localisation would report, including its rare 6 m jumps, but is
    rewarded for where it actually went. Rewarding the estimate would teach it
    to exploit localisation error.

    Action is [vx, vy, wz] in -1..1, scaled to the rover's real envelope, then
    rate limited, scaled by the deployment leash and held back by the measured
    transport delay, in that order, which is the order rl_bridge and the
    rover apply them.
    """

    metadata: ClassVar[dict[str, list[str]]] = {"render_modes": []}

    def __init__(
        self,
        scenario: scenarios.Scenario | None = None,
        lidar_spec: LidarSpec | None = None,
        limits: VelocityLimits | None = None,
        weights: RewardWeights | None = None,
        blind_yaw_feedback: bool = False,
        speed_scale: tuple[float, float] = (1.0, 1.0),
        replan_period: float | None = None,
        replan_deviation: float = 1.0,
        decimation: int = DEFAULT_DECIMATION,
        mass_randomisation: float = 0.3,
        hardware: HardwareModel | None = None,
        seed: int | None = None,
    ) -> None:
        """Build the environment.

        Args:
            scenario: Task definition. Defaults to an empty 10x10 m room.
            lidar_spec: Scan geometry. Defaults to 60 beams over 270 degrees.
            limits: Velocity envelope. Defaults to the rover's real limits.
            weights: Reward coefficients.
            blind_yaw_feedback: Zero the commanded and measured yaw-rate
                channels, as rl_bridge does on the robot. Default False
                because every banked score in eval/regression.py was
                measured without it; set it True to train and score the
                configuration that actually deploys.
            speed_scale: Range for rl_bridge's `speed_scale`, drawn once per
                episode. It scales the twist the wheels receive but not the
                commanded-twist channel, so on the robot the policy asks for
                one yaw rate and gets less. (1.0, 1.0) is no leash.
            replan_period: Seconds between routes, planned from the
                ESTIMATED pose as rl_bridge does. None plans once per
                episode, which is what every banked score was measured with.
            replan_deviation: Offset from the route, metres, that triggers a
                replan before the period is up. Used only with
                `replan_period`.
            decimation: Physics steps per control step.
            mass_randomisation: Fractional spread applied to body mass each
                reset. The model's mass is an estimate, so this converts that
                uncertainty into robustness instead of a fixed bias.
            hardware: Latency, noise and localisation-failure model. Defaults
                to the values measured from datasets/vla_runs.
            seed: Seed for the episode generator.

        Raises:
            ValueError: If `decimation` is below 1.
        """
        if decimation < 1:
            raise ValueError("decimation must be at least 1")
        if not 0.0 < speed_scale[0] <= speed_scale[1]:
            raise ValueError("speed_scale must be a positive ascending range")
        if replan_period is not None and replan_period <= 0.0:
            raise ValueError("replan_period must be positive")

        self._scenario = scenario or scenarios.Scenario()
        self._spec = lidar_spec or LidarSpec()
        self._limits = limits or VelocityLimits()
        self._weights = weights or RewardWeights()
        # Matched to the robot when set: the policy is otherwise fitted to
        # two inputs rl_bridge forces to zero before every inference.
        self._blinded = YAW_FEEDBACK_CHANNELS if blind_yaw_feedback else ()
        self._speed_range = speed_scale
        self._replan_period = replan_period
        self._replan_deviation = replan_deviation
        self._decimation = decimation
        self._mass_randomisation = mass_randomisation
        self._hardware = hardware or HardwareModel()
        self._rng = np.random.default_rng(seed)

        # Compiled ONCE for the whole lifetime of the env. Reset repositions
        # obstacles in place rather than rebuilding, so every handle below
        # stays valid and a viewer can follow the env across episodes.
        self._from_map = self._scenario.map_yaml is not None
        layout = scenarios.sample_obstacles(self._scenario, self._rng)
        self._layout = layout
        self._model = self._compile(layout)
        self._data = mujoco.MjData(self._model)
        self._lidar = Lidar(self._model, "laser", "base_link", self._spec)
        self._depth = DepthFan(self._model, "zed_mount", "base_link", self._spec)
        self._nominal_mass = float(self._model.body_mass[1])

        # Looked up by name, never assumed: the joint order in helios.xml is
        # load-bearing and has changed once already.
        self._adr = {
            name: int(
                self._model.jnt_qposadr[
                    mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, name)
                ]
            )
            for name in ("slide_x", "slide_y", "hinge_z")
        }
        self._base = mujoco.mj_name2id(
            self._model, mujoco.mjtObj.mjOBJ_BODY, "base_link"
        )
        # Obstacle handles, cached once. A scenario's obstacle COUNT is fixed
        # (scenario.obstacles + n_random + n_low), so only their poses and
        # sizes vary per episode, and both are mutable on a compiled model.
        self._obstacle_bodies = [
            mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_BODY, f"obstacle_{i}")
            for i in range(len(layout))
        ]
        self._obstacle_geoms = [
            mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_GEOM, f"obstacle_{i}_geom"
            )
            for i in range(len(layout))
        ]

        self._dt = self._model.opt.timestep * decimation
        self._rate = RateLimiter(self._limits, self._dt)
        self._delay = CommandDelay(self._draw_delay())
        self._speed_scale = 1.0
        self._twist_estimator = TwistEstimator(
            self._hardware,
            np.abs(np.asarray(self._limits.max_velocity)),
            self._rng,
        )
        self._pose_estimator = PoseEstimator(self._hardware, self._dt, self._rng)

        self._goal = np.zeros(2)
        self._carrot_bearing = 0.0
        self._measured_twist = np.zeros(3)
        self._route: list[Pose2D] = []
        self._route_length = 0.0
        self._planner: scenarios.GridPlanner | None = None
        self._route_at = 0.0
        # The previous step's inputs, kept so a replan can re-score the
        # step's starting point against the route that replaced it.
        self._last_truth = np.zeros(3)
        self._last_estimate = np.zeros(3)
        self._last_ranges = np.zeros(self._spec.beams)
        self._previous_remaining = 0.0
        self._previous_action = np.zeros(3)
        self._elapsed = 0.0
        # Normaliser for the goal-distance observation: the longest journey
        # possible in this world.
        extent = (
            scenarios.grid_for(self._scenario).extent
            if self._from_map
            else tuple(2.0 * b for b in self._scenario.bounds)
        )
        self._diagonal = float(np.linalg.norm(extent))

        # Built from the same spec and limits the simulation runs on, so the
        # vector the policy trains against and the one the ROS node will
        # assemble differ only in where their numbers came from.
        self._contract = ObservationContract(
            diagonal=self._diagonal,
            beams=self._spec.beams,
            fov=self._spec.fov,
            max_range=self._spec.max_range,
            lookaheads=LOOKAHEADS,
            limits=self._limits,
        )

        self.action_space = spaces.Box(-1.0, 1.0, (3,), dtype=np.float32)
        self.observation_space = spaces.Box(
            -1.0, 1.0, (self._contract.dim,), dtype=np.float32
        )

    def _draw_delay(self) -> tuple[int, int, int]:
        """Draw this episode's transport delay, [vx, vy, wz] in periods.

        Redrawn per episode: a policy tuned to one latency will not survive
        the spread measured on hardware. Yaw has its own, longer range.
        """
        lo, hi = self._hardware.delay_steps
        linear = int(self._rng.integers(lo, hi + 1))
        lo, hi = self._hardware.yaw_delay_steps
        return (linear, linear, int(self._rng.integers(lo, hi + 1)))

    def _replan(self, estimated: np.ndarray) -> None:
        """Replace the route with one from the estimated pose, if one is due.

        rl_bridge asks Nav2 for a fresh route every `replan_period` seconds,
        or sooner once the rover strays `replan_deviation` from it, always
        from the pose localisation reports. Each new route re-anchors the
        carrots, which the policy otherwise never sees during training.

        The step's starting point is re-scored on the new route, so progress
        and alignment for this step compare like with like rather than
        paying out for the route changing underneath the rover.

        Args:
            estimated: The pose localisation reports after this step.
        """
        if self._replan_period is None or self._planner is None:
            return
        offset = project(self._route, float(estimated[0]), float(estimated[1])).offset
        due = self._elapsed - self._route_at >= self._replan_period
        if not due and abs(offset) <= self._replan_deviation:
            return
        self._route_at = self._elapsed
        try:
            route = self._planner.plan(estimated[:2], self._goal)
        except RuntimeError:
            # The bridge keeps driving the old route when the planner
            # refuses, and so does this.
            return
        self._route = route
        self._route_length = route_length(route)
        before = project(route, float(self._last_truth[0]), float(self._last_truth[1]))
        self._previous_remaining = max(0.0, self._route_length - before.arc)
        self._carrot_bearing = assemble(
            self._contract,
            self._last_ranges,
            self._last_estimate,
            route,
            self._route_length,
            self._rate.current,
            self._measured_twist,
        ).carrot_bearing

    def _place_obstacles(self, layout: tuple[scenarios.Obstacle, ...]) -> None:
        """Move this episode's obstacles without recompiling the model.

        Writing `body_pos` and `geom_size` is enough: the obstacles are
        static bodies, so `mj_forward` derives their world poses from those
        fields. Mutating `geom_pos` instead does nothing, because a geom's
        position is relative to its body.

        Recompiling cost 35 ms per reset and, worse, handed back a NEW
        MjModel and MjData every episode, which no viewer can follow. This
        costs nothing measurable and keeps one model alive for the whole run.

        Args:
            layout: This episode's obstacles, same length as at construction.
        """
        for body, geom, ob in zip(
            self._obstacle_bodies, self._obstacle_geoms, layout, strict=True
        ):
            half_z = ob.top / 2.0
            self._model.body_pos[body] = [ob.pos[0], ob.pos[1], half_z]
            self._model.geom_size[geom] = [
                ob.half_extent[0],
                ob.half_extent[1],
                half_z,
            ]

    def _draw_free_pose(
        self, planner: scenarios.GridPlanner, truth: tuple[scenarios.Obstacle, ...]
    ) -> np.ndarray:
        """Draw a pose the planner can route from that is also really clear.

        Args:
            planner: Supplies the believed-reachable cells.
            truth: The obstacles actually present.

        Returns:
            A position clear of the true obstacles, in metres.
        """
        need = scenarios.FOOTPRINT_RADIUS + 0.10
        for _ in range(200):
            point = scenarios.sample_pose(planner, self._rng)
            if all(ob.clearance_to(point) >= need for ob in truth):
                return point
        # Every draw was blocked by something unmapped, which means the
        # staleness is set too high for this layout to be startable.
        return point

    def _true_pose(self) -> np.ndarray:
        """Ground-truth world [x, y, yaw].

        Position comes from `xpos`, NOT from the slide joints. With the hinge
        ahead of them the slides translate along a ROTATED axis, so their
        qpos values are body-frame displacements and only agree with world
        coordinates at zero yaw. Reading them as world position sends the
        rover apparently off the map while it is really driving in circles.
        """
        return np.array(
            [
                self._data.xpos[self._base][0],
                self._data.xpos[self._base][1],
                self._data.qpos[self._adr["hinge_z"]],
            ]
        )

    def _true_twist(self) -> np.ndarray:
        """Ground-truth BODY twist [vx, vy, wz].

        The slides are world-frame, so their velocities are rotated back
        through the current yaw. Body frame is what `/cmd_vel` carries and
        what the observation needs.
        """
        v = self._data.qvel
        world = np.array([v[self._adr["slide_x"]], v[self._adr["slide_y"]]])
        yaw = float(self._data.qpos[self._adr["hinge_z"]])
        cos_yaw, sin_yaw = np.cos(-yaw), np.sin(-yaw)
        return np.array(
            [
                cos_yaw * world[0] - sin_yaw * world[1],
                sin_yaw * world[0] + cos_yaw * world[1],
                v[self._adr["hinge_z"]],
            ]
        )

    def _to_world(self, body_twist: np.ndarray) -> np.ndarray:
        """Rotate a body twist into the world frame the slides act in.

        Args:
            body_twist: [vx, vy, wz] in the rover's own frame.

        Returns:
            The same command with its linear part expressed in world axes.
        """
        yaw = float(self._data.qpos[self._adr["hinge_z"]])
        cos_yaw, sin_yaw = np.cos(yaw), np.sin(yaw)
        return np.array(
            [
                cos_yaw * body_twist[0] - sin_yaw * body_twist[1],
                sin_yaw * body_twist[0] + cos_yaw * body_twist[1],
                body_twist[2],
            ]
        )

    def _compile(self, layout: tuple[scenarios.Obstacle, ...]) -> mujoco.MjModel:
        """Compile the world, from a saved map or from generated obstacles.

        Args:
            layout: Obstacles, ignored when the scenario carries a map.

        Returns:
            The compiled model.
        """
        if self._from_map:
            return scenarios.build_from_map(self._scenario)
        return scenarios.build(self._scenario, layout)

    @property
    def dt(self) -> float:
        """Control period in seconds."""
        return self._dt

    @property
    def model(self) -> mujoco.MjModel:
        """The compiled model, for a viewer to render.

        Recompiled on reset when the layout varies, so a viewer must re-read
        this after every reset rather than holding the first one.
        """
        return self._model

    @property
    def data(self) -> mujoco.MjData:
        """Current simulation state, for a viewer to render."""
        return self._data

    @property
    def obstacles(self) -> tuple[scenarios.Obstacle, ...]:
        """This episode's TRUE obstacles, which the planner may not share.

        Under a stale map the planner routes around where obstacles were
        believed to be, so this is the only way to ask what is actually
        there.
        """
        return self._layout

    @property
    def route(self) -> list[Pose2D]:
        """This episode's planned route, for a viewer to draw."""
        return list(self._route)

    @property
    def goal(self) -> np.ndarray:
        """This episode's goal as (x, y) in metres."""
        return self._goal.copy()

    @property
    def commanded(self) -> np.ndarray:
        """Body twist last sent to the wheels, [vx, vy, wz].

        Post rate-limiter, so it is what `/cmd_vel` would carry and also
        observation channels 67 to 69. A copy, because the limiter keeps
        mutating its own array.
        """
        return self._rate.current.copy()

    @property
    def measured(self) -> np.ndarray:
        """Body twist the observation reports, [vx, vy, wz].

        Carries the simulated sensor noise and lag, so it differs from
        `commanded` by the slip the policy is trained to expect.
        """
        return self._measured_twist.copy()

    @property
    def limits(self) -> VelocityLimits:
        """The envelope the action maps onto."""
        return self._limits

    @property
    def contract(self) -> ObservationContract:
        """What this env's observation vector means, for a deployed policy."""
        return self._contract

    def _sense(self) -> np.ndarray:
        """Produce the fused scan the policy sees.

        Laser and depth are merged by taking the nearer per bin, matching the
        local costmap's `observation_sources: scan zed_cloud`. Dropout is
        applied after fusion, since a dropped laser beam can still be covered
        by the camera.

        Returns:
            Fused ranges in metres, one per beam.
        """
        laser = self._lidar.scan(self._model, self._data)
        depth = self._depth.ranges(self._model, self._data)
        merged = fuse(laser, depth, self._depth.bins)
        return apply_dropout(merged, UST10LX_DROPOUT, self._spec.max_range, self._rng)

    def _observe(self, ranges: np.ndarray, pose: np.ndarray) -> np.ndarray:
        """Assemble the observation vector.

        Args:
            ranges: Fused scan in metres.
            pose: The ESTIMATED pose [x, y, yaw], not ground truth. The policy
                navigates on what localisation tells it.

        Returns:
            The observation vector.
        """
        observation = assemble(
            self._contract,
            ranges,
            pose,
            self._route,
            self._route_length,
            self._rate.current,
            self._measured_twist,
        )
        self._carrot_bearing = observation.carrot_bearing
        return blind(observation.vector, self._blinded)

    def _collided(self) -> bool:
        """Whether the footprint is touching anything this step."""
        return self._data.ncon > 0

    def reset(
        self, *, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[np.ndarray, dict[str, Any]]:
        """Start a new episode with a fresh layout, start pose and goal.

        Args:
            seed: Reseeds the episode generator when given.
            options: Unused, present for the Gymnasium API.

        Returns:
            The first observation and an info dict.
        """
        super().reset(seed=seed)
        if seed is not None:
            # Reseeded IN PLACE, not rebound. The twist and pose estimators
            # hold a reference to this generator from construction, so
            # assigning a new one here left their noise unseeded and the
            # same seed produced different episodes.
            self._rng.bit_generator.state = np.random.default_rng(
                seed
            ).bit_generator.state

        layout = scenarios.sample_obstacles(self._scenario, self._rng)
        self._layout = layout
        mujoco.mj_resetData(self._model, self._data)
        if self._obstacle_bodies:
            self._place_obstacles(layout)

        if self._mass_randomisation > 0.0:
            spread = self._mass_randomisation
            self._model.body_mass[1] = self._nominal_mass * float(
                self._rng.uniform(1.0 - spread, 1.0 + spread)
            )

        # The planner gets the map's BELIEF, which may be stale; MuJoCo has
        # the truth. The gap between them is the policy's job.
        believed = scenarios.stale_layout(layout, self._scenario, self._rng)
        planner = scenarios.planner_for(self._scenario, believed)

        # Poses come from the planner's reachable set so a route always
        # exists, but must also be clear in TRUTH: a believed-free cell can
        # be where an unmapped obstacle actually sits.
        start = self._draw_free_pose(planner, layout)
        for _ in range(100):
            self._goal = self._draw_free_pose(planner, layout)
            if np.linalg.norm(self._goal - start) >= self._scenario.min_goal_distance:
                break

        # The route is what the policy is rewarded for following, so a
        # scenario the planner cannot solve is not a usable episode. Redraw
        # rather than train on an impossible one.
        self._route = planner.plan(start, self._goal)
        self._route_length = route_length(self._route)
        self._planner = planner
        self._route_at = 0.0

        # The slides are world axes, so a start pose is written directly.
        self._data.qpos[self._adr["hinge_z"]] = self._rng.uniform(-np.pi, np.pi)
        self._data.qpos[self._adr["slide_x"]] = start[0]
        self._data.qpos[self._adr["slide_y"]] = start[1]
        self._data.qvel[:] = 0.0
        self._rate.reset()
        self._delay = CommandDelay(self._draw_delay())
        self._speed_scale = float(self._rng.uniform(*self._speed_range))
        self._twist_estimator.reset()
        self._pose_estimator.reset()
        self._measured_twist = np.zeros(3)
        self._previous_action = np.zeros(3)
        self._elapsed = 0.0
        mujoco.mj_forward(self._model, self._data)

        arc = project(self._route, float(start[0]), float(start[1])).arc
        self._previous_remaining = max(0.0, self._route_length - arc)
        truth = self._true_pose()
        estimated = self._pose_estimator.estimate(truth)
        ranges = self._sense()
        self._last_truth, self._last_estimate, self._last_ranges = (
            truth,
            estimated,
            ranges,
        )
        return self._observe(ranges, estimated), {
            "goal": self._goal.copy(),
            "route_length": self._route_length,
            "delay_steps": self._delay.steps,
            "tracking_scale": self._twist_estimator.scale,
            "speed_scale": self._speed_scale,
        }

    def step(
        self, action: np.ndarray
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        """Apply one control step.

        Args:
            action: Desired twist in -1..1 as [vx, vy, wz].

        Returns:
            Observation, reward, terminated, truncated, info.
        """
        # Order matches the real path: the smoother runs on the Jetson, then
        # the command crosses serial and the RoboClaw PID, which is the delay.
        clipped = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        twist = self._rate.step(scale_action(clipped, self._limits))
        # Rate limiting, the leash and the transport delay all act on the
        # BODY command, as they do on the real rover; only the final actuator
        # write is in world axes, because that is the frame the slides move
        # in. The leash is applied after the limiter, as rl_bridge does, so
        # the commanded channel keeps the unscaled twist.
        sent = self._delay.push(twist * self._speed_scale)
        self._data.ctrl[:] = self._to_world(sent)

        collided = False
        for _ in range(self._decimation):
            mujoco.mj_step(self._model, self._data)
            # Checked every physics step, not just the last: a glancing
            # contact can start and clear inside one control period.
            collided = collided or self._collided()

        self._elapsed += self._dt
        self._measured_twist = self._twist_estimator.estimate(self._true_twist())
        truth = self._true_pose()
        estimated = self._pose_estimator.estimate(truth)

        # Truth, for the reward.
        x, y = float(truth[0]), float(truth[1])
        distance = float(np.linalg.norm(self._goal - truth[:2]))
        ranges = self._sense()
        nearest = float(ranges.min())
        self._replan(estimated)
        ahead = forward_clearance(ranges, self._spec)
        reached = distance <= self._scenario.goal_tolerance

        # Progress is arc length closed ALONG the route, not straight-line
        # distance to the goal. Straight-line progress rewards driving into
        # a dead end whose mouth faces the goal; route progress does not,
        # because the route goes around it.
        projection = project(self._route, x, y)
        left = max(0.0, self._route_length - projection.arc)

        # Observed before the reward is scored: the alignment term needs
        # the bearing on both sides of the step, and _observe is what
        # recomputes it.
        previous_bearing = self._carrot_bearing
        observation = self._observe(ranges, estimated)

        reward, terms = step_reward(
            previous_distance=self._previous_remaining,
            distance=left,
            nearest_obstacle=nearest,
            # Truth, not the estimate: this term anticipates the collision,
            # which is decided by the physics rather than by what the EKF
            # reports.
            forward_speed=float(self._true_twist()[0]),
            cross_track=float(projection.offset),
            twist=twist,
            action=clipped,
            previous_action=self._previous_action,
            # Last step's bearing: that is the observation the policy
            # actually chose this action from, so it is what the action
            # should be judged against.
            bearing=previous_bearing,
            next_bearing=self._carrot_bearing,
            reached=reached,
            collided=collided,
            weights=self._weights,
        )

        self._previous_remaining = left
        self._previous_action = clipped
        self._last_truth, self._last_estimate, self._last_ranges = (
            truth,
            estimated,
            ranges,
        )
        truncated = self._elapsed >= self._scenario.time_limit

        info: dict[str, Any] = {
            "distance": distance,
            "route_remaining": left,
            "cross_track": projection.offset,
            "nearest_obstacle": nearest,
            "forward_clearance": ahead,
            "is_success": reached,
            "collided": collided,
            "localisation_lost": self._pose_estimator.lost,
            "pose_error": float(np.linalg.norm(estimated[:2] - truth[:2])),
            "reward_terms": terms,
        }
        return observation, reward, reached or collided, truncated, info
