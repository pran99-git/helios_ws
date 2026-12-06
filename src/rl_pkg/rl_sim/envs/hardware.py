"""Models the rover's real command and estimation behaviour.

Every constant here was measured from the bags in `datasets/vla_runs/`, not
guessed, except WHEEL_SLIP, which is marked as an estimate. The simulator reproduces the OBSERVATION the policy sees, not the
pipeline that produces it, so none of this reimplements the EKF: it reproduces
the EKF's output characteristics.

The measurements, for the record:

| quantity                        | measured                          |
|---------------------------------|-----------------------------------|
| cmd_vel -> odometry lag, vx     | 230 ms (r = 0.98-1.00, 9 runs)    |
| cmd_vel -> odometry lag, wz     | 300 ms                            |
| cmd_vel_rl -> odometry delay, wz | 264 ms, p10 252, p90 288 (RL run) |
| dead time to 25% of a step, vx  | 160 ms median, p10 41, p90 263    |
| settled twist noise sd          | 0.0009, 0.0022, 0.0037            |
| steady-state tracking odom/cmd  | 1.04                              |
| EKF impulse spikes              | 0.03-0.06% of samples, to 8.6 m/s |
| spike decay                     | 0.79 per 33 ms sample             |
| map->odom correction            | 12 mm median every 0.27 s         |
| worst map->odom jump            | 6.14 m                            |

Imports nothing from ROS or MuJoCo.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

#: Settled noise on the fused twist, [vx, vy, wz], m/s and rad/s. Measured
#: 1 s after the last command over 153,931 samples, impulse spikes excluded.
TWIST_NOISE_SD: tuple[float, float, float] = (0.0009, 0.0022, 0.0037)

#: Odometry reports 4% more than commanded at steady state.
TRACKING_SCALE: float = 1.04

#: Fraction of each commanded axis the wheels deliver, [vx, vy, wz] as
#: (low, high). Mecanum rollers lose most sideways, so vy spreads widest.
#: Estimates from the 20-30% slip typical of mecanum bases; not measured.
WHEEL_SLIP: tuple[tuple[float, float], ...] = ((0.95, 1.00), (0.70, 1.00), (0.90, 1.00))


@dataclass(frozen=True)
class HardwareModel:
    """Randomisation ranges for one episode's hardware behaviour.

    Ranges rather than point values because the measurements spread widely
    and a policy that relies on one particular latency will not survive the
    others. Each episode draws once from these.

    Attributes:
        delay_steps: Inclusive range of control periods of dead time on the
            linear axes. The measured vx dead time of 41 to 263 ms is 1 to 5
            periods at 48 ms.
        yaw_delay_steps: The same for wz, which lags further: a delay fitted
            to the live RL run put yaw at 264 ms (p10 252, p90 288) against
            180 ms for vx. 4 to 7 periods is 192 to 336 ms. The heading loop
            closes through this lag, so training on the linear range left
            the policy steering with about half the delay it meets on the
            ground.
        twist_noise_sd: Per-axis noise on the reported twist.
        slip: Per-axis range for the fraction of the command the wheels
            deliver, drawn per episode. The policy sees the shortfall as the
            gap between its commanded and measured twist.
        tracking_scale: Range for the odometry's steady-state gain.
        spike_probability: Chance per sample of an EKF impulse starting.
        spike_magnitude: Range of the initial impulse, as a multiple of the
            axis limit. Measured peak was 21x on vx.
        spike_decay: Per-sample decay of an active impulse.
        pose_correction_period: How long one localisation correction
            stays in force, seconds. AMCL publishes a new map->odom about
            every 0.27 s, so the jitter is a step function at that cadence,
            NOT white noise per control step. Redrawing it every 48 ms
            multiplied its high-frequency content 5.6x and taught the
            policy to chase it: the wz command flipped sign three times a
            second and the rover visibly weaved down straight routes.
        pose_jitter_sd: Noise on the pose estimate, metres. The median
            map->odom correction, since AMCL nudges every 0.27 s and the
            error never integrates far.
        pose_jump_probability: Chance per control step of a relocalisation
            jump starting.
        pose_jump_magnitude: Range of that jump, metres. The tail reached
            6.14 m, which is AMCL converging confidently wrong.
        pose_jump_duration: Range of how long a jump persists, seconds.
    """

    delay_steps: tuple[int, int] = (1, 5)
    yaw_delay_steps: tuple[int, int] = (4, 7)
    twist_noise_sd: tuple[float, float, float] = TWIST_NOISE_SD
    slip: tuple[tuple[float, float], ...] = WHEEL_SLIP
    tracking_scale: tuple[float, float] = (1.00, 1.08)
    spike_probability: float = 5e-4
    spike_magnitude: tuple[float, float] = (2.0, 21.0)
    spike_decay: float = 0.79
    pose_correction_period: float = 0.27
    pose_jitter_sd: float = 0.012
    pose_jump_probability: float = 2e-4
    pose_jump_magnitude: tuple[float, float] = (0.20, 6.14)
    pose_jump_duration: tuple[float, float] = (0.5, 5.0)

    def __post_init__(self) -> None:
        for name in ("delay_steps", "yaw_delay_steps"):
            lo, hi = getattr(self, name)
            if lo < 0 or hi < lo:
                raise ValueError(f"{name} must be a non-negative ascending range")
        if not 0.0 <= self.spike_probability <= 1.0:
            raise ValueError("spike_probability must be a probability")
        if not 0.0 < self.spike_decay < 1.0:
            raise ValueError("spike_decay must be in (0, 1)")
        if len(self.slip) != 3 or any(
            not 0.0 < lo <= hi <= 1.0 for lo, hi in self.slip
        ):
            raise ValueError("slip must give three ascending ranges inside (0, 1]")


class CommandDelay:
    """Holds commands back by a whole number of control periods, per axis.

    The rover's 160 to 300 ms of dead time is transport delay through serial,
    the RoboClaw PID and the EKF. A delay line reproduces that; a first-order
    lag does not, because dead time has no response at all for its duration.
    """

    def __init__(self, steps: int | Sequence[int], width: int = 3) -> None:
        """Initialise an empty delay line.

        Args:
            steps: Control periods of delay, one per axis, or a single value
                for every axis. Zero passes that axis straight through.
            width: Length of each command vector.

        Raises:
            ValueError: If any delay is negative, or `steps` does not match
                `width`.
        """
        per_axis = (
            [int(steps)] * width
            if isinstance(steps, int | np.integer)
            else [int(s) for s in steps]
        )
        if len(per_axis) != width:
            raise ValueError(f"expected {width} delays, got {len(per_axis)}")
        if any(s < 0 for s in per_axis):
            raise ValueError("steps must not be negative")
        self._steps = tuple(per_axis)
        self._width = width
        self.reset()

    @property
    def steps(self) -> tuple[int, ...]:
        """Control periods of delay applied, per axis."""
        return self._steps

    def reset(self) -> None:
        """Clear the line, as if the rover had been stationary."""
        self._history = [np.zeros(self._width) for _ in range(max(self._steps))]

    def push(self, command: np.ndarray) -> np.ndarray:
        """Submit a command and get the one that now takes effect.

        Args:
            command: The new command.

        Returns:
            Per axis, the value issued that axis's delay periods ago.
        """
        self._history.append(np.asarray(command, dtype=np.float64).copy())
        # history[-1] is this command, history[-1 - k] the one k periods ago.
        out = np.array(
            [self._history[-1 - k][axis] for axis, k in enumerate(self._steps)]
        )
        del self._history[: len(self._history) - max(self._steps) - 1]
        return out


class TwistEstimator:
    """Turns the true body twist into what the EKF would report.

    Three effects, in the order they occur physically: a steady-state gain
    error, additive noise, and the occasional impulse spike that decays away.
    """

    def __init__(
        self,
        model: HardwareModel,
        limits: np.ndarray,
        rng: np.random.Generator,
    ) -> None:
        """Draw this episode's gain and prepare the spike state.

        Args:
            model: Randomisation ranges.
            limits: Per-axis velocity magnitudes, used to scale spikes.
            rng: Source of randomness.
        """
        self._model = model
        self._limits = np.asarray(limits, dtype=np.float64)
        self._rng = rng
        self._scale = rng.uniform(*model.tracking_scale)
        self._spike = np.zeros(3)

    @property
    def scale(self) -> float:
        """This episode's steady-state gain error."""
        return float(self._scale)

    @property
    def spiking(self) -> bool:
        """Whether an impulse is currently decaying."""
        return bool(np.any(np.abs(self._spike) > 1e-6))

    def reset(self) -> None:
        """Clear any active spike and redraw the gain."""
        self._scale = self._rng.uniform(*self._model.tracking_scale)
        self._spike = np.zeros(3)

    def estimate(self, true_twist: np.ndarray) -> np.ndarray:
        """Report the twist for this control step.

        Args:
            true_twist: The simulator's exact [vx, vy, wz].

        Returns:
            The twist as the EKF would publish it.
        """
        m = self._model
        reported = self._scale * np.asarray(true_twist, dtype=np.float64)
        reported = reported + self._rng.normal(0.0, m.twist_noise_sd)

        # An impulse decays geometrically rather than ending abruptly, which
        # is what the bags show: 8.63 -> 7.11 -> 5.92 at 0.79 per sample.
        self._spike *= m.spike_decay
        if self._rng.random() < m.spike_probability:
            axis = self._rng.integers(3)
            sign = 1.0 if self._rng.random() < 0.5 else -1.0
            self._spike[axis] = (
                sign * self._rng.uniform(*m.spike_magnitude) * self._limits[axis]
            )
        return reported + self._spike


class PoseEstimator:
    """Turns the true pose into the localisation estimate.

    NOT a dead-reckoning integrator. AMCL corrects `map -> odom` every 0.27 s
    by about 12 mm, so odometry error never integrates far: the estimate
    tracks truth closely most of the time. What it does do, rarely, is jump
    by up to 6 m and stay wrong for a while. That is the failure mode worth
    training against, and Gaussian noise does not represent it.
    """

    def __init__(self, model: HardwareModel, dt: float, rng: np.random.Generator):
        """Prepare the estimator.

        Args:
            model: Randomisation ranges.
            dt: Control period in seconds.
            rng: Source of randomness.
        """
        self._model = model
        self._dt = dt
        self._rng = rng
        self._offset = np.zeros(2)
        self._jump_left = 0.0
        self._jitter = np.zeros(2)
        self._since_correction = float("inf")

    @property
    def lost(self) -> bool:
        """Whether a relocalisation jump is currently in force."""
        return self._jump_left > 0.0

    @property
    def offset(self) -> np.ndarray:
        """The current pose error being applied, metres."""
        return self._offset.copy()

    def reset(self) -> None:
        """Clear any active jump and force a fresh correction."""
        self._offset = np.zeros(2)
        self._jump_left = 0.0
        self._jitter = np.zeros(2)
        self._since_correction = float("inf")

    def estimate(self, true_pose: np.ndarray) -> np.ndarray:
        """Report the pose for this control step.

        Args:
            true_pose: The simulator's exact [x, y, yaw].

        Returns:
            The pose as localisation would report it. Yaw is passed through:
            the measured corrections are dominated by translation.
        """
        m = self._model
        if self._jump_left > 0.0:
            self._jump_left -= self._dt
            if self._jump_left <= 0.0:
                self._offset = np.zeros(2)
        elif self._rng.random() < m.pose_jump_probability:
            bearing = self._rng.uniform(-np.pi, np.pi)
            size = self._rng.uniform(*m.pose_jump_magnitude)
            self._offset = size * np.array([np.cos(bearing), np.sin(bearing)])
            self._jump_left = self._rng.uniform(*m.pose_jump_duration)

        # One jitter sample per localisation correction, held in between:
        # the real map->odom error is a step function at the correction
        # cadence, and per-step redraws made it white noise the steering
        # loop then chased.
        if self._since_correction >= m.pose_correction_period:
            self._jitter = self._rng.normal(0.0, m.pose_jitter_sd, 2)
            self._since_correction = 0.0
        self._since_correction += self._dt

        reported = np.asarray(true_pose, dtype=np.float64).copy()
        reported[:2] += self._offset + self._jitter
        return reported
