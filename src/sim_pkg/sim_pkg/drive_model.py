"""Simulated RoboClaw drivetrain for the Helios mecanum base. No ROS imports.

Reproduces what the real controllers do with a /cmd_vel, so the simulated body
moves the way the rover does and the encoder counts it reports drive the real
wheel_odometry node unchanged:

    twist -> clamp -> per-wheel counts/s -> scale to the QPPS ceiling
          -> acceleration ramp -> encoder counts
                               -> body twist (with roller yaw slip) -> Gazebo

The mixing and the forward kinematics are imported from the packages that own
them on the rover, not re-derived here, so the simulator cannot drift from the
convention the hardware uses.
"""

import math
from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass

from roboclaw.mecanum_kinematics import (
    CORNERS,
    body_twist_to_wheel_counts,
    scale_to_ceiling,
    validate_geometry,
)
from wheel_odometry.mecanum_odometry import body_displacement


@dataclass(frozen=True)
class DriveConfig:
    """Drivetrain geometry and limits, in the units roboclaw.yaml uses.

    Attributes:
        wheelbase: Front to rear wheel centre distance, m.
        track_width: Left to right wheel centre distance, m.
        wheel_radius: Wheel radius, m.
        counts_per_rev: Encoder counts per wheel revolution, gearing included.
        max_vx: Forward speed ceiling, m/s.
        max_vy: Strafe speed ceiling, m/s.
        max_omega: Yaw rate ceiling, rad/s.
        max_qpps: Per-wheel speed ceiling, counts/s.
        drive_accel: Per-wheel acceleration and braking ramp, counts/s^2.
        yaw_gain: Body yaw rate per unit of geometric yaw rate. Mecanum
            rollers slip laterally while rotating, so the effective lever arm
            is shorter than the geometric one and the body turns more than
            the wheel geometry predicts. 1.0 is the pure geometric model.
    """

    wheelbase: float
    track_width: float
    wheel_radius: float
    counts_per_rev: float
    max_vx: float
    max_vy: float
    max_omega: float
    max_qpps: float
    drive_accel: float
    yaw_gain: float

    @property
    def lever_arm(self) -> float:
        """L = lx + ly = (wheelbase + track_width) / 2, m."""
        return 0.5 * (self.wheelbase + self.track_width)

    @property
    def meters_per_count(self) -> float:
        """Wheel travel per encoder count, m."""
        return math.tau * self.wheel_radius / self.counts_per_rev


def clamp_twist(
    vx: float, vy: float, wz: float, config: DriveConfig
) -> tuple[float, float, float] | None:
    """Clamps a command to the drivetrain ceilings, as the real driver does.

    Args:
        vx: Forward velocity, m/s.
        vy: Left-strafe velocity, m/s.
        wz: Yaw rate, rad/s.
        config: Drivetrain limits.

    Returns:
        The clamped twist, or None if any component is not finite. min() and
        max() pass NaN straight through as a full-scale value, so a non-finite
        command must be rejected rather than clamped.
    """
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return None
    return (
        max(-config.max_vx, min(config.max_vx, vx)),
        max(-config.max_vy, min(config.max_vy, vy)),
        max(-config.max_omega, min(config.max_omega, wz)),
    )


def ramp_toward(current: float, target: float, max_step: float) -> float:
    """Moves one wheel speed toward its target by at most max_step.

    Args:
        current: Present wheel speed, counts/s.
        target: Commanded wheel speed, counts/s.
        max_step: Largest change allowed this step, counts/s.

    Returns:
        The new wheel speed, counts/s.
    """
    delta = max(-max_step, min(max_step, target - current))
    return current + delta


class DelayLine:
    """Holds commands back by a fixed dead time before they reach the wheels.

    The rover's measured command-to-motion lag is larger than the acceleration
    ramp alone explains; the remainder is serial, scheduling and controller
    latency, which this reproduces as pure dead time.
    """

    def __init__(self, delay: float) -> None:
        """Starts empty, so the wheels see a zero command until one matures.

        Args:
            delay: Dead time, s. Zero passes commands straight through.

        Raises:
            ValueError: If the delay is negative.
        """
        if delay < 0.0:
            raise ValueError(f"delay must be non-negative, got {delay}")
        self._delay = delay
        self._queue: deque[tuple[float, tuple[float, float, float]]] = deque()
        self._current: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def push(self, stamp: float, command: tuple[float, float, float]) -> None:
        """Queues a command issued at `stamp`.

        Args:
            stamp: Issue time, s.
            command: (vx, vy, wz).
        """
        self._queue.append((stamp, command))

    def output(self, now: float) -> tuple[float, float, float]:
        """Returns the newest command at least `delay` old at time `now`.

        Args:
            now: Current time, s.

        Returns:
            The command the wheels act on.
        """
        while self._queue and now - self._queue[0][0] >= self._delay:
            self._current = self._queue.popleft()[1]
        return self._current


class Drivetrain:
    """State of the four simulated wheels: speeds and encoder counts."""

    def __init__(self, config: DriveConfig) -> None:
        """Validates the geometry and starts every wheel at rest.

        Args:
            config: Drivetrain geometry and limits.

        Raises:
            ValueError: If the geometry cannot produce a meaningful conversion.
        """
        validate_geometry(config.wheel_radius, config.counts_per_rev)
        if config.max_qpps <= 0.0 or config.drive_accel <= 0.0:
            raise ValueError("max_qpps and drive_accel must be positive")
        self._config = config
        self._speeds = dict.fromkeys(CORNERS, 0.0)  # counts/s
        self._counts = dict.fromkeys(CORNERS, 0.0)  # counts

    @property
    def counts(self) -> dict[str, float]:
        """Accumulated encoder counts per corner, as the RoboClaw reports them."""
        return dict(self._counts)

    @property
    def wheel_speeds(self) -> dict[str, float]:
        """Present wheel speeds per corner, counts/s."""
        return dict(self._speeds)

    def target_speeds(self, vx: float, vy: float, wz: float) -> dict[str, float]:
        """Converts a clamped body twist into per-wheel targets, counts/s.

        Args:
            vx: Forward velocity, m/s.
            vy: Left-strafe velocity, m/s.
            wz: Yaw rate, rad/s.

        Returns:
            Per-corner targets, scaled together if any exceeds the ceiling.
        """
        c = self._config
        wheels = body_twist_to_wheel_counts(
            vx,
            vy,
            wz,
            wheel_radius=c.wheel_radius,
            counts_per_rev=c.counts_per_rev,
            l_sum=c.lever_arm,
        )
        return scale_to_ceiling(wheels, c.max_qpps)

    def step(self, targets: Mapping[str, float], dt: float) -> None:
        """Advances the wheels by dt toward their targets.

        Encoder counts integrate the mean speed over the step (trapezoid rule),
        so a ramp does not bias the reported distance by half a step.

        Args:
            targets: Per-corner target speeds, counts/s.
            dt: Step length, s. Non-positive steps are ignored.
        """
        if dt <= 0.0:
            return
        max_step = self._config.drive_accel * dt
        for corner in CORNERS:
            before = self._speeds[corner]
            after = ramp_toward(before, targets[corner], max_step)
            self._speeds[corner] = after
            self._counts[corner] += 0.5 * (before + after) * dt

    def body_twist(self) -> tuple[float, float, float]:
        """Body velocity the present wheel speeds produce.

        The yaw term carries the roller slip: the body turns `yaw_gain` times
        what the wheel geometry predicts, which the real wheel_odometry
        corrects with its yaw_scale.

        Returns:
            (vx, vy, wz) in m/s, m/s and rad/s.
        """
        c = self._config
        # body_displacement maps per-wheel travel to body displacement; fed
        # per-wheel speeds in m/s it returns body velocity instead.
        wheel_mps = {k: v * c.meters_per_count for k, v in self._speeds.items()}
        return body_displacement(wheel_mps, c.lever_arm, yaw_scale=c.yaw_gain)
