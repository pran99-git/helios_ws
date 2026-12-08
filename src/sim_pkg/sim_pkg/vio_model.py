"""Stand-in for the ZED 2i visual-inertial odometry. No ROS imports.

The EKF fuses only the ZED's body twist, so this model takes Gazebo's
ground-truth body twist, adds white noise, and integrates the noisy twist into
a pose that drifts the way VIO does. The pose is published for completeness;
ekf.yaml ignores it.
"""

import math
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class VioNoise:
    """Standard deviations of the white noise added to each twist sample.

    Attributes:
        linear: Per-axis linear velocity noise, m/s.
        angular: Yaw rate noise, rad/s.
    """

    linear: float
    angular: float


class VioModel:
    """Noisy twist plus the drifting pose it integrates to."""

    def __init__(self, noise: VioNoise, seed: int | None = None) -> None:
        """Starts the pose at the origin.

        Args:
            noise: Per-sample noise levels. Negative values are rejected.
            seed: Random seed, for repeatable runs. None draws a fresh one.

        Raises:
            ValueError: If either noise level is negative.
        """
        if noise.linear < 0.0 or noise.angular < 0.0:
            raise ValueError("noise standard deviations must be non-negative")
        self._noise = noise
        self._rng = random.Random(seed)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

    def measure(self, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        """Corrupts one true body twist with white noise.

        Args:
            vx: True forward velocity, m/s.
            vy: True left velocity, m/s.
            wz: True yaw rate, rad/s.

        Returns:
            The measured (vx, vy, wz).
        """
        g = self._rng.gauss
        return (
            vx + g(0.0, self._noise.linear),
            vy + g(0.0, self._noise.linear),
            wz + g(0.0, self._noise.angular),
        )

    def integrate(self, vx: float, vy: float, wz: float, dt: float) -> None:
        """Advances the VIO pose by one measured body twist.

        Uses the midpoint heading, so a constant twist traces the correct arc
        rather than a polygon whose error grows with dt.

        Args:
            vx: Measured forward velocity, m/s.
            vy: Measured left velocity, m/s.
            wz: Measured yaw rate, rad/s.
            dt: Time since the previous sample, s. Non-positive is ignored.
        """
        if dt <= 0.0:
            return
        mid = self.yaw + 0.5 * wz * dt
        # Rotate the body-frame velocity into the odom frame at that heading.
        self.x += (vx * math.cos(mid) - vy * math.sin(mid)) * dt
        self.y += (vx * math.sin(mid) + vy * math.cos(mid)) * dt
        self.yaw = math.atan2(
            math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt)
        )
