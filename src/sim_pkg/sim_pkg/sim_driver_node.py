"""Simulated RoboClaw driver: /cmd_vel in, encoder counts and a body twist out.

Drop-in for low_level_control_pkg's roboclaw_driver_node. It runs under the
same node name and reads the same config/roboclaw.yaml, so the geometry,
speed ceilings, acceleration ramp and cmd_timeout watchdog are the rover's own
values. It publishes raw encoder counts on the same topic, which the real
wheel_odometry node consumes unchanged, and sends the resulting body velocity
to Gazebo's VelocityControl system.

Thin adapter: parameters, pub/sub and message conversion only. The drivetrain
behaviour lives in drive_model.py.
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from teleop.speed_limits import DEFAULT_MAX_QPPS

from sim_pkg.drive_model import (
    CORNERS,
    DelayLine,
    DriveConfig,
    Drivetrain,
    clamp_twist,
)


class SimDriverNode(Node):
    """Turns /cmd_vel into simulated wheel motion, encoders and a body twist."""

    def __init__(self) -> None:
        """Declares parameters, builds the drivetrain and starts both timers."""
        super().__init__("roboclaw_driver")

        # Shared with the real driver through config/roboclaw.yaml.
        self.declare_parameter("wheelbase", 0.220)
        self.declare_parameter("track_width", 0.330)
        self.declare_parameter("wheel_radius", 0.076)
        self.declare_parameter("counts_per_rev", 2448.0)
        self.declare_parameter("max_vx", 0.40)
        self.declare_parameter("max_vy", 0.40)
        self.declare_parameter("max_omega", 0.8)
        self.declare_parameter("drive_accel", 5000)  # an integer in roboclaw.yaml
        self.declare_parameter("cmd_topic", "cmd_vel")
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("encoder_topic", "roboclaw/wheel_encoders")
        self.declare_parameter("encoder_publish_rate", 30.0)

        # Simulation only, from sim_pkg/config/sim_driver.yaml.
        self.declare_parameter("max_qpps", float(DEFAULT_MAX_QPPS))
        self.declare_parameter("yaw_gain", 1.0)
        self.declare_parameter("command_delay", 0.0)
        self.declare_parameter("sim_rate", 50.0)
        self.declare_parameter("body_cmd_topic", "/sim/cmd_vel_body")

        g = self.get_parameter
        config = DriveConfig(
            wheelbase=float(g("wheelbase").value),
            track_width=float(g("track_width").value),
            wheel_radius=float(g("wheel_radius").value),
            counts_per_rev=float(g("counts_per_rev").value),
            max_vx=abs(float(g("max_vx").value)),
            max_vy=abs(float(g("max_vy").value)),
            max_omega=abs(float(g("max_omega").value)),
            max_qpps=float(g("max_qpps").value),
            drive_accel=float(g("drive_accel").value),
            yaw_gain=float(g("yaw_gain").value),
        )
        self._drive = Drivetrain(config)
        self._config = config
        self._cmd_timeout = float(g("cmd_timeout").value)
        self._delay = DelayLine(float(g("command_delay").value))

        self._command = (0.0, 0.0, 0.0)
        self._last_cmd: Time | None = None
        self._last_step: Time | None = None

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Twist, g("cmd_topic").value, self._on_cmd_vel, qos)
        self._body_pub = self.create_publisher(Twist, g("body_cmd_topic").value, qos)
        self._encoder_pub = self.create_publisher(
            JointState, g("encoder_topic").value, qos
        )

        self.create_timer(1.0 / float(g("sim_rate").value), self._step)
        self.create_timer(
            1.0 / float(g("encoder_publish_rate").value), self._publish_encoders
        )

        self.get_logger().info(
            f"sim roboclaw_driver up: L={config.lever_arm:.3f} m, limits "
            f"vx={config.max_vx} vy={config.max_vy} wz={config.max_omega}, "
            f"ramp {config.drive_accel:.0f} counts/s^2, yaw_gain={config.yaw_gain}, "
            f"delay {g('command_delay').value} s"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        """Stores a clamped command and refreshes the watchdog.

        Args:
            msg: Body-frame velocity command from twist_mux.
        """
        clamped = clamp_twist(msg.linear.x, msg.linear.y, msg.angular.z, self._config)
        if clamped is None:
            # Not refreshing the timestamp lets the watchdog ramp to a stop.
            self.get_logger().warning(
                "Discarding /cmd_vel with a non-finite component",
                throttle_duration_sec=2.0,
            )
            return
        self._command = clamped
        self._last_cmd = self.get_clock().now()

    def _step(self) -> None:
        """Advances the drivetrain one tick and sends the body twist to Gazebo."""
        now = self.get_clock().now()
        dt = (
            0.0
            if self._last_step is None
            else (now - self._last_step).nanoseconds * 1e-9
        )
        self._last_step = now

        fresh = (
            self._last_cmd is not None
            and (now - self._last_cmd).nanoseconds * 1e-9 <= self._cmd_timeout
        )
        stamp = now.nanoseconds * 1e-9
        self._delay.push(stamp, self._command if fresh else (0.0, 0.0, 0.0))
        vx, vy, wz = self._delay.output(stamp)
        self._drive.step(self._drive.target_speeds(vx, vy, wz), dt)

        bx, by, bwz = self._drive.body_twist()
        twist = Twist()
        twist.linear.x = bx
        twist.linear.y = by
        twist.angular.z = bwz
        self._body_pub.publish(twist)

    def _publish_encoders(self) -> None:
        """Publishes raw encoder counts, as the real driver's read path does."""
        counts = self._drive.counts
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(CORNERS)
        msg.position = [counts[c] for c in CORNERS]
        self._encoder_pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    """Runs the simulated driver until shutdown."""
    rclpy.init(args=args)
    node = SimDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
