"""Simulated ZED VIO: Gazebo ground truth in, /zed/zed_node/odom out.

Publishes on the topic the ZED wrapper uses, with the wrapper's all-zero twist
covariance, so the real custom_covariance node and EKF run unchanged on it.

Thin adapter: parameters, pub/sub and message conversion only. The noise and
drift live in vio_model.py.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from sim_pkg.vio_model import VioModel, VioNoise


class VioSimNode(Node):
    """Republishes ground-truth body twist as noisy ZED visual odometry."""

    def __init__(self) -> None:
        """Declares parameters and wires the ground truth to the VIO topic."""
        super().__init__("zed_vio_sim")
        self.declare_parameter("ground_truth_topic", "/sim/ground_truth/odom")
        self.declare_parameter("output_topic", "/zed/zed_node/odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("linear_noise", 0.01)
        self.declare_parameter("angular_noise", 0.01)
        self.declare_parameter("seed", -1)

        g = self.get_parameter
        seed = int(g("seed").value)
        self._model = VioModel(
            VioNoise(float(g("linear_noise").value), float(g("angular_noise").value)),
            seed=None if seed < 0 else seed,
        )
        self._odom_frame = str(g("odom_frame").value)
        self._base_frame = str(g("base_frame").value)
        self._last_stamp: Time | None = None

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub = self.create_publisher(Odometry, g("output_topic").value, qos)
        self.create_subscription(
            Odometry, g("ground_truth_topic").value, self._on_truth, qos
        )

    def _on_truth(self, truth: Odometry) -> None:
        """Converts one ground-truth sample into a VIO measurement.

        Args:
            truth: Gazebo OdometryPublisher output; its twist is in the body frame.
        """
        stamp = Time.from_msg(truth.header.stamp)
        dt = (
            0.0
            if self._last_stamp is None
            else (stamp - self._last_stamp).nanoseconds * 1e-9
        )
        self._last_stamp = stamp

        t = truth.twist.twist
        vx, vy, wz = self._model.measure(t.linear.x, t.linear.y, t.angular.z)
        self._model.integrate(vx, vy, wz, dt)

        msg = Odometry()
        msg.header.stamp = truth.header.stamp
        msg.header.frame_id = self._odom_frame
        msg.child_frame_id = self._base_frame
        msg.pose.pose.position.x = self._model.x
        msg.pose.pose.position.y = self._model.y
        msg.pose.pose.orientation.z = math.sin(0.5 * self._model.yaw)
        msg.pose.pose.orientation.w = math.cos(0.5 * self._model.yaw)
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.angular.z = wz
        self._pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    """Runs the VIO stand-in until shutdown."""
    rclpy.init(args=args)
    node = VioSimNode()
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
