"""ROS adapter for the RL -> Nav2 -> stop supervisor."""

import json
import math
from typing import Any

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from rl_supervisor.supervisor import Command, Limits, Supervisor


class RlSupervisorNode(Node):
    """Routes one mission goal to the RL policy, else Nav2, else nobody.

    Goals from any source arrive on one topic. The node forwards each to
    rl_bridge or to Nav2's navigate_to_pose action, and moves it down the
    chain when the active controller fails. It never publishes velocities:
    a stood-down controller falls silent and twist_mux hands over, and with
    both silent nothing moves.
    """

    def __init__(self) -> None:
        super().__init__("rl_supervisor")
        p = self.declare_parameter
        self.map_frame = str(p("map_frame", "map").value)
        self.base_frame = str(p("base_frame", "base_link").value)
        self.supervisor = Supervisor(
            Limits(
                status_timeout=float(p("status_timeout", 3.0).value),
                fault_hold=float(p("fault_hold", 2.0).value),
                progress_window=float(p("progress_window", 15.0).value),
                nav2_progress_window=float(p("nav2_progress_window", 30.0).value),
                min_progress=float(p("min_progress", 0.3).value),
                goal_tolerance=float(p("goal_tolerance", 0.3).value),
                same_goal_radius=float(p("same_goal_radius", 1.0).value),
                retry_period=float(p("retry_period", 10.0).value),
                max_nav2_attempts=int(p("max_nav2_attempts", 0).value),
            )
        )
        self.goal: PoseStamped | None = None
        self.nav2_handle: Any = None
        self.nav2_seq = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.rl_goal_pub = self.create_publisher(
            PoseStamped, str(p("rl_goal_topic", "/rl/goal_pose").value), 1
        )
        self.status_pub = self.create_publisher(
            String, str(p("status_topic", "/supervisor/status").value), 1
        )
        self.nav2 = ActionClient(
            self, NavigateToPose, str(p("nav2_action", "navigate_to_pose").value)
        )
        self.create_subscription(
            PoseStamped,
            str(p("goal_topic", "/mission/goal_pose").value),
            self.on_goal,
            10,
        )
        self.create_subscription(
            String, str(p("rl_status_topic", "/rl/status").value), self.on_rl_status, 10
        )
        self.create_timer(1.0 / float(p("tick_rate", 2.0).value), self.on_tick)

    def now(self) -> float:
        """Node clock in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_goal(self, msg: PoseStamped) -> None:
        """Accepts a mission goal or, with a non-finite position, a cancel."""
        x, y = msg.pose.position.x, msg.pose.position.y
        if math.isfinite(x) and math.isfinite(y):
            self.goal = msg
        self.run(self.supervisor.on_goal(x, y, self.now()))

    def on_rl_status(self, msg: String) -> None:
        """Feeds rl_bridge's status line to the supervisor."""
        self.supervisor.on_rl_status(msg.data, self.now())

    def on_tick(self) -> None:
        """Checks the active controller and reports the state."""
        self.run(self.supervisor.tick(self.distance_to_goal(), self.now()))
        s = self.supervisor
        report = {
            "mode": s.mode.value,
            "reason": s.reason,
            "goal": s.goal,
            "reached": s.reached,
            "rl_status": s.rl_status,
        }
        self.status_pub.publish(String(data=json.dumps(report)))

    def distance_to_goal(self) -> float | None:
        """Straight-line distance from the rover to the goal, if known."""
        if self.goal is None or self.supervisor.goal is None:
            return None
        try:
            t = self.tf_buffer.lookup_transform(
                self.goal.header.frame_id or self.map_frame, self.base_frame, Time()
            )
        except TransformException:
            return None
        g = self.goal.pose.position
        return math.hypot(
            g.x - t.transform.translation.x, g.y - t.transform.translation.y
        )

    def run(self, commands: list[Command]) -> None:
        """Carries out the supervisor's commands."""
        for command in commands:
            self.get_logger().info(f"{command.value}: {self.supervisor.reason}")
            if command is Command.SEND_RL and self.goal is not None:
                self.rl_goal_pub.publish(self.goal)
            elif command is Command.CANCEL_RL:
                cancel = PoseStamped()
                cancel.header.frame_id = self.map_frame
                cancel.pose.position.x = cancel.pose.position.y = math.nan
                self.rl_goal_pub.publish(cancel)
            elif command is Command.SEND_NAV2:
                self.send_nav2()
            elif command is Command.CANCEL_NAV2:
                self.nav2_seq += 1
                if self.nav2_handle is not None:
                    self.nav2_handle.cancel_goal_async()
                    self.nav2_handle = None

    def send_nav2(self) -> None:
        """Sends the goal to Nav2; an unreachable server counts as a failure."""
        if self.goal is None:
            return
        if not self.nav2.wait_for_server(timeout_sec=0.5):
            self.run(self.supervisor.on_nav2_result(False, self.now()))
            return
        # Results of earlier sends, preempted by this one, are ignored.
        self.nav2_seq += 1
        seq = self.nav2_seq
        request = NavigateToPose.Goal(pose=self.goal)
        request.pose.header.stamp = Time().to_msg()
        self.nav2.send_goal_async(request).add_done_callback(
            lambda f: self.on_nav2_accepted(f, seq)
        )

    def on_nav2_accepted(self, future: Any, seq: int) -> None:
        """Tracks an accepted Nav2 goal until it ends."""
        handle = future.result()
        if seq != self.nav2_seq:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self.run(self.supervisor.on_nav2_result(False, self.now()))
            return
        self.nav2_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self.on_nav2_result(f, seq)
        )

    def on_nav2_result(self, future: Any, seq: int) -> None:
        """Reports the end of the current Nav2 attempt."""
        if seq != self.nav2_seq:
            return
        self.nav2_handle = None
        succeeded = future.result().status == GoalStatus.STATUS_SUCCEEDED
        self.run(self.supervisor.on_nav2_result(succeeded, self.now()))


def main(args: list[str] | None = None) -> None:
    """Runs the node until shutdown."""
    rclpy.init(args=args)
    node = RlSupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
