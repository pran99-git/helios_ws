"""Ask Cosmos3-Edge where a named target is, and publish a goal short of it.

A text target arrives on the goal topic. Every decision period the node sends
the latest camera frame to the reasoner; on goto it lifts the answered point
through the aligned depth map into the map frame and publishes a goal a
standoff short of it, facing it. On explore it publishes the decision only.

This node never drives and publishes no transforms. Its goal topic is not
wired to any controller by default: the RL policy reads /rl/goal_pose, and
connecting the two waits on the supervisor and the collision monitor.
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass
from typing import Any

import cv2
import rclpy
import tf2_ros
from builtin_interfaces.msg import Time as StampMsg
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rl_bridge.poses import Pose2D, yaw_from_quaternion
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point

from cosmos_bridge.decision import Decision
from cosmos_bridge.grounding import (
    Intrinsics,
    back_project,
    grid_to_pixel,
    sample_depth,
    standoff_goal,
)
from cosmos_bridge.reasoner_client import ReasonerClient, ReasonerError


@dataclass
class Snapshot:
    """The inputs one decision is made from, captured together."""

    image: Image
    depth: Image
    info: CameraInfo


class CosmosBridgeNode(Node):
    """Turns a text target into a map-frame goal via the Cosmos reasoner."""

    def __init__(self) -> None:
        super().__init__("cosmos_bridge")
        p = self.declare_parameter
        p("base_url", "http://127.0.0.1:8000")
        p("model", "cosmos3-edge")
        p("request_timeout", 5.0)
        p("decision_period", 2.0)
        p("image_topic", "/zed/zed_node/rgb/color/rect/image")
        p("depth_topic", "/zed/zed_node/depth/depth_registered")
        p("camera_info_topic", "/zed/zed_node/rgb/color/rect/camera_info")
        p("goal_text_topic", "/cosmos/goal_text")
        p("goal_pose_topic", "/cosmos/goal_pose")
        p("decision_topic", "/cosmos/decision")
        p("map_frame", "map")
        p("base_frame", "base_link")
        p("standoff", 0.6)
        p("jpeg_quality", 90)
        p("depth_window", 5)
        p("min_depth", 0.3)
        p("max_depth", 8.0)
        p("min_valid_depth", 10)
        p("sensor_timeout", 0.5)
        p("tf_timeout", 0.2)

        def value(name: str) -> Any:
            return self.get_parameter(name).value

        self._client = ReasonerClient(
            value("base_url"), value("model"), value("request_timeout")
        )
        self._map_frame: str = value("map_frame")
        self._base_frame: str = value("base_frame")
        self._standoff: float = value("standoff")
        self._jpeg_quality: int = value("jpeg_quality")
        self._depth_window: int = value("depth_window")
        self._min_depth: float = value("min_depth")
        self._max_depth: float = value("max_depth")
        self._min_valid: int = value("min_valid_depth")
        self._sensor_timeout: float = value("sensor_timeout")
        self._tf_timeout = Duration(seconds=value("tf_timeout"))

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._image: Image | None = None
        self._depth: Image | None = None
        self._info: CameraInfo | None = None
        self._target = ""

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Image, value("image_topic"), self._on_image, sensor_qos
        )
        self.create_subscription(
            Image, value("depth_topic"), self._on_depth, sensor_qos
        )
        self.create_subscription(
            CameraInfo, value("camera_info_topic"), self._on_info, sensor_qos
        )
        self.create_subscription(
            String, value("goal_text_topic"), self._on_goal_text, 10
        )
        self._goal_pub = self.create_publisher(PoseStamped, value("goal_pose_topic"), 1)
        self._decision_pub = self.create_publisher(String, value("decision_topic"), 10)

        # The reasoner call blocks for about a second, so it runs in its own
        # callback group: sensor callbacks keep landing meanwhile, and the
        # mutually exclusive group stops ticks from overlapping.
        self.create_timer(
            value("decision_period"),
            self._tick,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.get_logger().info(f"cosmos_bridge up: reasoner at {value('base_url')}")

    def _on_image(self, msg: Image) -> None:
        with self._lock:
            self._image = msg

    def _on_depth(self, msg: Image) -> None:
        with self._lock:
            self._depth = msg

    def _on_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._info = msg

    def _on_goal_text(self, msg: String) -> None:
        target = msg.data.strip()
        with self._lock:
            self._target = target
        if target:
            self.get_logger().info(f"target: {target!r}")
        else:
            self.get_logger().info("target cleared")
            self._publish_clear()

    def _snapshot(self) -> tuple[str, Snapshot | None]:
        """The current target and inputs, or None if any input is missing or stale."""
        with self._lock:
            target, image, depth, info = (
                self._target,
                self._image,
                self._depth,
                self._info,
            )
        if image is None or depth is None or info is None:
            return target, None
        age = (
            self.get_clock().now() - Time.from_msg(image.header.stamp)
        ).nanoseconds * 1e-9
        if age > self._sensor_timeout:
            return target, None
        return target, Snapshot(image, depth, info)

    def _tick(self) -> None:
        target, snap = self._snapshot()
        if not target:
            return
        if snap is None:
            self._publish_decision(
                target, None, 0.0, None, "camera input missing or stale"
            )
            return
        frame = self._bridge.imgmsg_to_cv2(snap.image, desired_encoding="bgr8")
        ok, jpeg = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
        )
        if not ok:
            self._publish_decision(target, None, 0.0, None, "jpeg encoding failed")
            return
        start = time.monotonic()
        try:
            decision = self._client.decide(jpeg.tobytes(), target)
        except ReasonerError as exc:
            self._publish_decision(
                target, None, time.monotonic() - start, None, f"reasoner: {exc}"
            )
            return
        latency = time.monotonic() - start
        if not decision.is_goto:
            self._publish_decision(
                target, decision, latency, None, "target not in view"
            )
            return
        goal, note = self._ground(decision, snap)
        if goal is not None:
            self._publish_goal(goal, snap.depth.header.stamp)
        self._publish_decision(target, decision, latency, goal, note)

    def _ground(self, decision: Decision, snap: Snapshot) -> tuple[Pose2D | None, str]:
        """Lift the decision's point into a map-frame goal short of the target."""
        depth = self._bridge.imgmsg_to_cv2(snap.depth, desired_encoding="32FC1")
        h, w = depth.shape
        info = snap.info
        k = Intrinsics(
            info.k[0], info.k[4], info.k[2], info.k[5], info.width, info.height
        )
        k = k.scaled(w, h)
        u, v = grid_to_pixel(decision.point, w, h)
        z = sample_depth(
            depth,
            u,
            v,
            self._depth_window,
            self._min_depth,
            self._max_depth,
            self._min_valid,
        )
        if z is None:
            return None, "no valid depth at the target"
        x, y, z = back_project(u, v, z, k)

        point = PointStamped()
        point.header = snap.depth.header
        point.point.x, point.point.y, point.point.z = x, y, z
        stamp = Time.from_msg(snap.depth.header.stamp)
        try:
            to_map = self._tf_buffer.lookup_transform(
                self._map_frame, snap.depth.header.frame_id, stamp, self._tf_timeout
            )
            robot_tf = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, stamp, self._tf_timeout
            )
        except tf2_ros.TransformException as exc:
            return None, f"tf: {exc}"
        target = do_transform_point(point, to_map).point
        r = robot_tf.transform
        robot = Pose2D(
            r.translation.x,
            r.translation.y,
            yaw_from_quaternion(r.rotation.x, r.rotation.y, r.rotation.z, r.rotation.w),
        )
        goal = standoff_goal(robot, target.x, target.y, self._standoff)
        if goal is None:
            return None, "already within standoff of the target"
        return goal, "goal published"

    def _publish_goal(self, goal: Pose2D, stamp: StampMsg) -> None:
        msg = PoseStamped()
        msg.header.frame_id = self._map_frame
        msg.header.stamp = stamp
        msg.pose.position.x, msg.pose.position.y = goal.x, goal.y
        msg.pose.orientation.z = math.sin(goal.yaw / 2.0)
        msg.pose.orientation.w = math.cos(goal.yaw / 2.0)
        self._goal_pub.publish(msg)

    def _publish_clear(self) -> None:
        """A non-finite position, the workspace convention for "no goal"."""
        msg = PoseStamped()
        msg.header.frame_id = self._map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = msg.pose.position.y = math.nan
        msg.pose.orientation.w = 1.0
        self._goal_pub.publish(msg)

    def _publish_decision(
        self,
        target: str,
        decision: Decision | None,
        latency: float,
        goal: Pose2D | None,
        note: str,
    ) -> None:
        report = {
            "target": target,
            "command": decision.command if decision else None,
            "point": list(decision.point) if decision else None,
            "latency_s": round(latency, 3),
            "goal": [round(goal.x, 3), round(goal.y, 3), round(goal.yaw, 3)]
            if goal
            else None,
            "note": note,
        }
        self._decision_pub.publish(String(data=json.dumps(report)))


def main() -> None:
    rclpy.init()
    node = CosmosBridgeNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
