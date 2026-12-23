"""Ask Cosmos3-Edge where a named target is, and publish a goal short of it.

A text target arrives on the goal topic, or a photo of the target on the
goal image topic, which the reasoner first turns into a text target. A stop
word cancels. Every decision period the node sends the latest camera frame to
the reasoner; on goto it lifts the answered point through the aligned depth
map into the map frame and publishes a goal a standoff short of it, facing it.
On explore it asks which way to look, and sends the rover to the classical
frontier that best matches that heading.
The mission ends when the rover reaches a target that more than one frame
agreed on. Places the supervisor finds no way to are dropped for a while.

"explore" and "go home" are commands, not targets, and need no reasoner: the
first visits frontiers until none is left, the second returns to where the
rover stood when it got its first goal.

On a saved map, confirmed targets are written to a memory file. A later goal
for one that is out of view drives to where it was, but only while the
localizer is certain of the rover's pose; the camera must then confirm it.

This node never drives and publishes no transforms. Its goals go to
rl_supervisor, which hands them to the RL policy or Nav2.
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass, replace
from typing import Any

import cv2
import numpy as np
import rclpy
import tf2_ros
from builtin_interfaces.msg import Duration as DurationMsg
from builtin_interfaces.msg import Time as StampMsg
from cv_bridge import CvBridge
from geometry_msgs.msg import (
    PointStamped,
    PoseArray,
    PoseStamped,
    PoseWithCovarianceStamped,
)
from nav2_msgs.action import DriveOnHeading, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rl_bridge.poses import Pose2D, yaw_from_quaternion
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Float32MultiArray, String
from tf2_geometry_msgs import do_transform_point

from cosmos_bridge.commands import IMAGE_RECEIPT, Command, parse_command, receipt
from cosmos_bridge.decision import Decision
from cosmos_bridge.exploration import Commitment, Frontier, choose_frontier
from cosmos_bridge.grounding import (
    Intrinsics,
    back_project,
    depth_in_metres,
    grid_to_pixel,
    ray_heading,
    sample_depth,
    standoff_goal,
)
from cosmos_bridge.memory import Candidates, Memory, Place, is_localized, worth_saving
from cosmos_bridge.mission import Kind, Mission
from cosmos_bridge.reasoner_client import ReasonerClient, ReasonerError
from cosmos_bridge.survey import open_spot, survey_points

WITHIN_STANDOFF = "already within standoff of the target"
NO_DEPTH = "no valid depth at the target"
GOAL_CLEARANCE = 0.35  # m a goal keeps from walls; footprint half-diagonal is 0.27 m
GOAL_REACH = 1.0  # m a goal may move to find that room
SURVEY_MAX_NO_ROUTE = 3  # spots failed in a row before the survey asks for help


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
        p("goal_image_topic", "/cosmos/goal_image")
        p("goal_pose_topic", "/mission/goal_pose")
        p("supervisor_status_topic", "/supervisor/status")
        p("decision_topic", "/cosmos/decision")
        p("map_frame", "map")
        p("base_frame", "base_link")
        p("standoff", 0.6)
        p("sighting_radius", 1.5)
        p("target_retry_time", 120.0)
        p("jpeg_quality", 90)
        p("depth_window", 5)
        p("min_depth", 0.3)
        p("max_depth", 8.0)
        p("min_valid_depth", 10)
        p("sensor_timeout", 0.5)
        p("tf_timeout", 0.2)
        p("explore", True)
        p("explore_hint", True)
        p("frontiers_topic", "/exploration/frontiers")
        p("frontier_edges_topic", "/exploration/frontier_edges")
        p("explore_max_error", 0.44)
        p("explore_min_range", 0.8)
        p("explore_arrival_radius", 0.6)
        p("explore_match_radius", 1.5)
        p("explore_timeout", 60.0)
        p("explore_rejection_time", 120.0)
        p("explore_finish_delay", 10.0)
        p("memory_file", "")
        p("map_topic", "/map")
        p("scan_max_items", 3)
        p("scan_timeout", 10.0)
        p("survey_spacing", 1.5)
        p("survey_clearance", 0.5)
        p("arrival_looks", 3)
        p("recall_thinking", False)
        p("recall_timeout", 30.0)
        p("move_speed", 0.15)
        p("move_time_allowance", 20.0)
        p("thoughts_topic", "/cosmos/thoughts")
        p("explain", True)
        p("explain_timeout", 30.0)
        p("localized_updates", 5)
        p("localization_pose_topic", "/amcl_pose")
        p("localized_position_std", 0.25)
        p("localized_yaw_std", 0.15)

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
        self._explore: bool = value("explore")
        self._explore_hint: bool = value("explore_hint")
        self._max_error: float = value("explore_max_error")
        self._min_range: float = value("explore_min_range")
        self._commitment = Commitment(
            value("explore_arrival_radius"),
            value("explore_match_radius"),
            value("explore_timeout"),
            value("explore_rejection_time"),
        )
        self._frontiers: list[Frontier] | None = None  # None until the first list
        self._exhausted_since: float | None = None
        self._finish_delay: float = value("explore_finish_delay")
        self._edges: list[float] = []

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._image: Image | None = None
        self._depth: Image | None = None
        self._info: CameraInfo | None = None
        self._mission = Mission(value("sighting_radius"))
        self._target_retry_time: float = value("target_retry_time")
        self._goal_image: bytes | None = None
        self._home: Pose2D | None = None
        self._memory = Memory(value("memory_file"))
        self._scan_max_items: int = value("scan_max_items")
        self._scan_timeout: float = value("scan_timeout")
        self._candidates = Candidates(value("sighting_radius"))
        self._survey_spacing: float = value("survey_spacing")
        self._survey_clearance: float = value("survey_clearance")
        self._grid: OccupancyGrid | None = None
        self._spots: list[tuple[float, float]] = []  # survey spots left to visit
        self._spot: tuple[float, float] | None = None  # the one being driven to
        # Spots failed in a row with no route. Several from one place mean the
        # rover is boxed in or its map pose is wrong, so it stops and saves nothing.
        self._no_route = 0
        self._localized = False
        self._arrival_looks: int = value("arrival_looks")
        self._recall_thinking: bool = value("recall_thinking")
        self._recall_timeout: float = value("recall_timeout")
        self._ranked: tuple[int, list[Place]] = (-1, [])  # mission, places best first
        self._spots_mission = -1  # mission the survey spots were planned for
        self._localized_updates: int = value("localized_updates")
        self._localized_streak = 0
        self._move_speed: float = value("move_speed")
        self._move_allowance: float = value("move_time_allowance")
        self._moving = False  # a voice move is running; ticks stand by
        self._explain: bool = value("explain")
        self._explain_timeout: float = value("explain_timeout")
        self._explained = 0  # mission number last explained
        self._resume: Pose2D | None = None  # goal to re-send after it
        self._last_goal: Pose2D | None = None  # last goal published, for resuming
        self._supervisor_mode = ""
        self._localized_std: tuple[float, float] = (
            value("localized_position_std"),
            value("localized_yaw_std"),
        )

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
        self.create_subscription(
            CompressedImage, value("goal_image_topic"), self._on_goal_image, 1
        )
        self.create_subscription(
            String, value("supervisor_status_topic"), self._on_supervisor, 1
        )
        self.create_subscription(
            PoseArray, value("frontiers_topic"), self._on_frontiers, 1
        )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            OccupancyGrid, value("map_topic"), self._on_map, latched
        )
        self.create_subscription(
            Float32MultiArray, value("frontier_edges_topic"), self._on_edges, 1
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            value("localization_pose_topic"),
            self._on_localization,
            1,
        )
        self._goal_pub = self.create_publisher(PoseStamped, value("goal_pose_topic"), 1)
        self._decision_pub = self.create_publisher(String, value("decision_topic"), 10)
        self._thoughts_pub = self.create_publisher(String, value("thoughts_topic"), 10)
        # Nav2 behaviors publish to cmd_vel_nav, so moves pass the collision monitor.
        self._spin = ActionClient(self, Spin, "spin")
        self._drive = ActionClient(self, DriveOnHeading, "drive_on_heading")
        # Thinking takes many seconds, so it runs beside the decision loop.
        self.create_timer(
            1.0, self._explain_tick, callback_group=MutuallyExclusiveCallbackGroup()
        )
        # Home is where the rover stood at start-up, once the map pose exists.
        self._home_timer = self.create_timer(1.0, self._set_home)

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

    def _on_frontiers(self, msg: PoseArray) -> None:
        with self._lock:
            edges = self._edges if len(self._edges) == len(msg.poses) else []
            self._frontiers = [
                Frontier(
                    p.position.x,
                    p.position.y,
                    yaw_from_quaternion(
                        p.orientation.x,
                        p.orientation.y,
                        p.orientation.z,
                        p.orientation.w,
                    ),
                    edges[i] if edges else 0.0,
                )
                for i, p in enumerate(msg.poses)
            ]

    def _on_map(self, msg: OccupancyGrid) -> None:
        with self._lock:
            self._grid = msg

    def _on_edges(self, msg: Float32MultiArray) -> None:
        # The detector publishes edges just before the poses they belong to.
        with self._lock:
            self._edges = list(msg.data)

    def _on_localization(self, msg: PoseWithCovarianceStamped) -> None:
        # AMCL publishes once at start and then only after motion, so a run
        # of tight updates is evidence from the laser, not a seeded pose.
        tight = is_localized(msg.pose.covariance, *self._localized_std)
        with self._lock:
            self._localized_streak = self._localized_streak + 1 if tight else 0
            self._localized = self._localized_streak >= self._localized_updates

    def _on_goal_image(self, msg: CompressedImage) -> None:
        # Described on the next tick: the reasoner call blocks for a second
        # and must not hold up the sensor callbacks.
        with self._lock:
            self._goal_image = bytes(msg.data)
        self.get_logger().info("goal image received")
        self._publish_decision("(goal image)", None, 0.0, None, IMAGE_RECEIPT)

    def _on_goal_text(self, msg: String) -> None:
        text = msg.data.strip()
        with self._lock:
            command = parse_command(text, self._mission.target)
        if command.kind == "ignore":
            # Not a command: the mission carries on, and nothing is remembered.
            self._publish_decision(
                self._mission.target, None, 0.0, None, f"{receipt(text)}: not a command"
            )
            return
        # Only the object's name goes to the reasoner: an instruction such as
        # "go to the fridge" makes it claim sightings of things that are not there.
        target = command.target
        if command.kind in ("turn", "drive"):
            self._publish_decision(
                self._mission.target,
                None,
                0.0,
                None,
                f"{receipt(text)}: {self._move(command)}",
            )
            return
        with self._lock:
            self._goal_image = None
            if command.kind == "home":
                outcome = self._go_home()
            elif command.kind == "explore":
                self._set_target("explore", kind="explore")
                self._commitment.reset()
                outcome = (
                    self._plan_survey()
                    if self._memory.enabled and not self._growing()
                    else "exploring"
                )
            else:
                self._set_target(target)
                outcome = f"target set to {target!r}" if target else "target cleared"
        self._publish_decision(target, None, 0.0, None, f"{receipt(text)}: {outcome}")

    def _on_supervisor(self, msg: String) -> None:
        status = json.loads(msg.data)
        mode = status.get("mode", "")
        stalled = mode in ("waiting", "stopped") and mode != self._supervisor_mode
        self._supervisor_mode = mode
        if stalled and self._mission.target:
            self._publish_decision(
                self._mission.target,
                None,
                0.0,
                None,
                f"rover needs help ({status.get('reason', mode)}): "
                "try 'go back', 'take a left' or the joystick",
            )
        with self._lock:
            target = self._mission.target
            if self._mission.arrived(status.get("reached")):
                if self._mission.confirmed:
                    self._set_target("", stand_down=False)
                    note = "arrived, mission complete"
                else:
                    self._mission.look_on_arrival(self._arrival_looks)
                    note = "arrived, but the target is not confirmed yet; looking"
            else:
                note = self._drop_unreachable(status)
        if note:
            self._publish_decision(target, None, 0.0, None, note)

    def _set_home(self) -> None:
        """Record the start-up map pose as home, once it is available."""
        try:
            pose = self._robot_pose(Duration())
        except tf2_ros.TransformException:
            return
        with self._lock:
            self._home = pose
        self._home_timer.cancel()
        self.get_logger().info(f"home set to ({pose.x:.2f}, {pose.y:.2f})")

    def _move(self, command: Command) -> str:
        """Pause the mission, run one fixed move, then resume the mission.

        Returns:
            What was started, for the acknowledgement.
        """
        client = self._spin if command.kind == "turn" else self._drive
        if not client.server_is_ready():
            return "behavior_server is not running; move refused"
        with self._lock:
            if self._moving:
                return "a move is already running; ignored"
            self._moving = True
            self._resume = self._last_goal
        self._publish_clear()  # rl_supervisor stands down, so RL cannot fight the move
        allowance = DurationMsg(sec=int(self._move_allowance))
        if command.kind == "turn":
            future = self._spin.send_goal_async(
                Spin.Goal(target_yaw=command.amount, time_allowance=allowance)
            )
            what = f"turning {math.degrees(command.amount):.0f} deg"
        else:
            drive = DriveOnHeading.Goal(
                speed=math.copysign(self._move_speed, command.amount)
            )
            drive.target.x = command.amount
            drive.time_allowance = allowance
            future = self._drive.send_goal_async(drive)
            what = f"driving {command.amount:+.2f} m"
        future.add_done_callback(self._on_move_accepted)
        return what

    def _on_move_accepted(self, future: Any) -> None:
        handle = future.result()
        if handle is None or not handle.accepted:
            self._end_move("move rejected by behavior_server")
            return
        handle.get_result_async().add_done_callback(
            lambda result: self._end_move(_move_outcome(result.result()))
        )

    def _end_move(self, outcome: str) -> None:
        """Resume the paused mission's goal, if it still stands."""
        with self._lock:
            self._moving = False
            resume, self._resume = self._resume, None
            target = self._mission.target
            if resume is not None and target:
                stamp = self.get_clock().now().to_msg()
                self._publish_goal(resume, stamp)
                outcome = f"{outcome}; resuming"
        self._publish_decision(target, None, 0.0, None, outcome)

    def _explain_tick(self) -> None:
        """Once per new target, publish what the reasoner thinks, for people."""
        mission, snap = self._snapshot()
        if (
            not self._explain
            or mission.kind != "goto"
            or not mission.target
            or mission.number == self._explained
            or snap is None
        ):
            return
        self._explained = mission.number
        jpeg = self._jpeg(snap.image)
        if jpeg is None:
            return
        start = time.monotonic()
        try:
            thinking, answer = self._client.explain(
                jpeg, mission.target, self._explain_timeout
            )
        except ReasonerError as exc:
            thinking, answer = "", f"reasoner: {exc}"
        report = {
            "target": mission.target,
            "latency": round(time.monotonic() - start, 2),
            "thinking": thinking.strip(),
            "answer": answer.strip(),
        }
        self._thoughts_pub.publish(String(data=json.dumps(report)))

    def _jpeg(self, image: Image) -> bytes | None:
        """The colour frame as JPEG bytes, or None if encoding failed."""
        frame = self._bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
        ok, jpeg = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
        )
        return jpeg.tobytes() if ok else None

    def _robot_pose(self, timeout: Duration) -> Pose2D:
        """The rover's latest map pose; raises TransformException without one."""
        tf = self._tf_buffer.lookup_transform(
            self._map_frame, self._base_frame, Time(), timeout
        ).transform
        r = tf.rotation
        yaw = yaw_from_quaternion(r.x, r.y, r.z, r.w)
        return Pose2D(tf.translation.x, tf.translation.y, yaw)

    def _go_home(self) -> str:
        """Start driving home; call with the lock held.

        Returns:
            What happened. Without a home the current mission is ended, so
            the rover does not carry on with something else.
        """
        home = self._home
        if home is None:
            self._set_target("")
            return "home is unknown until the map pose exists; target cleared"
        self._set_target("home", kind="home")
        home = self._publish_goal(home, self.get_clock().now().to_msg())
        self._mission.goal = (home.x, home.y)
        return f"driving home to ({home.x:.2f}, {home.y:.2f})"

    def _drop_unreachable(self, status: dict[str, Any]) -> str:
        """Give up on our goal if nobody can drive to it; call with the lock held.

        Args:
            status: The supervisor's report.

        Returns:
            What was given up on, or an empty string.
        """
        goal = tuple(status.get("goal") or ())
        gave_up = status.get("mode") in ("waiting", "stopped")
        frontier = self._commitment.goal
        now = time.monotonic()
        if self._mission.kind == "home":
            # There is nowhere else to go; the supervisor keeps retrying.
            return ""
        if gave_up and goal and goal == self._mission.goal:
            self._mission.give_up(now + self._target_retry_time)
            note = "could not reach the target; searching elsewhere"
        # Another frontier costs nothing, so a missing route is enough.
        elif (
            frontier is not None
            and goal == (frontier.x, frontier.y)
            and (gave_up or "no route" in status.get("reason", ""))
        ):
            self._commitment.reject(now)
            surveying = self._mission.kind == "explore" and self._memory.enabled
            if not surveying:
                note = "could not reach the frontier; choosing another"
            else:
                self._no_route += 1
                if self._no_route >= SURVEY_MAX_NO_ROUTE:
                    self._set_target("")
                    return (
                        f"rover needs help: no route to {self._no_route} spots in a row; "
                        "check the map pose in RViz, then try 'go back' or the joystick"
                    )
                note = "could not reach the spot; choosing another"
        else:
            return ""
        self._publish_clear()
        return note

    def _set_target(
        self, target: str, stand_down: bool = True, kind: Kind = "goto"
    ) -> None:
        """Replace the target; call with the lock held.

        Args:
            target: The new target; empty ends the mission.
            stand_down: Whether ending the mission also cancels the goal.
            kind: What to do with the target.
        """
        self._mission.start(target, kind)
        self._commitment.release()
        self._exhausted_since = None
        self.get_logger().info(f"target: {target!r}" if target else "target cleared")
        if not target and stand_down:
            self._publish_clear()

    def _snapshot(self) -> tuple[Mission, Snapshot | None]:
        """The current mission and inputs, or None if any input is missing or stale."""
        with self._lock:
            mission, image, depth, info = (
                replace(self._mission),
                self._image,
                self._depth,
                self._info,
            )
        if image is None or depth is None or info is None:
            return mission, None
        # Both must be fresh: the pixel chosen in the image is projected with
        # the depth image, at the depth image's pose.
        now = self.get_clock().now()
        for msg in (image, depth):
            age = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            if age > self._sensor_timeout:
                return mission, None
        return mission, Snapshot(image, depth, info)

    def _describe_goal_image(self) -> None:
        """Replace the target with the phrase describing a new goal image."""
        with self._lock:
            photo, self._goal_image = self._goal_image, None
            number = self._mission.number
        if photo is None:
            return
        start = time.monotonic()
        try:
            phrase = self._client.describe(photo)
        except ReasonerError as exc:
            self._publish_decision(
                "(goal image)", None, time.monotonic() - start, None, f"reasoner: {exc}"
            )
            return
        with self._lock:
            # A stop or a new goal that came in meanwhile wins.
            if self._mission.number != number:
                return
            self._set_target(phrase)
        self._publish_decision(
            phrase, None, time.monotonic() - start, None, "goal image described"
        )

    def _tick(self) -> None:
        if self._moving:
            return
        self._describe_goal_image()
        mission, snap = self._snapshot()
        target = mission.target
        if not target or mission.kind == "home":
            return
        if mission.kind == "explore" and self._memory.enabled and self._growing():
            # No saved map: explore the frontiers, remembering what is seen.
            scanned = self._scan(snap) if snap is not None else "camera stale"
            goal, note = self._explore_step(mission)
            self._publish_decision(target, None, 0.0, goal, f"{scanned}; {note}")
            return
        if mission.kind == "explore" and self._memory.enabled:
            goal, note = self._survey_step(mission, snap)
            self._publish_decision(target, None, 0.0, goal, note)
            return
        if mission.kind == "explore":
            goal, note = self._explore_step(mission)
            self._publish_decision(target, None, 0.0, goal, note)
            return
        if snap is None:
            self._publish_decision(
                target, None, 0.0, None, "camera input missing or stale"
            )
            return
        jpeg = self._jpeg(snap.image)
        if jpeg is None:
            self._publish_decision(target, None, 0.0, None, "jpeg encoding failed")
            return
        start = time.monotonic()
        try:
            decision = self._client.decide(jpeg, target)
        except ReasonerError as exc:
            self._publish_decision(
                target, None, time.monotonic() - start, None, f"reasoner: {exc}"
            )
            return
        latency = time.monotonic() - start
        goal, seen, note = (
            self._ground(decision, snap)
            if decision.is_goto
            else (None, None, "target not in view")
        )
        with self._lock:
            if self._mission.number != mission.number:
                return
            # The supervisor may have given up on the target meanwhile.
            mission = replace(self._mission)
        # The second sighting would confirm: ask once whether it really is the target.
        if (
            seen is not None
            and mission.sightings >= 1
            and not mission.verified
            and not self._verified(jpeg, mission)
        ):
            goal, seen = None, None
            note = "pointed at something that is not the target"
            with self._lock:
                if self._mission.number == mission.number:
                    self._mission.forget()
                mission = replace(self._mission)
        blocked = seen is not None and mission.is_blocked(seen, time.monotonic())
        if blocked:
            note = "target in view but unreachable"
        # Seen but out of depth range (far, or a shiny surface): search toward
        # it rather than wait for depth that may never come.
        if blocked or seen is None or not decision.is_goto or note == NO_DEPTH:
            goal = None
            if mission.looks:
                note = f"{note}; {self._missed_look(mission)}"
            elif mission.goal is not None:
                note = f"{note}; driving to where it was last seen"
            elif (goal := self._recall(mission)) is not None:
                note = f"{note}; driving to where memory has it"
            elif self._memory.enabled and not self._growing():
                # A saved map has no frontiers: once memory is spent, tour it.
                goal, search_note = self._search_step(mission)
                note = f"{note}; {search_note}"
            elif self._explore:
                goal, explore_note = self._explore_step(mission, jpeg, snap)
                note = f"{note}; {explore_note}"
            self._publish_decision(target, decision, latency, goal, note)
            return
        with self._lock:
            if self._mission.number != mission.number:
                # Cancelled or replaced while the reasoner was answering.
                return
            if seen is not None and not self._mission.sight(seen):
                goal, note = None, "seen elsewhere once; keeping the current goal"
            elif goal is not None:
                self._remember(target)
                self._commitment.release()
                goal = self._publish_goal(goal, snap.depth.header.stamp)
                self._mission.goal = (goal.x, goal.y)
            elif note == WITHIN_STANDOFF and self._mission.confirmed:
                self._remember(target)
                self._set_target("")
                note = f"{note}; arrived, mission complete"
        self._publish_decision(target, decision, latency, goal, note)

    def _verified(self, jpeg: bytes, mission: Mission) -> bool:
        """Ask once per mission whether the target really is in view."""
        try:
            present = self._client.verify(jpeg, mission.target, self._scan_timeout)
        except ReasonerError as exc:
            self.get_logger().warning(f"verify failed: {exc}")
            return False
        if present:
            with self._lock:
                if self._mission.number == mission.number:
                    self._mission.verified = True
        return present

    def _missed_look(self, mission: Mission) -> str:
        """One frame at the goal without the target; forget it once looking ends."""
        with self._lock:
            if (
                self._mission.number != mission.number
                or not self._mission.missed_look()
            ):
                return "looking for it here"
            recalled = self._memory.recall(mission.target)
            if recalled and recalled[0] == self._mission.seen:
                self._memory.forget(mission.target)  # it is no longer there
            self._mission.forget()
        return "not here after all; searching"

    def _remember(self, target: str) -> None:
        """Store a confirmed target's position; call with the lock held.

        Only while localized, or a wrong pose would be saved as a right one.
        """
        if (
            self._mission.confirmed
            and self._localized
            and self._mission.seen
            and worth_saving(target)
        ):
            self._memory.remember(target, self._mission.seen)

    def _recall(self, mission: Mission) -> Pose2D | None:
        """Drive to the remembered place the target most likely is at.

        An object saved under the target's name wins; otherwise the reasoner
        chooses among everything remembered, objects and captioned views. A
        place is tried once per mission, and arrival still needs the camera
        to confirm the target.

        Returns:
            The goal published, or None.
        """
        with self._lock:
            trusted = self._localized
        if not trusted or mission.seen is not None or mission.recall_spent:
            return None
        place = self._choose_place(mission)
        if place is None:
            with self._lock:
                if self._mission.number == mission.number:
                    self._mission.recall_spent = True
            return None
        try:
            robot = self._robot_pose(self._tf_timeout)
        except tf2_ros.TransformException:
            return None
        x, y = place.at
        if place.yaw is None:
            goal = standoff_goal(robot, x, y, self._standoff)
        else:  # a view: stand where it was taken, facing the same way
            goal = Pose2D(x, y, place.yaw)
        with self._lock:
            if self._mission.number != mission.number:
                return None
            self._mission.tried.append(place.at)
            if goal is None:
                return None  # already there; the camera has to find it
            self._commitment.release()
            goal = self._publish_goal(goal, self.get_clock().now().to_msg())
            self._mission.goal = (goal.x, goal.y)
            if place.yaw is None:
                self._mission.seen, self._mission.sightings = place.at, 1
            else:
                self._mission.looks = 0
        return goal

    def _choose_place(self, mission: Mission) -> Place | None:
        """The untried remembered place most likely to hold the target.

        The reasoner ranks a few places once per mission; they are tried in
        order, then the caller falls back to searching.
        """
        now = time.monotonic()
        places = [
            p
            for p in self._memory.places()
            if p.at not in mission.tried and not mission.is_blocked(p.at, now)
        ]
        if not places:
            return None
        found = self._memory.recall(mission.target)
        if found is not None:
            for p in places:
                if p.yaw is None and p.at == found[0]:
                    return p
        if self._ranked[0] == mission.number:
            # One ranking per mission: past its few picks the search tour,
            # which sweeps the map in order, beats hopping between guesses.
            return next((p for p in self._ranked[1] if p in places), None)
        # A view's caption is cut to its first clause: measured, the long ones
        # pulled every answer toward the same few views.
        lines = [
            f"object '{p.label}' at ({p.at[0]:.1f}, {p.at[1]:.1f})"
            if p.yaw is None
            else f"view from ({p.at[0]:.1f}, {p.at[1]:.1f}): {p.label.split(',')[0][:70]}"
            for p in places
        ]
        start = time.monotonic()
        try:
            picks, thinking = self._client.recall(
                mission.target, lines, self._recall_thinking, self._recall_timeout
            )
        except ReasonerError as exc:
            self.get_logger().warning(f"recall failed: {exc}")
            return None
        report = {
            "target": mission.target,
            "latency": round(time.monotonic() - start, 2),
            "thinking": thinking.strip(),
            "answer": [lines[i] for i in picks],
        }
        self._thoughts_pub.publish(String(data=json.dumps(report)))
        self._ranked = (mission.number, [places[i] for i in picks])
        return places[picks[0]] if picks else None

    def _plan_survey(self) -> str:
        """Spots spread over the saved map to visit; call with the lock held.

        A saved map has no frontiers, so "explore" tours it instead.
        """
        grid = self._grid
        try:
            robot = self._robot_pose(self._tf_timeout)
        except tf2_ros.TransformException:
            self._set_target("")
            return "no map pose yet; survey not started"
        if grid is None:
            self._set_target("")
            return "no map received; survey not started"
        info = grid.info
        cells = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
        self._spots = survey_points(
            cells,
            info.resolution,
            (info.origin.position.x, info.origin.position.y),
            (robot.x, robot.y),
            self._survey_spacing,
            self._survey_clearance,
        )
        self._spot = None
        self._spots_mission = self._mission.number
        self._no_route = 0
        return f"surveying {len(self._spots)} spots, remembering what the camera sees"

    def _survey_step(
        self, mission: Mission, snap: Snapshot | None
    ) -> tuple[Pose2D | None, str]:
        """Scan the frame for objects, then keep touring the spots.

        Returns:
            The goal published, or None when the current one stands, and a
            note for the report.
        """
        seen = self._scan(snap) if snap is not None else "camera stale"
        return self._tour(mission, seen, "survey complete")

    def _search_step(self, mission: Mission) -> tuple[Pose2D | None, str]:
        """Tour the survey spots while each decision's frame looks for the target.

        Returns:
            As for _survey_step.
        """
        with self._lock:
            if self._mission.number != mission.number:
                return None, "target changed"
            if self._spots_mission != mission.number:
                planned = self._plan_survey()
                if not self._mission.target:
                    return None, planned
        return self._tour(
            mission, "memory spent, searching", "searched every spot; not found"
        )

    def _tour(
        self, mission: Mission, seen: str, finished: str
    ) -> tuple[Pose2D | None, str]:
        """Hold the current spot or send the nearest one left.

        Args:
            mission: The mission the tour belongs to.
            seen: Note on this frame, prefixed to the report.
            finished: Note when no spot is left; the mission then ends.

        Returns:
            As for _survey_step.
        """
        try:
            robot = self._robot_pose(self._tf_timeout)
        except tf2_ros.TransformException as exc:
            return None, f"{seen}; tf: {exc}"
        now = time.monotonic()
        with self._lock:
            if self._mission.number != mission.number:
                return None, "target changed"
            # A spot is a frontier the detector never moves, so Commitment's
            # arrival, timeout and rejection apply unchanged.
            current = [self._commitment.goal] if self._commitment.goal else []
            if self._commitment.holds(robot.x, robot.y, current, now):
                return None, f"{seen}; heading to the next spot"
            if self._spot in self._spots:
                self._spots.remove(self._spot)  # reached, timed out or unreachable
                sx, sy = self._spot
                if (
                    math.hypot(sx - robot.x, sy - robot.y)
                    <= self._commitment.arrival_radius
                ):
                    self._no_route = 0
            if not self._spots:
                self._set_target("")
                return None, f"{seen}; {finished}"
            self._spot = min(
                self._spots, key=lambda s: math.hypot(s[0] - robot.x, s[1] - robot.y)
            )
            x, y = self._spot
            goal = Pose2D(x, y, math.atan2(y - robot.y, x - robot.x))
            self._commitment.commit(Frontier(x, y, goal.yaw), now)
            self._publish_goal(goal, self.get_clock().now().to_msg())
        return goal, f"{seen}; {len(self._spots)} spots left"

    def _scan(self, snap: Snapshot) -> str:
        """Ask what objects this frame shows; remember what two looks agree on.

        Returns:
            A note naming what was seen and saved.
        """
        jpeg = self._jpeg(snap.image)
        if jpeg is None:
            return "nothing scanned"
        try:
            scene, items = self._client.scan(
                jpeg, self._scan_max_items, self._scan_timeout
            )
        except ReasonerError as exc:
            return f"scan failed: {exc}"
        self._describe(scene)
        notes = []
        for name, point in items:
            if not worth_saving(name):
                continue
            _, at, _ = self._ground(Decision("goto", point), snap)
            if at is None:
                notes.append(f"{name} (no depth)")
                continue
            with self._lock:
                confirmed = (
                    self._candidates.sight(name, at)
                    and self._localized
                    and not self._no_route
                )
                if confirmed:
                    self._memory.remember(name, at)
            notes.append(f"{name} saved" if confirmed else f"{name} seen")
        return "sees " + ", ".join(notes) if notes else "sees nothing worth saving"

    def _describe(self, scene: str) -> None:
        """Remember the scene caption at the rover's pose, if that is trusted."""
        with self._lock:
            trusted = self._localized and not self._no_route
        if not trusted or not scene:
            return
        try:
            robot = self._robot_pose(self._tf_timeout)
        except tf2_ros.TransformException:
            return
        self._memory.describe((robot.x, robot.y, robot.yaw), scene)

    def _growing(self) -> bool:
        """Whether the map is still being built: the frontier detector is running.

        On a saved map no detector runs, so explore tours survey spots instead.
        """
        # No lock: callers may hold it, and reading one reference is atomic.
        return self._frontiers is not None

    def _explore_step(
        self, mission: Mission, jpeg: bytes = b"", snap: Snapshot | None = None
    ) -> tuple[Pose2D | None, str]:
        """Drive to a frontier to search from, or keep the one being pursued.

        Without a camera frame the widest frontier is chosen, with no hint.

        Returns:
            The goal published, or None when the current one stands or no
            frontier is available, and a note for the report.
        """
        try:
            robot = self._robot_pose(self._tf_timeout)
        except tf2_ros.TransformException as exc:
            return None, f"tf: {exc}"
        rx, ry = robot.x, robot.y
        with self._lock:
            if self._frontiers is None:
                return None, "no frontiers received; is frontier_detector running?"
            frontiers = list(self._frontiers)
            if self._commitment.holds(rx, ry, frontiers, time.monotonic()):
                return None, "pursuing the chosen frontier"
        hint, hint_note = (
            self._hint_heading(jpeg, mission.target, snap)
            if self._explore_hint and snap is not None
            else (None, "no hint")
        )
        with self._lock:
            candidates = self._commitment.available(frontiers, time.monotonic())
        chosen, how = choose_frontier(
            rx, ry, candidates, hint, self._max_error, self._min_range
        )
        with self._lock:
            if self._mission.number != mission.number:
                return None, "target changed"
            if chosen is None:
                now = time.monotonic()
                if self._exhausted_since is None:
                    # Nothing left to explore: stand the rover down once
                    # rather than leave a stale goal.
                    self._exhausted_since = now
                    self._publish_clear()
                if mission.kind == "explore":
                    # The list lags the map, so one empty look is not the end.
                    if now - self._exhausted_since < self._finish_delay:
                        return None, f"{how}; waiting for the map to catch up"
                    skipped = len(frontiers) - len(candidates)
                    self._set_target("")
                    return None, f"exploration complete; {skipped} places unreachable"
                return None, f"{how}, target not found ({hint_note})"
            self._exhausted_since = None
            self._commitment.commit(chosen, time.monotonic())
            goal = Pose2D(chosen.x, chosen.y, chosen.yaw)
            self._publish_goal(goal, self.get_clock().now().to_msg())
            self._mission.goal = None
        return goal, f"{how} ({hint_note})"

    def _hint_heading(
        self, jpeg: bytes, target: str, snap: Snapshot
    ) -> tuple[float | None, str]:
        """Ask the reasoner which way to look, as a map-frame heading."""
        try:
            point = self._client.explore_point(jpeg, target)
        except ReasonerError as exc:
            return None, f"hint failed: {exc}"
        info, header = snap.info, snap.image.header
        w, h = snap.image.width, snap.image.height
        k = Intrinsics(
            info.k[0], info.k[4], info.k[2], info.k[5], info.width, info.height
        ).scaled(w, h)
        u, v = grid_to_pixel(point, w, h)
        # Any depth along the ray gives the same heading; 1 m is arbitrary.
        ray = PointStamped(header=header)
        ray.point.x, ray.point.y, ray.point.z = back_project(u, v, 1.0, k)
        origin = PointStamped(header=header)
        try:
            to_map = self._tf_buffer.lookup_transform(
                self._map_frame,
                header.frame_id,
                Time.from_msg(header.stamp),
                self._tf_timeout,
            )
        except tf2_ros.TransformException as exc:
            return None, f"hint tf: {exc}"
        o, r = (
            do_transform_point(origin, to_map).point,
            do_transform_point(ray, to_map).point,
        )
        heading = ray_heading(o.x, o.y, r.x, r.y)
        return heading, f"hint at {list(point)}"

    def _ground(
        self, decision: Decision, snap: Snapshot
    ) -> tuple[Pose2D | None, tuple[float, float] | None, str]:
        """Lift the decision's point into the map.

        Returns:
            The goal short of the target, the target's own position, and a
            note. Either position is None when there is none.
        """
        depth = depth_in_metres(
            self._bridge.imgmsg_to_cv2(snap.depth), snap.depth.encoding
        )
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
            return None, None, NO_DEPTH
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
            return None, None, f"tf: {exc}"
        target = do_transform_point(point, to_map).point
        r = robot_tf.transform
        robot = Pose2D(
            r.translation.x,
            r.translation.y,
            yaw_from_quaternion(r.rotation.x, r.rotation.y, r.rotation.z, r.rotation.w),
        )
        goal = standoff_goal(robot, target.x, target.y, self._standoff)
        if goal is None:
            return None, (target.x, target.y), WITHIN_STANDOFF
        return goal, (target.x, target.y), "goal published"

    def _publish_goal(self, goal: Pose2D, stamp: StampMsg) -> Pose2D:
        """Send a goal, moved to the nearest cell with room; returns what was sent.

        The supervisor echoes the sent goal on arrival, so callers must record
        the returned one, not their own.
        """
        grid = self._grid
        if grid is not None:
            info = grid.info
            spot = open_spot(
                np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width),
                info.resolution,
                (info.origin.position.x, info.origin.position.y),
                (goal.x, goal.y),
                GOAL_CLEARANCE,
                GOAL_REACH,
            )
            if spot is not None:
                goal = Pose2D(spot[0], spot[1], goal.yaw)
        msg = PoseStamped()
        msg.header.frame_id = self._map_frame
        msg.header.stamp = stamp
        msg.pose.position.x, msg.pose.position.y = goal.x, goal.y
        msg.pose.orientation.z = math.sin(goal.yaw / 2.0)
        msg.pose.orientation.w = math.cos(goal.yaw / 2.0)
        self._goal_pub.publish(msg)
        self._last_goal = goal
        return goal

    def _publish_clear(self) -> None:
        """A non-finite position, the workspace convention for "no goal"."""
        msg = PoseStamped()
        msg.header.frame_id = self._map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = msg.pose.position.y = math.nan
        msg.pose.orientation.w = 1.0
        self._goal_pub.publish(msg)
        self._last_goal = None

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
        data = json.dumps(report)
        self._decision_pub.publish(String(data=data))
        self.get_logger().info(data)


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


def _move_outcome(wrapped: Any) -> str:
    """Plain words for a spin or drive result."""
    if wrapped is None:
        return "move ended without a result"
    code = wrapped.result.error_code
    if code == 0:
        return "move done"
    if code in (Spin.Result.COLLISION_AHEAD, DriveOnHeading.Result.COLLISION_AHEAD):
        return "move stopped: obstacle in the way; use the joystick if it is stuck"
    return f"move failed (error {code})"
