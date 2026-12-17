"""Push-to-talk voice commands for cosmos_bridge.

Holding the gamepad's talk button records from the microphone; releasing it
sends the utterance to voice_server. A transcript that parses as a command
goes out unchanged on the cosmos_bridge goal topic, where cosmos_bridge reads
it with the same parser; "stop" there cancels the mission. It is a mission stop,
not a safety stop: the gamepad e-stop stays the only emergency stop.
"""

from __future__ import annotations

import threading
from typing import Any

import rclpy
from cosmos_bridge.commands import parse_command
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from voice_bridge.audio import Recorder
from voice_bridge.stt_client import SttError, transcribe

SAMPLE_RATE = 16000  # Hz, what voice_server expects
BYTES_PER_SECOND = SAMPLE_RATE * 2  # 16-bit mono


class VoiceBridge(Node):
    """Records on the talk button, transcribes, and publishes the goal."""

    def __init__(self) -> None:
        super().__init__("voice_bridge")
        p = self.declare_parameter
        p("talk_button", 0)
        p("server_url", "http://127.0.0.1:8001")
        p("request_timeout", 10.0)
        p("min_seconds", 0.3)
        p("max_seconds", 15.0)
        p(
            "capture_command",
            ["arecord", "-q", "-t", "raw", "-f", "S16_LE", "-c", "1", "-r", "16000"],
        )
        p("goal_text_topic", "/cosmos/goal_text")
        p("transcript_topic", "/voice/transcript")

        def get(name: str) -> Any:
            return self.get_parameter(name).value

        self._button = int(get("talk_button"))
        self._url = str(get("server_url"))
        self._timeout = float(get("request_timeout"))
        self._min_bytes = int(float(get("min_seconds")) * BYTES_PER_SECOND)
        max_bytes = int(float(get("max_seconds")) * BYTES_PER_SECOND)
        self._recorder = Recorder(list(get("capture_command")), max_bytes)
        self._pressed = False
        # The newest recording waiting for the worker, which handles one at a
        # time. A newer one replaces it: the last thing said is what counts.
        self._lock = threading.Lock()
        self._pending: bytes | None = None
        self._working = False

        self._goal_pub = self.create_publisher(String, str(get("goal_text_topic")), 10)
        self._transcript_pub = self.create_publisher(
            String, str(get("transcript_topic")), 10
        )
        self.create_subscription(Joy, "joy", self._on_joy, 10)
        self.get_logger().info(
            f"hold button {self._button} to talk; server {self._url}"
        )

    def _on_joy(self, msg: Joy) -> None:
        pressed = len(msg.buttons) > self._button and bool(msg.buttons[self._button])
        if pressed == self._pressed:
            return
        self._pressed = pressed
        if pressed:
            self._recorder.start()
            return
        pcm = self._recorder.stop()
        if len(pcm) < self._min_bytes:
            self.get_logger().info("too short, ignored")
            return
        with self._lock:
            if self._pending is not None:
                self.get_logger().warn("replacing a command not yet transcribed")
            self._pending = pcm
            if self._working:
                return
            self._working = True
        # Transcription takes most of a second; the joy callback must not
        # wait on it.
        threading.Thread(target=self._work, daemon=True).start()

    def _work(self) -> None:
        """Handles waiting recordings until none is left."""
        while True:
            with self._lock:
                pcm, self._pending = self._pending, None
                if pcm is None:
                    self._working = False
                    return
            self._handle(pcm)

    def _handle(self, pcm: bytes) -> None:
        try:
            text = transcribe(self._url, pcm, self._timeout)
        except SttError as exc:
            self.get_logger().error(f"speech-to-text failed: {exc}")
            return
        self._transcript_pub.publish(String(data=text))
        command = parse_command(text)
        if command.kind == "ignore":
            self.get_logger().info(f"{text!r} -> not a command, ignored")
            return
        # cosmos_bridge reads the words with the same parser.
        self._goal_pub.publish(String(data=text))
        self.get_logger().info(f"{text!r} -> {command.kind} {command.target}")

    def destroy_node(self) -> None:
        """Ends any capture in progress so the recorder process exits."""
        self._recorder.stop()
        super().destroy_node()


def main() -> None:
    """Runs the node until interrupted."""
    rclpy.init()
    node = VoiceBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
