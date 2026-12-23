"""Send cosmos_bridge a goal and confirm that it arrived.

Usage:
    ros2 run cosmos_bridge send_goal the black chair
    ros2 run cosmos_bridge send_goal stop
    ros2 run cosmos_bridge send_goal_image path/to/photo.jpg

`ros2 topic pub --once` exits after matching any one subscriber, which may be
a bag recorder. This repeats the message until the bridge acknowledges it.
"""

import json
import sys
import time
from pathlib import Path

import rclpy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from cosmos_bridge.commands import IMAGE_RECEIPT, parse_command, receipt

TIMEOUT = 10.0  # s to wait for the bridge's acknowledgement
RESEND_PERIOD = 0.5  # s between attempts


def send(topic: str, msg: String | CompressedImage, expected: str) -> None:
    """Publishes until the bridge acknowledges, or exits with an error.

    Args:
        topic: The goal topic.
        msg: The goal.
        expected: How the acknowledging decision's note starts.
    """
    rclpy.init()
    node = rclpy.create_node("send_goal")
    notes: list[str] = []

    def on_decision(report: String) -> None:
        note = json.loads(report.data)["note"]
        if note.startswith(expected):
            notes.append(note)

    node.create_subscription(String, "/cosmos/decision", on_decision, 10)
    pub = node.create_publisher(type(msg), topic, 10)
    deadline = time.monotonic() + TIMEOUT
    next_send = 0.0
    while not notes and time.monotonic() < deadline:
        if pub.get_subscription_count() and time.monotonic() >= next_send:
            pub.publish(msg)
            next_send = time.monotonic() + RESEND_PERIOD
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not notes:
        sys.exit(
            "NOT CONFIRMED: cosmos_bridge did not acknowledge. "
            "If the rover is moving, use the gamepad e-stop."
        )
    print(notes[0])


def main() -> None:
    """Sends the words on the command line as a text goal."""
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    text = " ".join(sys.argv[1:]).strip()
    if parse_command(text).kind == "ignore":
        text = f"go to {text}"  # a bare name, as in "send_goal the black chair"
    send("/cosmos/goal_text", String(data=text), receipt(text))


def main_image() -> None:
    """Sends one JPEG or PNG file as an image goal."""
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = Path(sys.argv[1])
    msg = CompressedImage(
        format=path.suffix.lstrip(".").lower(), data=path.read_bytes()
    )
    send("/cosmos/goal_image", msg, IMAGE_RECEIPT)
