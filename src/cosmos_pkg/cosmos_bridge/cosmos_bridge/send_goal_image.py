"""Send a photo of a target to cosmos_bridge as an image goal.

Usage:
    ros2 run cosmos_bridge send_goal_image path/to/photo.jpg
"""

import sys
import time
from pathlib import Path

import rclpy
from sensor_msgs.msg import CompressedImage


def main() -> None:
    """Publishes one JPEG or PNG file on /cosmos/goal_image, then exits."""
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    path = Path(sys.argv[1])
    msg = CompressedImage(
        format=path.suffix.lstrip(".").lower(), data=path.read_bytes()
    )
    rclpy.init()
    node = rclpy.create_node("send_goal_image")
    pub = node.create_publisher(CompressedImage, "/cosmos/goal_image", 1)
    # Give discovery a moment; a message published before the bridge has
    # matched the publisher is dropped.
    end = time.monotonic() + 5.0
    while pub.get_subscription_count() == 0 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        sys.exit("cosmos_bridge is not subscribed to /cosmos/goal_image")
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()
