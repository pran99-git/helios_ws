"""ROS adapter: republish the local costmap's lethal cells as a PointCloud2.

    /local_costmap/costmap (OccupancyGrid) -> /costmap_obstacles (PointCloud2)

The collision monitor reads the cloud as a source, so it remembers obstacles
that have dropped out of every live sensor's view. Points are in the costmap's
frame at z = 0 (the base_link plane, as the EKF runs two_d_mode) and keep the
costmap's stamp, so a stalled costmap trips the monitor's source_timeout.
"""

from __future__ import annotations

import rclpy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from costmap_obstacles.grid_points import lethal_points


class CostmapObstaclesNode(Node):
    """Turns each local costmap update into a cloud of nearby lethal cells."""

    def __init__(self) -> None:
        super().__init__("costmap_obstacles")
        self.declare_parameter("costmap_topic", "/local_costmap/costmap")
        self.declare_parameter("cloud_topic", "/costmap_obstacles")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("radius", 1.5)
        g = self.get_parameter
        self._base = str(g("base_frame").value)
        self._radius = float(g("radius").value)
        self._tf = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self._tf, self)
        self._pub = self.create_publisher(PointCloud2, str(g("cloud_topic").value), 1)
        self.create_subscription(
            OccupancyGrid, str(g("costmap_topic").value), self._on_costmap, 1
        )

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        try:
            t = self._tf.lookup_transform(
                msg.header.frame_id, self._base, rclpy.time.Time()
            )
        except tf2_ros.TransformException as exc:
            self.get_logger().warn(
                f"no robot pose in {msg.header.frame_id}: {exc}",
                throttle_duration_sec=5.0,
            )
            return
        o = msg.info.origin.position
        xy = lethal_points(
            msg.data,
            msg.info.width,
            msg.info.resolution,
            (o.x, o.y),
            (t.transform.translation.x, t.transform.translation.y),
            self._radius,
        )
        points = [(float(x), float(y), 0.0) for x, y in xy]
        self._pub.publish(point_cloud2.create_cloud_xyz32(msg.header, points))


def main() -> None:
    """Spin the node until shutdown."""
    rclpy.init()
    node = CostmapObstaclesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
