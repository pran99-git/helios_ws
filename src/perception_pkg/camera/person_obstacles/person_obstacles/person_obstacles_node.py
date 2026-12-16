"""ROS adapter: ZED object detections in, person obstacle clouds out."""

from typing import Any

import rclpy
import tf2_geometry_msgs  # noqa: F401  registers PointStamped with tf2
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from zed_msgs.msg import ObjectsStamped

from person_obstacles.people import (
    Detection,
    Point3,
    clearing_fan,
    disk_points,
    select_people,
)


class PersonObstaclesNode(Node):
    """Publishes a disk of points around every person the ZED detects.

    Three clouds, all in the base frame and stamped with the camera frame:
    personal space and clearing for the costmaps, keep-out for the collision
    monitor. They are published for every detection message, empty or not, so
    a consumer can tell "nobody there" from "detection stopped".
    """

    def __init__(self) -> None:
        super().__init__("person_obstacles")
        p = self.declare_parameter
        self.base_frame = str(p("base_frame", "base_link").value)
        self.label = str(p("person_label", "PERSON").value)
        self.min_confidence = float(p("min_confidence", 50.0).value)
        self.max_range = float(p("max_range", 5.0).value)
        self.personal_space = float(p("personal_space_radius", 0.45).value)
        self.keep_out = float(p("keep_out_radius", 0.35).value)
        self.spacing = float(p("point_spacing", 0.04).value)
        self.clear_radius = float(p("clearing_radius", 6.0).value)
        self.height = float(p("point_height", 0.12).value)
        self.tf_timeout = float(p("tf_timeout", 0.1).value)

        self.fan = clearing_fan(self.clear_radius, self.spacing, self.height)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub_space = self.create_publisher(
            PointCloud2,
            str(p("personal_space_topic", "people/personal_space").value),
            1,
        )
        self.pub_keep = self.create_publisher(
            PointCloud2, str(p("keep_out_topic", "people/keep_out").value), 1
        )
        self.pub_clear = self.create_publisher(
            PointCloud2, str(p("clearing_topic", "people/clearing").value), 1
        )
        self.create_subscription(
            ObjectsStamped,
            str(p("objects_topic", "/zed/zed_node/obj_det/objects").value),
            self.on_objects,
            qos_profile_sensor_data,
        )

    def on_objects(self, msg: ObjectsStamped) -> None:
        """Converts one detection frame to person obstacle clouds."""
        detections = [
            Detection(
                o.label,
                float(o.confidence),
                (float(o.position[0]), float(o.position[1]), float(o.position[2])),
                int(o.tracking_state),
            )
            for o in msg.objects
        ]
        people = select_people(
            detections, self.label, self.min_confidence, self.max_range
        )
        try:
            centres = [self.to_base(msg.header, person) for person in people]
        except TransformException as e:
            # Publishing nothing lets the collision monitor's source timeout
            # stop the rover, rather than reporting an empty scene.
            self.get_logger().warning(
                f"No transform for detections: {e}", throttle_duration_sec=2.0
            )
            return
        header = Header(stamp=msg.header.stamp, frame_id=self.base_frame)
        space: list[Point3] = []
        keep: list[Point3] = []
        for x, y in centres:
            space += disk_points(x, y, self.personal_space, self.spacing, self.height)
            keep += disk_points(x, y, self.keep_out, self.spacing, self.height)
        self.pub_space.publish(point_cloud2.create_cloud_xyz32(header, space))
        self.pub_keep.publish(point_cloud2.create_cloud_xyz32(header, keep))
        self.pub_clear.publish(point_cloud2.create_cloud_xyz32(header, self.fan))

    def to_base(self, header: Any, position: Point3) -> tuple[float, float]:
        """Transforms a camera-frame position to (x, y) in the base frame."""
        point = PointStamped(header=header)
        point.point.x, point.point.y, point.point.z = position
        out = self.tf_buffer.transform(
            point,
            self.base_frame,
            timeout=Duration(seconds=self.tf_timeout),
        )
        return out.point.x, out.point.y


def main(args: list[str] | None = None) -> None:
    """Runs the node until shutdown."""
    rclpy.init(args=args)
    node = PersonObstaclesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
