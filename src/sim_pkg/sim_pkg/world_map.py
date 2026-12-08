"""Exact occupancy map of a simulation world, for localization tests. No ROS.

A map built by SLAM carries SLAM's own errors, so a known-map test on it
cannot tell a localization fault from a mapping fault. This rasterises the
world's static collision boxes and cylinders where they cross the laser's
scan plane, giving the map a perfect SLAM run would produce, in the frame of a
rover spawned at the world origin.

Writes the PGM + YAML pair that nav2_map_server loads.
"""

import argparse
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

LASER_HEIGHT = 0.196  # m above the floor, base_footprint -> laser in the URDF

# map_server trinary values
OCCUPIED = 0
FREE = 254


@dataclass(frozen=True)
class Pose2D:
    """Planar pose: position in m, heading in rad."""

    x: float
    y: float
    z: float
    yaw: float

    def compose(self, child: "Pose2D") -> "Pose2D":
        """Returns `child`, given relative to this pose, in this pose's parent frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2D(
            self.x + c * child.x - s * child.y,
            self.y + s * child.x + c * child.y,
            self.z + child.z,
            self.yaw + child.yaw,
        )


@dataclass(frozen=True)
class Shape:
    """A collision shape in the world frame.

    Attributes:
        pose: Centre of the shape.
        size: (x, y, z) extent for a box, (radius, radius, length) for a cylinder, m.
        cylinder: True for a vertical cylinder, False for a box.
    """

    pose: Pose2D
    size: tuple[float, float, float]
    cylinder: bool

    def crosses_height(self, z: float) -> bool:
        """True if the shape's vertical extent contains height z."""
        return abs(z - self.pose.z) <= 0.5 * self.size[2]

    def half_extents(self) -> tuple[float, float]:
        """Half-width and half-height of the footprint's axis-aligned bounds, m."""
        if self.cylinder:
            return self.size[0], self.size[0]
        # A box of sides (sx, sy) rotated by yaw spans |c|sx + |s|sy in x and
        # |s|sx + |c|sy in y.
        c, s = abs(math.cos(self.pose.yaw)), abs(math.sin(self.pose.yaw))
        sx, sy = self.size[0], self.size[1]
        return 0.5 * (c * sx + s * sy), 0.5 * (s * sx + c * sy)

    def contains(self, x: float, y: float) -> bool:
        """True if the world point (x, y) lies inside the shape's footprint."""
        dx, dy = x - self.pose.x, y - self.pose.y
        if self.cylinder:
            return math.hypot(dx, dy) <= self.size[0]
        # Rotate the offset into the box's own axes.
        c, s = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy
        return abs(local_x) <= 0.5 * self.size[0] and abs(local_y) <= 0.5 * self.size[1]


def _pose(element: ET.Element | None) -> Pose2D:
    """Reads an SDF <pose> (x y z roll pitch yaw); roll and pitch are ignored."""
    text = element.text if element is not None else None
    if not text or not text.strip():
        return Pose2D(0.0, 0.0, 0.0, 0.0)
    x, y, z, _, _, yaw = (float(v) for v in text.split())
    return Pose2D(x, y, z, yaw)


def load_shapes(world: Path) -> list[Shape]:
    """Collects the box and cylinder collisions of every static model.

    Args:
        world: SDF world file.

    Returns:
        Shapes in the world frame. Planes and meshes are skipped.
    """
    root = ET.parse(world).getroot()
    shapes: list[Shape] = []
    for model in root.iter("model"):
        if (model.findtext("static") or "").strip() != "true":
            continue
        model_pose = _pose(model.find("pose"))
        for link in model.findall("link"):
            link_pose = model_pose.compose(_pose(link.find("pose")))
            for collision in link.findall("collision"):
                pose = link_pose.compose(_pose(collision.find("pose")))
                box = collision.find("geometry/box/size")
                cyl = collision.find("geometry/cylinder")
                if box is not None and box.text:
                    sx, sy, sz = (float(v) for v in box.text.split())
                    shapes.append(Shape(pose, (sx, sy, sz), cylinder=False))
                elif cyl is not None:
                    radius = float(cyl.findtext("radius", "0"))
                    length = float(cyl.findtext("length", "0"))
                    shapes.append(Shape(pose, (radius, radius, length), cylinder=True))
    return shapes


def _at_least_one_cell(shape: Shape, resolution: float) -> Shape:
    """Widens a thin shape so it covers at least one cell centre.

    A cylinder always contains a cell centre once its radius exceeds half the
    cell diagonal (0.71 cells), so 0.75 cells leaves room for rounding; a box
    always does once each side reaches one cell.
    """
    if shape.cylinder:
        r = max(shape.size[0], 0.75 * resolution)
        return Shape(shape.pose, (r, r, shape.size[2]), cylinder=True)
    sx = max(shape.size[0], resolution)
    sy = max(shape.size[1], resolution)
    return Shape(shape.pose, (sx, sy, shape.size[2]), cylinder=False)


def rasterise(
    shapes: list[Shape], resolution: float, height: float, margin: float = 0.5
) -> tuple[list[list[int]], tuple[float, float]]:
    """Builds the occupancy grid of the shapes that cross the scan plane.

    The grid spans every shape crossing the plane plus a margin, so the walls
    bound it. A cell is occupied if its centre lies inside any shape; thin
    shapes (chair legs) are widened to cover at least one cell, so they are
    not lost between cell centres.

    Args:
        shapes: World-frame shapes.
        resolution: Cell size, m.
        height: Scan plane height above the floor, m.
        margin: Free border around the shapes, m.

    Returns:
        Rows of cell values, top row first as PGM stores them, and the world
        (x, y) of the bottom-left cell corner.

    Raises:
        ValueError: If no shape crosses the scan plane.
    """
    sliced = [s for s in shapes if s.crosses_height(height)]
    if not sliced:
        raise ValueError(f"no shape crosses the scan plane at z={height} m")
    reach = [s.half_extents() for s in sliced]
    min_x = min(s.pose.x - r[0] for s, r in zip(sliced, reach, strict=True)) - margin
    max_x = max(s.pose.x + r[0] for s, r in zip(sliced, reach, strict=True)) + margin
    min_y = min(s.pose.y - r[1] for s, r in zip(sliced, reach, strict=True)) - margin
    max_y = max(s.pose.y + r[1] for s, r in zip(sliced, reach, strict=True)) + margin
    width = math.ceil((max_x - min_x) / resolution)
    rows = math.ceil((max_y - min_y) / resolution)

    grid = [[FREE] * width for _ in range(rows)]
    for shape in (_at_least_one_cell(s, resolution) for s in sliced):
        reach_y = shape.half_extents()[1]
        for row in range(rows):
            y = min_y + (row + 0.5) * resolution
            if abs(y - shape.pose.y) > reach_y:
                continue
            for col in range(width):
                if shape.contains(min_x + (col + 0.5) * resolution, y):
                    grid[row][col] = OCCUPIED
    grid.reverse()  # PGM rows run top (max y) to bottom
    return grid, (min_x, min_y)


def write_map(
    grid: list[list[int]], origin: tuple[float, float], resolution: float, out: Path
) -> None:
    """Writes the PGM image and the map_server YAML beside it.

    Args:
        grid: Cell values, top row first.
        origin: World (x, y) of the bottom-left cell corner, m.
        resolution: Cell size, m.
        out: Output path; the suffix is replaced by .pgm and .yaml.
    """
    pgm = out.with_suffix(".pgm")
    header = f"P5\n{len(grid[0])} {len(grid)}\n255\n".encode()
    pgm.write_bytes(header + bytes(v for row in grid for v in row))
    out.with_suffix(".yaml").write_text(
        f"image: {pgm.name}\n"
        "mode: trinary\n"
        f"resolution: {resolution}\n"
        f"origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
    )


def main() -> None:
    """Command line entry point: world_to_map WORLD OUT [--resolution] [--height]."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("world", type=Path, help="SDF world file")
    parser.add_argument("out", type=Path, help="output map path, without suffix")
    parser.add_argument("--resolution", type=float, default=0.05, help="cell size, m")
    parser.add_argument(
        "--height", type=float, default=LASER_HEIGHT, help="scan plane, m"
    )
    args = parser.parse_args()
    grid, origin = rasterise(load_shapes(args.world), args.resolution, args.height)
    write_map(grid, origin, args.resolution, args.out)
    print(f"wrote {args.out.with_suffix('.yaml')} ({len(grid[0])} x {len(grid)} cells)")
