"""Load the map and recorded robot pose for the stationary planner preview."""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Tuple

import numpy as np
import yaml

from .map_io import read_aligned_grid


MAP_FRAME = "map_nav"
ROBOT_FRAME = "base_footprint"


def coordinates(values, length, name):
    if not isinstance(values, (tuple, list)) or len(values) != length:
        raise ValueError(f"Invalid {name} in the planner preview snapshot")
    result = tuple(float(value) for value in values)
    if not all(map(math.isfinite, result)):
        raise ValueError(f"Non-finite {name} in the planner preview snapshot")
    return result


@dataclass(frozen=True)
class PreviewScene:
    map_yaml: Path
    grid: np.ndarray
    resolution: float
    origin: Tuple[float, float]
    position: Tuple[float, ...]
    orientation: Tuple[float, ...]
    reference_goal: Tuple[float, ...]

    def occupancy(self, x, y):
        height, width = self.grid.shape
        ox, oy = self.origin
        if not (ox <= x < ox + width * self.resolution and oy <= y < oy + height * self.resolution):
            return None
        i = math.floor((x - ox) / self.resolution)
        j = math.floor((y - oy) / self.resolution)
        if 0 <= i < width and 0 <= j < height:
            return int(self.grid[j, i])
        return None

    def matches_geometry(self, frame, width, height, resolution, origin):
        p, q = origin.position, origin.orientation
        return (
            frame == MAP_FRAME
            and self.grid.shape == (height, width)
            and math.isclose(resolution, self.resolution, abs_tol=1e-7)
            and math.dist((p.x, p.y, p.z), (*self.origin, 0.0)) <= 1e-5
            and math.hypot(q.x, q.y, q.z) <= 1e-7
            and math.isclose(abs(q.w), 1.0, abs_tol=1e-7)
        )


def load_preview_scene(alignment_file, snapshot_file):
    alignment_file = Path(alignment_file).resolve()
    grid, config, alignment = read_aligned_grid(alignment_file)
    snapshot_file = Path(snapshot_file)
    snapshot = yaml.safe_load(snapshot_file.read_text())
    if not isinstance(snapshot, dict) or snapshot.get("schema_version") != 1:
        raise ValueError(f"Unsupported planner preview snapshot: {snapshot_file}")
    if snapshot.get("map_image_sha256") != alignment["map_grid"]["image_sha256"]:
        raise ValueError("The planner preview snapshot belongs to a different map image")

    pose = snapshot["pose"]
    if pose["frame_id"] != MAP_FRAME or pose["child_frame_id"] != ROBOT_FRAME:
        raise ValueError(f"The preview pose must be {MAP_FRAME} → {ROBOT_FRAME}")
    position = coordinates(pose["translation"], 3, "position")
    orientation = coordinates(pose["quaternion_xyzw"], 4, "orientation")
    if (abs(position[2]) > 1e-8 or math.hypot(*orientation[:2]) > 1e-8
            or not math.isclose(math.hypot(*orientation), 1.0, abs_tol=1e-8)):
        raise ValueError("The preview pose must be planar with a unit quaternion")

    scene = PreviewScene(
        map_yaml=(alignment_file.parent / alignment["map_grid"]["yaml"]).resolve(),
        grid=grid, resolution=float(config["resolution"]),
        origin=(float(config["origin"][0]), float(config["origin"][1])),
        position=position, orientation=orientation,
        reference_goal=coordinates(snapshot["reference_goal_xy_yaw"], 3, "reference goal"),
    )
    if scene.occupancy(*scene.position[:2]) != 0 or scene.occupancy(*scene.reference_goal[:2]) != 0:
        raise ValueError("The preview pose and reference goal must lie in known free cells")
    return scene
