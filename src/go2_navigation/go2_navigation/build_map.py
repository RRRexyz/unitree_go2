"""Build a conservative occupancy grid from a registered PCD and mapping observations."""

from dataclasses import dataclass
from pathlib import Path
import itertools
import json
import math
import os

# Ubuntu 20.04 provides cv2 as a binary extension without type stubs.
import cv2  # ty: ignore[import-not-found]
import numpy as np

# NumPy 1.17 dynamically exports these types and ufuncs without type stubs.
from numpy import arccos, arctan, ceil, degrees  # ty: ignore[missing-module-member]
from numpy import float32, int8, int32, int64, uint8  # ty: ignore[missing-module-member]
from numpy import floor, isfinite, maximum, minimum  # ty: ignore[missing-module-member]
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
import yaml

from ros2bag_extract.bag_reader import BagReader
from ros2bag_extract.pcd_io import read_pcd_xyz
from ros2bag_extract.point_cloud2 import parse_point_cloud2
from ros2bag_extract.pose_utils import (
    load_odometry,
    nearest_index,
    quat_to_matrix,
    quat_from_matrix,
)
from .map_io import atomic_write, read_aligned_grid, sha256, write_grid


OBSTACLE_OBSERVATION_DEFAULTS = {
    "obstacle_observation_radius_m": 12.0,
    "obstacle_match_xy_m": 0.06,
    "obstacle_match_height_m": 0.10,
    "obstacle_min_observations": 3,
    "obstacle_min_observation_span_s": 0.35,
}


@dataclass
class GridGeometry:
    bounds: np.ndarray
    resolution: float

    def __post_init__(self):
        self.bounds = np.asarray(self.bounds, dtype=float)
        if (
            self.bounds.shape != (4,)
            or not isfinite(self.bounds).all()
            or not isfinite(self.resolution)
            or self.resolution <= 0
            or np.any(self.bounds[2:] <= self.bounds[:2])
        ):
            raise ValueError("Invalid map region or resolution")
        size = (self.bounds[2:] - self.bounds[:2]) / self.resolution
        if not np.allclose(size, np.round(size), atol=1e-8, rtol=0):
            raise ValueError("Map bounds must span an integer number of cells")
        self.width, self.height = map(int, np.round(size))
        if self.width * self.height > 25000000:
            raise ValueError("The requested grid exceeds 25 million cells")

    def indices(self, xy):
        """Return (valid mask, flat indices), with increasing Y from the map origin."""
        xy = np.asarray(xy)
        valid = (
            isfinite(xy).all(axis=1)
            & (xy >= self.bounds[:2]).all(axis=1)
            & (xy < self.bounds[2:]).all(axis=1)
        )
        cells = floor((xy[valid] - self.bounds[:2]) / self.resolution).astype(int64)
        # Guard against floating point rounding at an upper boundary.
        cells = minimum(cells, [self.width - 1, self.height - 1])
        return valid, cells[:, 1] * self.width + cells[:, 0]


def observation_bounds(positions, reach, cell_size):
    """Enclose the usable reach of every registered scan on a coarse-grid boundary."""
    xy = positions[:, :2]
    lower = [
        math.floor((value - reach) / cell_size) * cell_size for value in xy.min(axis=0)
    ]
    # The upper grid limit is exclusive, including when the reach lands on a cell edge.
    upper = [
        (math.floor((value + reach) / cell_size) + 1) * cell_size
        for value in xy.max(axis=0)
    ]
    return lower + upper


def horizontal_rotation(up, reference):
    up = np.asarray(up, dtype=float)
    reference = np.asarray(reference, dtype=float)
    if (
        up.shape != (3,)
        or reference.shape != (3,)
        or not isfinite(up).all()
        or not isfinite(reference).all()
        or abs(np.linalg.norm(up) - 1.0) > 1e-6
    ):
        raise ValueError("Invalid mapped ground up vector")
    x = reference - reference.dot(up) * up
    if np.linalg.norm(x) < 1e-6:
        raise ValueError("Horizontal X reference is parallel to gravity")
    x /= np.linalg.norm(x)
    return np.vstack((x, np.cross(up, x), up))


def verify_trajectory(poses, odometry_bag, config):
    stamps, positions, orientations = load_odometry(odometry_bag, "/Odometry")
    nominal_t = np.asarray(config["lidar_in_imu_translation"])
    nominal_r = quat_to_matrix(config["lidar_in_imu_quaternion_xyzw"])
    position_errors, rotation_errors, time_errors = [], [], []
    for row in poses:
        stamp = int(round(row[0] * 1e9))
        index = nearest_index(stamps, stamp)
        rotation = quat_to_matrix(orientations[index])
        time_errors.append(abs(int(stamps[index]) - stamp) / 1e6)
        position_errors.append(
            np.linalg.norm(positions[index] + rotation @ nominal_t - row[1:4])
        )
        measured_r = quat_to_matrix(row[4:8])
        cosine = (np.trace(measured_r.T @ rotation @ nominal_r) - 1.0) / 2.0
        rotation_errors.append(degrees(arccos(np.clip(cosine, -1.0, 1.0))))
    result = {
        "poses": len(poses),
        "max_stamp_difference_ms": float(max(time_errors)),
        "max_translation_error_m": float(max(position_errors)),
        "max_rotation_error_deg": float(max(rotation_errors)),
    }
    if (
        result["max_stamp_difference_ms"] > 31.0
        or result["max_translation_error_m"] > 0.001
        or result["max_rotation_error_deg"] > 0.01
    ):
        raise ValueError(
            f"Extracted trajectory does not match the mapping odometry: {result}"
        )
    return result


def verify_observations(mapping_bag, files, poses, selected, up):
    """Check sampled extracted scans against their original recording and initialization gravity."""
    with BagReader(mapping_bag) as bag:
        imu_samples = [
            deserialize_message(blob, Imu)
            for _, blob in itertools.islice(bag.iter_messages("/livox/imu"), 200)
        ]
        acceleration = np.array(
            [
                [
                    m.linear_acceleration.x,
                    m.linear_acceleration.y,
                    m.linear_acceleration.z,
                ]
                for m in imu_samples
            ]
        )
        measured_up = acceleration.mean(axis=0)
        measured_up /= np.linalg.norm(measured_up)
        angle = float(degrees(arccos(np.clip(measured_up.dot(up), -1.0, 1.0))))
        if not isfinite(angle) or angle > 0.5:
            raise ValueError(
                "Configured map gravity differs from the original mapping IMU samples"
            )
        records = list(bag.iter_index("/livox/lidar"))
        storage_stamps = np.array([stamp for _, stamp in records])
        for index in selected:
            stamp = int(round(poses[index, 0] * 1e9))
            start = int(np.searchsorted(storage_stamps, stamp))
            match = None
            for candidate in range(max(0, start - 3), min(len(records), start + 5)):
                cloud = parse_point_cloud2(bag.fetch(records[candidate][0]))
                if abs(cloud.stamp_ns - stamp) <= 1000:
                    match = cloud
                    break
            if match is None:
                raise ValueError(
                    f"Observation {index} does not have a matching recorded LiDAR frame"
                )
            # Extracted files may have additional range filtering. Their XYZ points
            # must originate from the exact recorded frame.
            extracted = read_pcd_xyz(files[index])
            recorded = np.ascontiguousarray(match.xyz, dtype="<f4").view("V12").ravel()
            sample = (
                np.ascontiguousarray(
                    extracted[:: max(1, len(extracted) // 300)], dtype="<f4"
                )
                .view("V12")
                .ravel()
            )
            if not np.isin(sample, recorded).all():
                raise ValueError(
                    f"Extracted observation {index} differs from the original LiDAR frame"
                )
    return {
        "imu_samples": len(imu_samples),
        "gravity_angle_difference_deg": angle,
        "verified_original_lidar_frames": len(selected),
    }


def verify_registration(map_xyz, files, poses, selected):
    """Sample the original-map nearest-neighbor overlap before using observations as evidence."""
    cv2.setNumThreads(1)
    index = cv2.flann_Index(
        np.ascontiguousarray(map_xyz, dtype=float32), {"algorithm": 1, "trees": 1}
    )
    fractions, samples = [], []
    for i in selected:
        points = read_pcd_xyz(files[i])
        ranges = np.linalg.norm(points, axis=1)
        valid = isfinite(points).all(axis=1) & (ranges > 0.5) & (ranges < 30.0)
        points = points[valid][:: max(1, int(valid.sum()) // 1200)]
        world = points @ quat_to_matrix(poses[i, 4:8]).T + poses[i, 1:4]
        _, squared = index.knnSearch(
            np.ascontiguousarray(world, dtype=float32), 1, params={"checks": -1}
        )
        fraction = float((squared.ravel() <= 0.3**2).mean())
        fractions.append(fraction)
        samples.append(
            {"index": int(i), "points": len(points), "within_0_30m_fraction": fraction}
        )
    del index
    if min(fractions) < 0.65 or np.median(fractions) < 0.85:
        raise ValueError(
            "Mapping observations do not sufficiently overlap the original PCD"
        )
    return {
        "frames": len(samples),
        "minimum_fraction": min(fractions),
        "median_fraction": float(np.median(fractions)),
        "samples": samples,
    }


def fit_local_ground(relative_points, config):
    """Fit a near-horizontal, well-supported surface near a mapping LiDAR pose."""
    radial = np.linalg.norm(relative_points[:, :2], axis=1)
    expected = -config["lidar_height_m"]
    half_height = config["ground_search_half_height_m"]
    nearby = relative_points[
        (radial >= config["ground_fit_min_radius_m"])
        & (radial <= config["ground_fit_max_radius_m"])
        & (np.abs(relative_points[:, 2] - expected) <= half_height)
    ]
    if len(nearby) < config["ground_fit_min_points"]:
        return None
    edges = np.linspace(
        expected - half_height,
        expected + half_height,
        max(4, int(ceil(2 * half_height / 0.035)) + 1),
    )
    histogram, _ = np.histogram(nearby[:, 2], bins=edges)
    peak = int(np.argmax(np.convolve(histogram, np.ones(3), mode="same")))
    level = 0.5 * (edges[peak] + edges[peak + 1])
    inliers = nearby[np.abs(nearby[:, 2] - level) <= config["ground_fit_inlier_m"]]
    if len(inliers) < config["ground_fit_min_points"]:
        return None
    design = np.column_stack((inliers[:, :2], np.ones(len(inliers))))
    plane, _, rank, _ = np.linalg.lstsq(design, inliers[:, 2], rcond=None)
    slope = degrees(arctan(np.linalg.norm(plane[:2])))
    if (
        rank != 3
        or slope > config["ground_fit_max_slope_deg"]
        or abs(plane[2] - expected) > half_height
    ):
        return None
    return plane


def registered_scan(path, lidar_rotation):
    """Rotate finite returns into map_nav axes while retaining the LiDAR origin."""
    points = read_pcd_xyz(path)
    return points[isfinite(points).all(axis=1)] @ lidar_rotation.T


def ground_evidence(
    files, positions, lidar_rotations, geometry, ratio, selected, config
):
    width, height = geometry.width, geometry.height
    coarse_width, coarse_height = (
        int(ceil(width / ratio)),
        int(ceil(height / ratio)),
    )
    fine_observations = np.zeros(width * height, dtype=int32)
    coarse_ids, coarse_heights, centers = [], [], []
    lidar_r = quat_to_matrix(config["lidar_in_imu_quaternion_xyzw"])
    lidar_body_t = lidar_r.T @ (
        np.asarray(config["body_in_imu_translation"])
        - np.asarray(config["lidar_in_imu_translation"])
    )
    ground_planes = {}
    for i in selected:
        lidar_rotation = lidar_rotations[i]
        relative = registered_scan(files[i], lidar_rotation)
        plane = fit_local_ground(relative, config)
        if plane is None:
            continue
        ground_planes[i] = plane
        center = positions[i] + lidar_rotation @ lidar_body_t
        centers.append(center)
        radial = np.linalg.norm(relative[:, :2], axis=1)
        predicted = relative[:, :2] @ plane[:2] + plane[2]
        ground = (
            relative[
                (radial >= config["ground_fit_min_radius_m"])
                & (radial <= config["ground_observation_radius_m"])
                & (
                    np.abs(relative[:, 2] - predicted)
                    <= config["ground_return_tolerance_m"]
                )
            ]
            + positions[i]
        )
        valid, ids = geometry.indices(ground[:, :2])
        if not len(ids):
            continue
        fine_observations[np.unique(ids)] += 1
        coarse = (ids // width // ratio) * coarse_width + (ids % width // ratio)
        unique, inverse = np.unique(coarse, return_inverse=True)
        averages = np.bincount(inverse, weights=ground[valid, 2]) / np.bincount(inverse)
        coarse_ids.append(unique)
        coarse_heights.append(averages)
    if not coarse_ids:
        raise ValueError("No usable ground observations in the selected map region")

    ids = np.concatenate(coarse_ids)
    heights = np.concatenate(coarse_heights)
    order = np.lexsort((heights, ids))
    ids, heights = ids[order], heights[order]
    boundaries = np.r_[0, np.flatnonzero(np.diff(ids)) + 1, len(ids)]
    shape = (coarse_height, coarse_width)
    ground = np.full(coarse_width * coarse_height, np.nan)
    spread = np.full_like(ground, np.nan)
    support = np.zeros(len(ground), dtype=int32)
    for start, end in zip(boundaries[:-1], boundaries[1:]):
        cell = ids[start]
        values = heights[start:end]
        support[cell] = len(values)
        low, middle, high = np.percentile(values, [10, 50, 90])
        ground[cell] = middle
        spread[cell] = high - low
    ground, spread, support = (
        ground.reshape(shape),
        spread.reshape(shape),
        support.reshape(shape),
    )
    known = (support >= config["ground_min_observations"]) & isfinite(spread)
    known[known] &= spread[known] <= config["ground_max_height_spread_m"]
    consistent = known.copy()
    # Keep uncertain elevation transitions out of the free-space evidence.
    for a, b in [(np.s_[:, :-1], np.s_[:, 1:]), (np.s_[:-1, :], np.s_[1:, :])]:
        both_known = known[a] & known[b]
        jump = both_known.copy()
        jump[both_known] = (
            np.abs(ground[a][both_known] - ground[b][both_known])
            > config["ground_max_neighbor_step_m"]
        )
        consistent[a] &= ~jump
        consistent[b] &= ~jump
    if not consistent.any():
        raise ValueError("No consistent surveyed ground cells")
    return (
        ground,
        consistent,
        fine_observations.reshape(height, width),
        np.asarray(centers),
        ground_planes,
    )


def obstacle_returns(files, poses, positions, lidar_rotations, ground_planes, config):
    """Yield nearby returns above each scan's own ground plane in map_nav."""
    min_radius = config["ground_fit_min_radius_m"]
    max_radius = config["obstacle_observation_radius_m"]
    ground_tolerance = config["ground_return_tolerance_m"]
    min_height = max(
        ground_tolerance, config["obstacle_min_height_m"] - ground_tolerance
    )
    max_height = config["obstacle_max_height_m"] + config["obstacle_match_height_m"]
    for i, plane in ground_planes.items():
        relative = registered_scan(files[i], lidar_rotations[i])
        radius_squared = (relative[:, :2] ** 2).sum(axis=1)
        height = relative[:, 2] - (relative[:, :2] @ plane[:2] + plane[2])
        keep = (
            (radius_squared >= min_radius**2)
            & (radius_squared <= max_radius**2)
            & (height >= min_height)
            & (height <= max_height)
        )
        yield poses[i, 0] - poses[0, 0], relative[keep] + positions[i]


def obstacle_frame_evidence(frames, geometry, minimum_z, maximum_z, config):
    """Count distinct chronological frames per height-matched candidate cell."""
    width, height = geometry.width, geometry.height
    xy_tolerance = config["obstacle_match_xy_m"]
    z_tolerance = config["obstacle_match_height_m"]
    neighbor_cells = math.ceil(xy_tolerance / geometry.resolution)
    steps = range(-neighbor_cells, neighbor_cells + 1)
    offsets = np.asarray(list(itertools.product(steps, repeat=2)))
    counts = np.zeros(width * height, dtype="int32")
    first_stamps = np.zeros(width * height)
    spans = np.zeros(width * height)
    for stamp, returns in frames:
        if not len(returns):
            continue
        xy = (returns[:, :2] - geometry.bounds[:2]) / geometry.resolution
        neighbors = floor(xy).astype(int)[:, None, :] + offsets
        columns, rows = neighbors[:, :, 0], neighbors[:, :, 1]
        in_grid = (columns >= 0) & (columns < width) & (rows >= 0) & (rows < height)
        point, offset = np.nonzero(in_grid)
        cells = rows[point, offset] * width + columns[point, offset]
        z = returns[point, 2]
        height_match = (z >= minimum_z[cells] - z_tolerance) & (
            z <= maximum_z[cells] + z_tolerance
        )
        # Distance to the cell square permits small lateral registration error at an edge.
        within_cell = xy[point] - neighbors[point, offset]
        outside = within_cell - np.clip(within_cell, 0, 1)
        distance_squared = (outside**2).sum(axis=1) * geometry.resolution**2
        cells = np.unique(cells[height_match & (distance_squared <= xy_tolerance**2)])
        new_cells = cells[counts[cells] == 0]
        first_stamps[new_cells] = stamp
        spans[cells] = stamp - first_stamps[cells]
        counts[cells] += 1
    return counts.reshape(height, width), spans.reshape(height, width)


def confirmed_obstacles(occupied_hits, observations, spans, config):
    return (
        (occupied_hits >= config["obstacle_min_points"])
        & (observations >= config["obstacle_min_observations"])
        & (spans >= config["obstacle_min_observation_span_s"])
    )


def rasterize(
    map_points,
    geometry,
    ratio,
    ground,
    consistent,
    ground_observations,
    centers,
    frames,
    config,
):
    width, height = geometry.width, geometry.height
    # Ground extrapolation is used only to mark obstacle candidates. Free cells
    # require support in a consistent ground cell and actual observation evidence.
    distance, labels = cv2.distanceTransformWithLabels(
        (~consistent).astype(uint8),
        cv2.DIST_L2,
        cv2.DIST_MASK_5,
        labelType=cv2.DIST_LABEL_PIXEL,
    )
    lookup = np.zeros(int(labels.max()) + 1, dtype=float)
    lookup[labels[consistent]] = ground[consistent]
    reference = lookup[labels]
    reference[
        distance * geometry.resolution * ratio
        > config["obstacle_ground_extrapolation_m"]
    ] = np.nan
    fine_ground = consistent[
        np.arange(height)[:, None] // ratio, np.arange(width)[None, :] // ratio
    ]

    mask, ids = geometry.indices(map_points[:, :2])
    z = map_points[mask, 2]
    z_ground = reference[ids // width // ratio, ids % width // ratio]
    point_height = z - z_ground
    valid_height = isfinite(point_height)
    obstacle = valid_height.copy()
    obstacle[valid_height] = (
        point_height[valid_height] >= config["obstacle_min_height_m"]
    ) & (point_height[valid_height] <= config["obstacle_max_height_m"])
    occupied_hits = np.bincount(ids[obstacle], minlength=width * height).reshape(
        height, width
    )
    candidates = occupied_hits >= config["obstacle_min_points"]
    candidate_points = obstacle & candidates.ravel()[ids]
    minimum_z = np.full(width * height, np.inf)
    maximum_z = np.full(width * height, -np.inf)
    minimum.at(minimum_z, ids[candidate_points], z[candidate_points])
    maximum.at(maximum_z, ids[candidate_points], z[candidate_points])
    obstacle_observations, obstacle_spans = obstacle_frame_evidence(
        frames, geometry, minimum_z, maximum_z, config
    )
    occupied = confirmed_obstacles(
        occupied_hits, obstacle_observations, obstacle_spans, config
    )
    floor_points = valid_height.copy()
    floor_points[valid_height] = (
        np.abs(point_height[valid_height]) <= config["map_ground_tolerance_m"]
    )
    pcd_floor = (
        np.bincount(ids[floor_points], minlength=width * height).reshape(height, width)
        > 0
    )
    nearby_pcd_floor = (
        cv2.dilate(pcd_floor.astype(uint8), np.ones((3, 3), uint8)) > 0
    )

    trajectory = np.zeros((height, width), dtype=uint8)
    _, path_ids = geometry.indices(centers[:, :2])
    radius = max(
        0, int(ceil(config["trajectory_free_radius_m"] / geometry.resolution))
    )
    for point in path_ids:
        cv2.circle(trajectory, (int(point % width), int(point // width)), radius, 1, -1)
    observed_floor = ground_observations >= config["free_min_observations"]
    free = fine_ground & nearby_pcd_floor & (observed_floor | (trajectory > 0))
    # A rejected obstacle candidate requires direct floor observations before it can be free.
    free &= ~(candidates & ~occupied) | observed_floor
    grid = np.full((height, width), -1, dtype=int8)
    grid[free] = 0
    grid[occupied] = 100
    return grid, occupied_hits, path_ids, obstacle_observations, obstacle_spans


def build_map(
    map_pcd, btc_db, mapping_bag, odometry_bag, observations, config_path, output
):
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    with Path(config_path).open() as file:
        config = {**OBSTACLE_OBSERVATION_DEFAULTS, **yaml.safe_load(file)}
    resolution = float(config["resolution"])
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("Map resolution must be finite and positive")
    ratio_value = config["ground_cell_size"] / resolution
    if not math.isfinite(ratio_value):
        raise ValueError("Ground cell size must be finite")
    ratio = int(round(ratio_value))
    if ratio < 1 or abs(ratio - ratio_value) > 1e-8:
        raise ValueError(
            "Ground cell size must be an integer multiple of the map resolution"
        )
    for name in (
        "obstacle_observation_radius_m",
        "obstacle_match_xy_m",
        "obstacle_match_height_m",
        "obstacle_min_observation_span_s",
    ):
        value = config[name]
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"{name} must be finite and nonnegative")
    if config["obstacle_observation_radius_m"] <= config["ground_fit_min_radius_m"]:
        raise ValueError(
            "Obstacle observation radius must exceed the near-field exclusion"
        )
    min_frames = config["obstacle_min_observations"]
    if not isinstance(min_frames, int) or min_frames < 2:
        raise ValueError(
            "Obstacle confirmation must require at least two distinct observation frames"
        )
    up = np.asarray(config["up_map"])
    rotation = horizontal_rotation(up, config["x_reference_map"])
    origin_map = np.asarray(config["origin_map"])
    if origin_map.shape != (3,) or not isfinite(origin_map).all():
        raise ValueError("Invalid map ground origin")
    translation = -rotation @ origin_map

    observations = Path(observations)
    pose_file = observations / "pose.txt"
    files = sorted((observations / "velodyne").glob("*.pcd"))
    poses = np.loadtxt(pose_file, ndmin=2)
    if (
        poses.shape != (len(files), 8)
        or not len(files)
        or not isfinite(poses).all()
        or np.any(np.diff(poses[:, 0]) <= 0)
        or not np.allclose(np.linalg.norm(poses[:, 4:8], axis=1), 1.0, atol=1e-6)
    ):
        raise ValueError("Invalid extracted observation list or pose.txt")
    if any(path.name != f"{i:06d}.pcd" for i, path in enumerate(files)):
        raise ValueError(
            "Observation filenames must correspond to the pose.txt row index"
        )
    positions = poses[:, 1:4] @ rotation.T + translation
    margin = max(
        config["ground_observation_radius_m"],
        config["obstacle_observation_radius_m"] + config["obstacle_match_xy_m"],
    )
    bounds = config.get("bounds")
    if bounds is None:
        bounds = observation_bounds(positions, margin, config["ground_cell_size"])
    geometry = GridGeometry(bounds, resolution)
    selected = np.flatnonzero(
        np.all(
            (positions[:, :2] >= geometry.bounds[:2] - margin)
            & (positions[:, :2] <= geometry.bounds[2:] + margin),
            axis=1,
        )
    )
    if len(selected) < 3:
        raise ValueError("Map region has too few registered observation poses")
    sample = selected[
        np.linspace(0, len(selected) - 1, min(20, len(selected)), dtype=int)
    ]
    raw_check = sample[np.linspace(0, len(sample) - 1, min(5, len(sample)), dtype=int)]

    print("Checking mapping odometry and original recording...", flush=True)
    trajectory_check = verify_trajectory(poses, odometry_bag, config)
    observation_check = verify_observations(mapping_bag, files, poses, raw_check, up)
    map_xyz = read_pcd_xyz(map_pcd)
    map_xyz = map_xyz[isfinite(map_xyz).all(axis=1)]
    if not len(map_xyz):
        raise ValueError("Prior map has no finite XYZ points")
    print("Checking sampled observation-to-map registration...", flush=True)
    registration = verify_registration(map_xyz, files, poses, sample)
    aligned = map_xyz @ rotation.T + translation
    lidar_rotations = rotation @ np.asarray(
        [quat_to_matrix(pose[4:8]) for pose in poses]
    )
    print(
        f"Estimating ground from {len(selected)} mapping observation frames...",
        flush=True,
    )
    ground, consistent, observations_grid, centers, ground_planes = ground_evidence(
        files, positions, lidar_rotations, geometry, ratio, selected, config
    )
    print(
        f"Confirming obstacle candidates from {len(ground_planes)} ground-referenced frames...",
        flush=True,
    )
    frames = obstacle_returns(
        files, poses, positions, lidar_rotations, ground_planes, config
    )
    grid, occupied_hits, path_ids, observation_counts, observation_spans = rasterize(
        aligned,
        geometry,
        ratio,
        ground,
        consistent,
        observations_grid,
        centers,
        frames,
        config,
    )
    counts = {str(value): int((grid == value).sum()) for value in (-1, 0, 100)}
    if any(count == 0 for count in counts.values()):
        raise ValueError(f"Expected an occupied/free/unknown map, got {counts}")

    grid_info = write_grid(
        output, grid, geometry.resolution, [*geometry.bounds[:2], 0.0]
    )
    grid_info["bounds"] = geometry.bounds.tolist()
    grid_info["counts"] = counts

    def source(path):
        path = Path(path).resolve()
        return {"path": os.path.relpath(path, output), "sha256": sha256(path)}

    map_source = source(map_pcd)
    map_source["points"] = len(map_xyz)
    manifest = {
        "schema_version": 1,
        "parent_frame": "map_nav",
        "child_frame": "map",
        "T_map_nav_map": {
            "translation": translation.tolist(),
            "quaternion_xyzw": quat_from_matrix(rotation).tolist(),
        },
        "gravity_alignment": {
            "up_map": up.tolist(),
            "x_reference_map": config["x_reference_map"],
            "origin_map": origin_map.tolist(),
            "method": "mapping IMU initial gravity and measured start ground",
        },
        "calibration_use": "replay",
        "body_calibration_verified": False,
        "source": {
            "map_pcd": map_source,
            "btc_db": source(btc_db),
            "mapping_bag": source(mapping_bag),
            "mapping_odometry": source(odometry_bag),
            "trajectory": source(pose_file),
            "map_build_config": source(config_path),
        },
        "map_grid": grid_info,
        "verification": {
            "mapping_trajectory": trajectory_check,
            "original_observations": observation_check,
            "prior_map_overlap": registration,
            "selected_observations": len(selected),
            "valid_local_ground_fits": len(ground_planes),
            "consistent_ground_cells": int(consistent.sum()),
            "obstacle_candidate_cells": int(
                (occupied_hits >= config["obstacle_min_points"]).sum()
            ),
            "obstacle_confirmed_cells": counts["100"],
            "bounds_from_observation_poses": config.get("bounds") is None,
            "mapping_centers_in_grid": len(path_ids),
            "mapping_centers_states": {
                str(v): int((grid.ravel()[path_ids] == v).sum()) for v in (-1, 0, 100)
            },
        },
        "generation": config,
    }
    alignment = output / "alignment.yaml"
    atomic_write(alignment, yaml.safe_dump(manifest, sort_keys=False).encode("utf-8"))
    decoded, _, _ = read_aligned_grid(alignment)
    if not np.array_equal(decoded, grid):
        raise RuntimeError("PGM readback differs from the generated occupancy grid")
    np.savez_compressed(
        output / "map_evidence.npz",
        mapping_centers=centers,
        ground_z=ground,
        ground_consistent=consistent,
        ground_observations=observations_grid,
        occupied_hits=occupied_hits,
        obstacle_observations=observation_counts,
        obstacle_observation_span_s=observation_spans,
    )
    print(
        json.dumps(
            {"map": grid_info, "verification": manifest["verification"]}, indent=2
        ),
        flush=True,
    )
    return manifest
