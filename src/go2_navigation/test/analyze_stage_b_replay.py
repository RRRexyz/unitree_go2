#!/usr/bin/env python3
"""Reconstruct actual map/scan overlays and summarize Stage B replay diagnostics."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros.buffer import Buffer

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_stage_b_replay import transform, matrix_error
from go2_navigation.map_io import read_aligned_grid
from go2_navigation.build_map import GridGeometry, confirmed_obstacles


def statistics(values):
    if not len(values):
        return None
    return dict(zip(('min', 'median', 'p95', 'max'), map(float, np.percentile(values, [0, 50, 95, 100]))))


def add_transforms(buffer, edge, poses):
    parent, child = edge.split('->')
    for stamp, (position, quaternion) in sorted(poses.items(), key=lambda item: int(item[0])):
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.header.stamp = Time(nanoseconds=int(stamp)).to_msg()
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = position
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = quaternion
        if int(stamp) == 0:
            buffer.set_transform_static(tf, 'stage_b_capture')
        else:
            buffer.set_transform(tf, 'stage_b_capture')


def inspect_tf(poses):
    buffer = Buffer(cache_time=Duration(seconds=180))
    for edge, values in poses['nav_tf'].items():
        add_transforms(buffer, edge, values)
    comparisons = {}
    for parent, child, edge, reference_edge in [
            ('map_nav', 'base_footprint', 'map_nav->odom_nav', 'odom_nav->base_footprint'),
            ('odom_nav', 'scan_nav', 'odom_nav->base_footprint', 'base_footprint->scan_nav')]:
        errors = []
        stamps = poses['nav_tf'][edge].keys() & poses['nav_tf'][reference_edge].keys()
        for stamp in stamps:
            expected = transform(poses['nav_tf'][edge][stamp]) @ transform(poses['nav_tf'][reference_edge][stamp])
            actual = buffer.lookup_transform(parent, child, Time(nanoseconds=int(stamp))).transform
            p, q = actual.translation, actual.rotation
            value = transform(((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))
            errors.append(matrix_error(value, expected))
        comparisons[parent + '->' + child] = {'comparisons': len(errors),
            'max_error_m_deg': [max(error[i] for error in errors) for i in range(2)]}
    return comparisons


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('output_dir', type=Path)
    cli.add_argument('--alignment', type=Path, default=Path('data/go2/nav_map/alignment.yaml'))
    args = cli.parse_args()
    out = args.output_dir
    poses = json.loads((out / 'replay_poses.json').read_text())
    statuses = json.loads((out / 'adapter_status.json').read_text())
    grid, _, alignment = read_aligned_grid(args.alignment)
    geometry = GridGeometry(np.asarray(alignment['map_grid']['bounds']), alignment['map_grid']['resolution'])
    evidence = np.load(args.alignment.parent / 'map_evidence.npz')
    nav_tf = poses['nav_tf']
    global_stamps = sorted(nav_tf['map_nav->odom_nav'], key=int)
    global_poses = {stamp: transform(nav_tf['map_nav->odom_nav'][stamp]) @ transform(poses['odom_nav'][stamp])
                    for stamp in global_stamps if stamp in poses['odom_nav']}
    trajectory = np.array([pose[:2, 3] for pose in global_poses.values()])
    in_map, ids = geometry.indices(trajectory)
    path_states = Counter(map(int, grid.ravel()[ids]))
    # Foxy Nav2's initial 0.50 m circular footprint is a replay placeholder.
    # These are cell-center distances to occupied or unknown cells.
    clearance = cv2.distanceTransform((grid == 0).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * geometry.resolution
    clear_mask = clearance >= 0.50
    _, labels, component_stats, _ = cv2.connectedComponentsWithStats(clear_mask.astype(np.uint8), connectivity=4)
    path_labels = np.zeros(len(trajectory), dtype=int)
    path_labels[in_map] = labels.ravel()[ids]
    segments, segment = [], []
    for i, component in enumerate(path_labels):
        previous_component = path_labels[i - 1] if i else 0
        if not component or component != previous_component:
            if segment:
                segments.append(segment)
            segment = []
        if component:
            segment.append(i)
    if segment:
        segments.append(segment)
    longest = max(segments, key=len) if segments else []

    samples = []
    distances = cv2.distanceTransform((grid != 100).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    state_counts = Counter()
    endpoint_count = 0
    close_endpoints = 0
    with np.load(out / 'scans.npz') as scan_file:
        for stamp, ranges in zip(scan_file['stamps'], scan_file['ranges']):
            key = str(stamp)
            if key not in global_poses or key not in nav_tf['base_footprint->scan_nav']:
                continue
            scan_pose = global_poses[key] @ transform(nav_tf['base_footprint->scan_nav'][key])
            angles = -math.pi + np.arange(len(ranges)) * (2 * math.pi / len(ranges))
            finite = np.isfinite(ranges)
            local = np.column_stack((ranges[finite] * np.cos(angles[finite]), ranges[finite] * np.sin(angles[finite])))
            points = local @ scan_pose[:2, :2].T + scan_pose[:2, 3]
            valid, cells = geometry.indices(points)
            state_counts.update(map(int, grid.ravel()[cells]))
            endpoint_count += len(cells)
            close = int((distances.ravel()[cells] * geometry.resolution <= 0.30).sum())
            close_endpoints += close
            samples.append((key, points, global_poses[key][:2, 3], close / len(cells) if len(cells) else 0.0))

    cmap = ListedColormap(['#aab0b2', '#f7f7f7', '#242b33'])
    colors = np.where(grid == -1, 0, np.where(grid == 0, 1, 2))
    xmin, ymin, xmax, ymax = geometry.bounds
    extent = [xmin, xmax, ymin, ymax]
    fig, axes = plt.subplots(2, 2, figsize=(13, 10), constrained_layout=True)
    fig.suptitle('Stage B | gravity-aligned occupancy map and time-matched LaserScan', fontsize=15)
    ax = axes[0, 0]
    ax.imshow(colors, origin='lower', extent=extent, cmap=cmap, vmin=0, vmax=2, interpolation='nearest')
    centers = evidence['mapping_centers']
    ax.scatter(centers[:, 0], centers[:, 1], s=2, c='#5685c5', alpha=0.6, label='Mapping control-center samples')
    ax.plot(trajectory[:, 0], trajectory[:, 1], c='#c64d2d', lw=1.6, label='t2 base_footprint')
    selections = [samples[i] for i in np.linspace(0, len(samples) - 1, 3, dtype=int)]
    reference_points = []
    for stamp, points, _, _ in selections:
        valid, cells = geometry.indices(points)
        hits = np.flatnonzero(grid.ravel()[cells] == 100)
        if len(hits):
            index = hits[len(hits) // 2]
            row, column = divmod(int(cells[index]), geometry.width)
            point = points[valid][index]
            center = geometry.bounds[:2] + (np.array([column, row]) + 0.5) * geometry.resolution
            reference_points.append({'stamp_ns': int(stamp), 'endpoint_xy_m': point.tolist(),
                                     'grid_ij': [column, row], 'pgm_col_row': [column, geometry.height - 1 - row],
                                     'occupancy': int(grid[row, column]),
                                     'distance_to_cell_center_m': float(np.linalg.norm(point - center))})
    first_stamp = min(map(int, poses['odom_nav']))
    for i, sample in enumerate(selections, 1):
        ax.scatter(*sample[2], s=65, c='#007f86', edgecolor='white', zorder=3)
        ax.annotate(str(i), sample[2], xytext=(7, 6), textcoords='offset points', weight='bold')
    ax.set(xlim=(xmin, xmax), ylim=(ymin, ymax), xlabel='map_nav x (m)', ylabel='map_nav y (m)',
           title='Generated three-state map and replay path')
    ax.legend(fontsize=8, loc='upper left')
    for i, (ax, (stamp, points, position, close)) in enumerate(zip(axes.flat[1:], selections), 1):
        ax.imshow(colors, origin='lower', extent=extent, cmap=cmap, vmin=0, vmax=2, interpolation='nearest')
        ax.scatter(points[:, 0], points[:, 1], s=12, c='#007f86', alpha=0.85, linewidths=0, label='/scan')
        ax.scatter(*position, marker='*', c='#c64d2d', edgecolor='white', s=130, label='base_footprint')
        ax.set(xlim=(position[0] - 10, position[0] + 10), ylim=(position[1] - 10, position[1] + 10),
               xlabel='map_nav x (m)', ylabel='map_nav y (m)',
               title=f'{i}. t={(int(stamp)-first_stamp)/1e9:.1f} s · scan endpoints')
        if i == 1:
            ax.legend(fontsize=8, loc='upper right')
    fig.savefig(out / 'map_scan_overlay.png', dpi=165)
    plt.close(fig)

    initial_lidar = transform((alignment['generation']['lidar_in_imu_translation'],
                              alignment['generation']['lidar_in_imu_quaternion_xyzw']))
    extrinsic_errors = [matrix_error(transform(pose), initial_lidar) for pose in poses['extrinsic'].values()]
    post_global = [status for status in statuses if int(status.get('global_stamp_ns', 0)) > 0]
    map_settings = alignment['generation']
    hits = evidence['occupied_hits']
    if 'obstacle_observations' in evidence.files:
        occupied_evidence = confirmed_obstacles(hits, evidence['obstacle_observations'],
                                                evidence['obstacle_observation_span_s'], map_settings)
    else:
        occupied_evidence = hits >= map_settings['obstacle_min_points']
    result = {
        'tf2_lookup': inspect_tf(poses),
        'map_path_in_grid': int(in_map.sum()), 'map_path_states': dict(path_states),
        'map_path_clearance_m': statistics(clearance.ravel()[ids]),
        'path_samples_at_least_0_50m_from_nonfree_cell': int((path_labels > 0).sum()),
        'largest_0_50m_clearance_component_m2': float(component_stats[1:, cv2.CC_STAT_AREA].max() * geometry.resolution ** 2),
        'longest_replay_segment_in_clear_component': {
            'samples': len(longest), 'first_xy': trajectory[longest[0]].tolist(),
            'last_xy': trajectory[longest[-1]].tolist()} if longest else None,
        'same_stamp_global_scan_frames': len(samples), 'scan_endpoints_in_grid': endpoint_count,
        'distributed_map_reference_points': reference_points,
        'scan_endpoint_grid_states': dict(state_counts),
        'scan_endpoints_within_0_30m_occupied_cell_fraction': close_endpoints / endpoint_count,
        'map_occupied_evidence_exact': bool(np.array_equal(grid == 100, occupied_evidence)),
        'projection_tilt_deg': statistics([float(s['global_tilt_deg']) for s in post_global]),
        'projection_xy_error_m': statistics([float(s['global_projection_error_m']) for s in post_global]),
        'gravity_drift_deg': statistics([float(s['gravity_drift_deg']) for s in statuses if s['gravity_frozen'] == 'true']),
        'scan_processing_ms': statistics([float(s['scan_processing_ms']) for s in statuses if int(s['scan_stamp_ns']) > 0]),
        'ground_z_odom_m': statistics([float(s['ground_z_odom_m']) for s in statuses if s['ground_valid'] == 'true']),
        'ground_slope_deg': statistics([float(s['ground_slope_deg']) for s in statuses if s['ground_valid'] == 'true']),
        'lidar_extrinsic_change_m_from_nominal': statistics([e[0] for e in extrinsic_errors]),
        'lidar_extrinsic_change_deg_from_nominal': statistics([e[1] for e in extrinsic_errors]),
        'post_global_ready_fraction': sum(s['ready_for_replay'] == 'true' for s in post_global) / len(post_global),
    }
    (out / 'analysis.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
