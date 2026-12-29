import numpy as np
import pytest
import yaml

from go2_navigation.build_map import GridGeometry, horizontal_rotation, observation_bounds, rasterize
from go2_navigation.map_io import read_aligned_grid, read_grid, write_grid
from ros2bag_extract.pcd_io import read_pcd_xyz, write_pcd


def test_trinary_round_trip_and_world_grid_index(tmp_path):
    grid = np.array([[100, -1, 0], [0, 100, -1]], dtype=np.int8)
    info = write_grid(tmp_path, grid, 0.1, [-2.0, 3.0, 0.0])
    assert (tmp_path / 'map_nav.pgm').read_bytes().endswith(bytes([254, 0, 128, 0, 128, 254]))
    decoded, config = read_grid(tmp_path / 'map_nav.yaml')
    assert np.array_equal(decoded, grid)
    assert config['origin'] == [-2.0, 3.0, 0.0]
    geometry = GridGeometry(np.array([-2.0, 3.0, -1.7, 3.2]), 0.1)
    mask, indices = geometry.indices([[-1.95, 3.05], [-1.75, 3.15], [-1.7, 3.1], [-2.01, 3.0]])
    assert mask.tolist() == [True, True, False, False]
    assert indices.tolist() == [0, 5]
    manifest = {'schema_version': 1, 'parent_frame': 'map_nav', 'child_frame': 'map', 'map_grid': info}
    alignment = tmp_path / 'alignment.yaml'
    alignment.write_text(yaml.safe_dump(manifest))
    assert np.array_equal(read_aligned_grid(alignment)[0], grid)
    with (tmp_path / 'map_nav.pgm').open('ab') as file:
        file.write(b'X')
    with pytest.raises(ValueError, match='version mismatch'):
        read_aligned_grid(alignment)


def test_gravity_alignment_and_binary_pcd(tmp_path):
    up = np.array([-0.38, -0.02, 0.92])
    up /= np.linalg.norm(up)
    rotation = horizontal_rotation(up, [1.0, 0.0, 0.0])
    assert np.allclose(rotation @ up, [0.0, 0.0, 1.0], atol=1e-12)
    assert np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-12)
    path = tmp_path / 'test.pcd'
    points = np.array([[1.0, -2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    write_pcd(path, points)
    assert np.array_equal(read_pcd_xyz(path), points)
    layout = np.dtype([('intensity', '<f4'), ('z', '<f4'), ('x', '<f4'), ('y', '<f4'), ('normal', '<f4', (3,))])
    records = np.zeros(2, dtype=layout)
    records['x'], records['y'], records['z'] = points.T
    path.write_bytes(b'FIELDS intensity z x y normal\nSIZE 4 4 4 4 4\nTYPE F F F F F\n'
                     b'COUNT 1 1 1 1 3\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n' + records.tobytes())
    assert np.array_equal(read_pcd_xyz(path), points)


def test_observation_bounds_cover_the_full_mapping_route():
    positions = np.array([[4.2, -3.1, 0.5], [-12.3, 8.6, 0.5], [1.0, 2.0, 0.5]])
    bounds = observation_bounds(positions, reach=2.1, cell_size=0.5)
    assert bounds == [-14.5, -5.5, 6.5, 11.0]
    assert observation_bounds(np.zeros((1, 3)), reach=0.5, cell_size=0.5) == [-0.5, -0.5, 1.0, 1.0]


def test_occupancy_requires_repeat_observations_in_space_and_time():
    geometry = GridGeometry([0, 0, 1, 1], 0.1)
    config = {
        'obstacle_ground_extrapolation_m': 0.5, 'obstacle_min_height_m': 0.18,
        'obstacle_max_height_m': 0.8, 'obstacle_min_points': 1,
        'obstacle_match_xy_m': 0.06, 'obstacle_match_height_m': 0.10,
        'obstacle_min_observations': 3, 'obstacle_min_observation_span_s': 0.35,
        'map_ground_tolerance_m': 0.18, 'free_min_observations': 2, 'trajectory_free_radius_m': 0.18,
    }
    # All candidates include one static PCD hit and nearby floor geometry.
    stable = [0.25, 0.25, 0.4]
    single_free = [0.45, 0.25, 0.4]
    single_unknown = [0.75, 0.25, 0.4]
    different_height = [0.25, 0.75, 0.4]
    short_span = [0.55, 0.75, 0.4]
    candidates = np.asarray([stable, single_free, single_unknown, different_height, short_span])
    floors = candidates.copy()
    floors[:, 2] = 0.0
    different_height_return = [0.25, 0.75, 0.7]
    across_cell_edge = [0.32, 0.25, 0.41]
    frames = [
        (0.0, np.array([stable, single_free, single_free, single_free, single_unknown,
                        different_height_return, short_span])),
        (0.1, np.array([across_cell_edge, different_height_return, short_span])),
        (0.2, np.array([short_span])),
        (0.4, np.array([stable, different_height_return])),
    ]
    ground_observations = np.zeros((10, 10), dtype=int)
    ground_observations[2, 2] = ground_observations[2, 4] = 2
    grid, hits, _, counts, spans = rasterize(
        np.vstack((candidates, floors)), geometry, 5, np.zeros((2, 2)), np.ones((2, 2), dtype=bool),
        ground_observations, np.asarray([single_unknown]), frames, config)
    rows, cols = (2, 2, 2, 7, 7), (2, 4, 7, 2, 5)
    assert hits[rows, cols].tolist() == [1, 1, 1, 1, 1]
    assert counts[rows, cols].tolist() == [3, 1, 1, 0, 3]
    assert spans[rows, cols].tolist() == pytest.approx([0.4, 0, 0, 0, 0.2])
    assert grid[rows, cols].tolist() == [100, 0, -1, -1, -1]
