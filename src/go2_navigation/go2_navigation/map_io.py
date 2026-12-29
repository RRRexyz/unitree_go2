"""Encode and read axis-aligned, three-state navigation maps."""

import hashlib
from pathlib import Path
import tempfile

import numpy as np
import yaml

# Foxy's system NumPy 1.17 exports these from its C extension without stubs.
from numpy import float64, int8, isfinite, uint8  # ty: ignore[missing-module-member]


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def atomic_write(path, data):
    path = Path(path)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as file:
        temporary = Path(file.name)
        file.write(data)
    try:
        temporary.replace(path)
    finally:
        if temporary.exists():
            temporary.unlink()


def write_grid(directory, grid, resolution, origin):
    """Write a grid indexed as grid[j, i] with increasing world Y."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    grid = np.asarray(grid)
    origin = np.asarray(origin, dtype=float)
    if (grid.ndim != 2 or not grid.size or not np.isin(grid, [-1, 0, 100]).all()
            or not isfinite(resolution) or resolution <= 0
            or origin.shape != (3,) or not isfinite(origin).all() or origin[2] != 0):
        raise ValueError('Invalid three-state navigation grid or geometry')
    height, width = grid.shape
    image = np.full(grid.shape, 128, dtype=uint8)
    image[grid == 100] = 0
    image[grid == 0] = 254
    pgm = directory / 'map_nav.pgm'
    atomic_write(pgm, f'P5\n{width} {height}\n255\n'.encode('ascii') + image[::-1].tobytes())
    path = directory / 'map_nav.yaml'
    map_yaml = {'image': pgm.name, 'mode': 'trinary', 'resolution': float(resolution),
                'origin': origin.tolist(), 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}
    atomic_write(path, yaml.safe_dump(map_yaml, sort_keys=False).encode('utf-8'))
    return {'yaml': path.name, 'yaml_sha256': sha256(path), 'image': pgm.name,
            'image_sha256': sha256(pgm), 'resolution': float(resolution),
            'origin': origin.tolist(), 'width': width, 'height': height}


def read_grid(path):
    """Read our P5 PGM using Foxy map_io's trinary occupancy thresholds."""
    path = Path(path)
    with path.open() as file:
        config = yaml.safe_load(file)
    if config['mode'] != 'trinary' or config['negate'] != 0:
        raise ValueError('Expected a trinary, non-negated navigation map')
    resolution = float(config['resolution'])
    origin = np.asarray(config['origin'], dtype=float)
    free, occupied = float(config['free_thresh']), float(config['occupied_thresh'])
    if (not isfinite(resolution) or resolution <= 0 or origin.shape != (3,)
            or not isfinite(origin).all() or origin[2] != 0 or not 0 < free < occupied < 1):
        raise ValueError('Invalid navigation map metadata')
    with (path.parent / config['image']).open('rb') as file:
        if file.readline().strip() != b'P5':
            raise ValueError('Expected a P5 grayscale PGM')
        width, height = map(int, file.readline().split())
        if width <= 0 or height <= 0 or file.readline().strip() != b'255':
            raise ValueError('Invalid PGM dimensions or bit depth')
        pixels = np.frombuffer(file.read(), dtype=uint8)
    if len(pixels) != width * height:
        raise ValueError('PGM pixel count differs from header')
    occupancy = 1.0 - pixels.astype(float64) / 255.0
    result = np.full(len(pixels), -1, dtype=int8)
    result[occupancy > occupied] = 100
    result[occupancy < free] = 0
    return result.reshape(height, width)[::-1].copy(), config


def read_aligned_grid(alignment_file):
    """Validate the generated map version and load its occupancy grid."""
    alignment_file = Path(alignment_file)
    with alignment_file.open() as file:
        alignment = yaml.safe_load(file)
    if (alignment['schema_version'] != 1 or alignment['parent_frame'] != 'map_nav'
            or alignment['child_frame'] != 'map'):
        raise ValueError('Invalid alignment version or frames')
    metadata = alignment['map_grid']
    yaml_file = alignment_file.parent / metadata['yaml']
    image_file = alignment_file.parent / metadata['image']
    for path, expected in [(yaml_file, metadata['yaml_sha256']), (image_file, metadata['image_sha256'])]:
        if sha256(path) != expected:
            raise ValueError(f'Map version mismatch: {path}')
    grid, config = read_grid(yaml_file)
    if ((yaml_file.parent / config['image']).resolve() != image_file.resolve()
            or grid.shape != (metadata['height'], metadata['width'])
            or config['resolution'] != metadata['resolution'] or config['origin'] != metadata['origin']):
        raise ValueError('Map metadata differs from its alignment manifest')
    return grid, config, alignment
