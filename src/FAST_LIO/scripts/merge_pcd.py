#!/usr/bin/env python3
"""Merge binary FAST-LIO PCD chunks with optional voxel downsampling."""

import argparse
import math
import os
import re
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence, Tuple


COPY_BYTES = 8 * 1024 * 1024
CHUNK_NAME = re.compile(r"scans_(\d+)\.pcd")
DEFAULT_OUTPUT_NAME = "merged_map.pcd"
XYZ_TYPE_SIZES = {b"F": (4, 8), b"I": (1, 2, 4, 8), b"U": (1, 2, 4, 8)}


@dataclass(frozen=True)
class Chunk:
    path: Path
    header: Tuple[bytes, ...]
    layout: tuple
    points: int
    offset: int
    payload_bytes: int


def find_chunks(directory, include_tail):
    numbered = {}
    for path in directory.iterdir():
        match = CHUNK_NAME.fullmatch(path.name)
        if match and path.is_file():
            number = int(match[1])
            if number in numbered:
                raise ValueError(f"duplicate chunk number {number}: {path}")
            numbered[number] = path

    numbers = sorted(numbered)
    for expected, actual in enumerate(numbers, start=1):
        if expected != actual:
            raise ValueError(
                f"expected scans_{expected}.pcd before {numbered[actual].name}"
            )
    paths = [numbered[number] for number in numbers]
    if include_tail:
        paths.append(directory / "scans.pcd")
    if not paths:
        raise ValueError(f"no FAST-LIO chunks found in {directory}")
    return paths


def read_chunk(path):
    header = []
    fields = {}
    with path.open("rb") as source:
        for line in source:
            header.append(line)
            tokens = line.split()
            if not tokens or tokens[0].startswith(b"#"):
                continue
            key, *values = tokens
            fields[key] = values
            if key == b"DATA":
                break

        if fields.get(b"DATA") != [b"binary"]:
            raise ValueError(f"{path}: expected DATA binary")

        try:
            names = fields[b"FIELDS"]
            sizes = list(map(int, fields[b"SIZE"]))
            types = fields[b"TYPE"]
            counts = list(map(int, fields.get(b"COUNT", [1] * len(names))))
            (width,) = map(int, fields[b"WIDTH"])
            (height,) = map(int, fields[b"HEIGHT"])
            (points,) = map(int, fields[b"POINTS"])
        except (KeyError, ValueError) as error:
            raise ValueError(f"{path}: invalid PCD header") from error

        if not names or len({len(names), len(sizes), len(types), len(counts)}) != 1:
            raise ValueError(f"{path}: inconsistent point layout")
        if (
            min(sizes + counts) < 1
            or width < 0
            or height < 1
            or points != width * height
        ):
            raise ValueError(f"{path}: invalid point sizes or dimensions")

        layout = tuple(zip(names, sizes, types, counts))
        offset = source.tell()
        point_bytes = sum(size * count for size, count in zip(sizes, counts))
        payload_bytes = points * point_bytes
        if os.fstat(source.fileno()).st_size != offset + payload_bytes:
            raise ValueError(f"{path}: payload length does not match POINTS")

    return Chunk(path, tuple(header), layout, points, offset, payload_bytes)


def read_payload(chunk, block_bytes=COPY_BYTES):
    with chunk.path.open("rb") as source:
        source.seek(chunk.offset)
        remaining = chunk.payload_bytes
        while remaining:
            size = min(block_bytes, remaining)
            data = source.read(size)
            if len(data) != size:
                raise ValueError(f"{chunk.path}: payload changed during the merge")
            yield data
            remaining -= size
        if source.read(1):
            raise ValueError(f"{chunk.path}: payload changed during the merge")


def xyz_layout(chunk):
    coordinates = {}
    offset = 0
    for name, size, kind, count in chunk.layout:
        if name in (b"x", b"y", b"z"):
            axis = name.decode("ascii")
            if (
                axis in coordinates
                or count != 1
                or size not in XYZ_TYPE_SIZES.get(kind, ())
            ):
                raise ValueError(
                    f"{chunk.path}: invalid {axis} field for voxel downsampling"
                )
            coordinates[axis] = (f"<{kind.decode('ascii').lower()}{size}", offset)
        offset += size * count
    if len(coordinates) != 3:
        raise ValueError(f"{chunk.path}: voxel downsampling requires x, y and z fields")

    formats, offsets = zip(*coordinates.values())
    return {
        "names": list(coordinates),
        "formats": formats,
        "offsets": offsets,
        "itemsize": offset,
    }


def write_voxel_payload(chunks, target, voxel_size):
    import numpy as np

    dtype = np.dtype(xyz_layout(chunks[0]))
    block_bytes = max(1, COPY_BYTES // dtype.itemsize) * dtype.itemsize
    occupied = set()
    index_limit = 2**63
    for chunk in chunks:
        for data in read_payload(chunk, block_bytes):
            records = np.frombuffer(data, dtype=dtype)
            xyz = np.column_stack((records["x"], records["y"], records["z"]))
            xyz = xyz.astype("float64", copy=False)
            # NumPy 1.17 exports these ufuncs through a compiled extension.
            finite = np.flatnonzero(np.isfinite(xyz).all(axis=1))  # ty: ignore[missing-attribute]
            with np.errstate(over="ignore"):
                voxels = np.floor(xyz[finite] / voxel_size)  # ty: ignore[missing-attribute]
            if np.any(voxels < -index_limit) or np.any(voxels >= index_limit):
                raise ValueError(
                    f"{chunk.path}: voxel size is too small for the coordinate range"
                )

            # Each key holds the three int64 voxel indices as bytes.
            keys = voxels.astype("int64").view("V24").ravel()
            keep = []
            for index, key in enumerate(keys.tolist()):
                if key not in occupied:
                    occupied.add(key)
                    keep.append(index)
            raw_points = records.view(f"V{dtype.itemsize}")
            target.write(raw_points[finite[keep]].tobytes())

    return len(occupied)


def write_header(target, header, points, point_width=0):
    count = str(points).ljust(point_width)
    replacement = {
        b"WIDTH": f"WIDTH {count}\n".encode("ascii"),
        b"HEIGHT": b"HEIGHT 1\n",
        b"POINTS": f"POINTS {count}\n".encode("ascii"),
    }
    for line in header:
        tokens = line.split(maxsplit=1)
        target.write(replacement.get(tokens[0], line) if tokens else line)


def merge(chunks: Sequence[Chunk], output: Path, voxel_size: float = 0.0) -> int:
    if (
        not isinstance(voxel_size, (int, float))
        or isinstance(voxel_size, bool)
        or not math.isfinite(voxel_size)
        or voxel_size < 0
    ):
        raise ValueError("voxel size must be a finite non-negative number in meters")

    first = chunks[0]
    for chunk in chunks[1:]:
        if chunk.layout != first.layout:
            raise ValueError(f"{chunk.path}: point layout differs from {first.path}")

    if output.exists():
        raise FileExistsError(f"output already exists: {output}")
    points = sum(chunk.points for chunk in chunks)

    with tempfile.NamedTemporaryFile(
        dir=output.parent, prefix=f".{output.name}.", delete=False
    ) as temp:
        scratch = Path(temp.name)
        try:
            write_header(temp, first.header, points)
            if voxel_size > 0:
                # Reserve space to update the point count after streaming the filtered payload.
                point_width = len(str(points))
                points = write_voxel_payload(chunks, temp, voxel_size)
                temp.seek(0)
                write_header(temp, first.header, points, point_width)
            else:
                for chunk in chunks:
                    for data in read_payload(chunk):
                        temp.write(data)
            temp.close()
            os.link(scratch, output)
        finally:
            scratch.unlink()

    return points


def merge_directory(directory, output, include_tail, voxel_size):
    if not isinstance(directory, str) or not directory:
        raise ValueError("input directory must be set to a non-empty path")
    if not isinstance(output, str):
        raise ValueError("output file must be a path string")
    if not isinstance(include_tail, bool):
        raise ValueError("include_tail must be a boolean")

    input_dir = Path(directory)
    output_file = Path(output) if output else input_dir / DEFAULT_OUTPUT_NAME
    paths = find_chunks(input_dir, include_tail)
    chunks = [read_chunk(path) for path in paths]
    input_points = sum(chunk.points for chunk in chunks)
    points = merge(chunks, output_file, voxel_size)
    return f"Merged {len(chunks)} file(s), {input_points:,} -> {points:,} points into {output_file}"


def run_ros(parser):
    # The ROS 2 setup script adds rclpy to PYTHONPATH.
    import rclpy  # ty: ignore[import-not-found]
    from rclpy.exceptions import ParameterException  # ty: ignore[import-not-found]
    from rclpy.utilities import remove_ros_args  # ty: ignore[import-not-found]

    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = None
    try:
        node = rclpy.create_node("merge_pcd", start_parameter_services=False)
        parameters = node.declare_parameters(
            "",
            [
                ("input_dir", args.directory or ""),
                ("output_file", args.output),
                ("include_tail", args.include_tail),
                ("voxel_size", args.voxel_size),
            ],
        )
        result = merge_directory(*(parameter.value for parameter in parameters))
        node.get_logger().info(result)
    except ParameterException as error:
        raise ValueError(str(error)) from error
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    uses_ros = "--ros-args" in sys.argv[1:]
    path_nargs = "?" if uses_ros else None
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="Use --ros-args -p to set input_dir, output_file, include_tail, or voxel_size.",
    )
    parser.add_argument(
        "directory",
        nargs=path_nargs,
        help="directory with scans_1.pcd, scans_2.pcd, ...",
    )
    parser.add_argument(
        "output",
        nargs="?",
        default="",
        help=f"new binary PCD file (default is {DEFAULT_OUTPUT_NAME} in the input directory)",
    )
    parser.add_argument(
        "--include-tail", action="store_true", help="append scans.pcd from this run"
    )
    parser.add_argument(
        "--voxel-size",
        type=float,
        default=0.0,
        help="voxel edge length in meters (0 disables)",
    )
    try:
        if uses_ros:
            run_ros(parser)
        else:
            args = parser.parse_args()
            print(
                merge_directory(
                    args.directory, args.output, args.include_tail, args.voxel_size
                )
            )
    except (ImportError, OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
