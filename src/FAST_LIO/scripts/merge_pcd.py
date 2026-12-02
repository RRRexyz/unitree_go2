#!/usr/bin/env python3
"""Merge the binary scans_*.pcd chunks written by one FAST-LIO run."""

import argparse
import os
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence, Tuple


COPY_BYTES = 8 * 1024 * 1024
CHUNK_NAME = re.compile(r"scans_(\d+)\.pcd")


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
            raise ValueError(f"expected scans_{expected}.pcd before {numbered[actual].name}")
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
            width, = map(int, fields[b"WIDTH"])
            height, = map(int, fields[b"HEIGHT"])
            points, = map(int, fields[b"POINTS"])
        except (KeyError, ValueError) as error:
            raise ValueError(f"{path}: invalid PCD header") from error

        if not names or len({len(names), len(sizes), len(types), len(counts)}) != 1:
            raise ValueError(f"{path}: inconsistent point layout")
        if min(sizes + counts) < 1 or width < 0 or height < 1 or points != width * height:
            raise ValueError(f"{path}: invalid point sizes or dimensions")

        layout = tuple(zip(names, sizes, types, counts))
        offset = source.tell()
        point_bytes = sum(size * count for size, count in zip(sizes, counts))
        payload_bytes = points * point_bytes
        if os.fstat(source.fileno()).st_size != offset + payload_bytes:
            raise ValueError(f"{path}: payload length does not match POINTS")

    return Chunk(path, tuple(header), layout, points, offset, payload_bytes)


def write_payload(chunk, target):
    with chunk.path.open("rb") as source:
        source.seek(chunk.offset)
        remaining = chunk.payload_bytes
        while remaining:
            data = source.read(min(COPY_BYTES, remaining))
            if not data:
                raise ValueError(f"{chunk.path}: payload changed during the merge")
            target.write(data)
            remaining -= len(data)
        if source.read(1):
            raise ValueError(f"{chunk.path}: payload changed during the merge")


def merge(chunks: Sequence[Chunk], output: Path) -> int:
    first = chunks[0]
    for chunk in chunks[1:]:
        if chunk.layout != first.layout:
            raise ValueError(f"{chunk.path}: point layout differs from {first.path}")

    if output.exists():
        raise FileExistsError(f"output already exists: {output}")
    points = sum(chunk.points for chunk in chunks)
    replacement = {
        b"WIDTH": f"WIDTH {points}\n".encode("ascii"),
        b"HEIGHT": b"HEIGHT 1\n",
        b"POINTS": f"POINTS {points}\n".encode("ascii"),
    }

    with tempfile.NamedTemporaryFile(dir=output.parent, prefix=f".{output.name}.", delete=False) as temp:
        scratch = Path(temp.name)
        try:
            for line in first.header:
                tokens = line.split(maxsplit=1)
                temp.write(replacement.get(tokens[0], line) if tokens else line)
            for chunk in chunks:
                write_payload(chunk, temp)
            temp.close()
            os.link(scratch, output)
        finally:
            scratch.unlink()

    return points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="directory with scans_1.pcd, scans_2.pcd, ...")
    parser.add_argument("output", type=Path, help="new binary PCD file")
    parser.add_argument("--include-tail", action="store_true", help="append scans.pcd from this run")
    args = parser.parse_args()
    try:
        paths = find_chunks(args.directory, args.include_tail)
        points = merge([read_chunk(path) for path in paths], args.output)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")

    print(f"Merged {len(paths)} file(s), {points:,} points -> {args.output}")


if __name__ == "__main__":
    main()
