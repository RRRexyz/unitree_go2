"""Edit and version a Stage B map without modifying its source files."""

from contextlib import suppress
from copy import deepcopy
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shutil
import tempfile

# Ubuntu 20.04 ships OpenCV as a binary extension without type stubs.
import cv2  # ty: ignore[import-not-found]
import numpy as np
import yaml

from .map_io import atomic_write, read_aligned_grid, sha256, write_grid


STATES = (-1, 0, 100)
EVIDENCE_NAME = "map_evidence.npz"
PATCH_NAME = "map_patch.json"


@dataclass(frozen=True)
class CellChange:
    indices: np.ndarray
    before: np.ndarray
    after: np.ndarray

    def apply(self, grid, forward=True):
        grid.ravel()[self.indices] = self.after if forward else self.before


def paint_mask(shape, pixels, polygon=False, radius=0):
    """Rasterize image-space pixels and return a mask in increasing world Y."""
    image = np.zeros(shape, dtype="uint8")
    vertices = np.asarray(pixels, dtype="int32")
    if polygon:
        if len(vertices) < 3 or cv2.contourArea(vertices) == 0:
            raise ValueError("A polygon needs at least three vertices enclosing an area.")
        cv2.fillPoly(image, [vertices], 1)
    elif len(vertices) == 1:
        cv2.circle(image, tuple(map(int, vertices[0])), radius, 1, -1)
    elif len(vertices) > 1:
        cv2.polylines(image, [vertices], False, 1)
        if radius:
            diameter = 2 * radius + 1
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (diameter, diameter))
            image = cv2.dilate(image, kernel)
    return image[::-1] != 0


class MapDocument:
    def __init__(self, alignment_path):
        self.alignment_path = Path(alignment_path).resolve()
        self.original, _, self.alignment = read_aligned_grid(self.alignment_path)
        self.original.setflags(write=False)
        self.edited = self.original.copy()
        self.metadata = self.alignment["map_grid"]
        self.resolution = float(self.metadata["resolution"])
        self.origin = np.asarray(self.metadata["origin"], dtype=float)
        self.height, self.width = self.edited.shape
        self.evidence_path = self.alignment_path.with_name(EVIDENCE_NAME)
        self.evidence_sha256 = None
        self.mapping_centers = np.empty((0, 3))
        self.ground_observations = None
        edit = self.alignment.get("map_edit", {})
        if edit and sha256(self.alignment_path.parent / edit["patch"]) != edit["patch_sha256"]:
            raise ValueError("Map patch checksum differs from alignment.yaml.")
        if self.evidence_path.is_file():
            self.evidence_sha256 = sha256(self.evidence_path)
            expected_hash = edit.get("evidence_sha256")
            if expected_hash and self.evidence_sha256 != expected_hash:
                raise ValueError("Map evidence checksum differs from alignment.yaml.")
            with np.load(self.evidence_path, allow_pickle=False) as evidence:
                centers = evidence["mapping_centers"]
                observations = evidence["ground_observations"]
            if centers.ndim != 2 or centers.shape[1] != 3 or centers.dtype.kind != "f":
                raise ValueError("Expected XYZ mapping centers in map_evidence.npz.")
            if observations.shape != self.edited.shape or observations.dtype.kind not in "iu":
                raise ValueError("Ground observations differ from the map grid.")
            self.mapping_centers = centers
            self.ground_observations = observations
        elif edit.get("evidence_sha256"):
            raise ValueError("Map evidence file recorded in alignment.yaml is missing.")

    def world_to_image(self, xy):
        cells = (np.asarray(xy) - self.origin[:2]) / self.resolution
        return np.column_stack((cells[:, 0], self.height - cells[:, 1]))

    def cell_center(self, column, row):
        return self.origin[:2] + (np.array([column, row]) + 0.5) * self.resolution

    def paint_change(self, pixels, value, polygon=False, radius=0):
        if value not in STATES:
            raise ValueError("Expected a free, occupied or unknown cell value.")
        mask = paint_mask(self.edited.shape, pixels, polygon, radius)
        indices = np.flatnonzero(mask & (self.edited != value))
        return CellChange(
            indices, self.edited.ravel()[indices],
            np.full(len(indices), value, dtype="int8"),
        )

    def make_patch(self):
        indices = np.flatnonzero(self.original != self.edited)
        rows, columns = indices // self.width, indices % self.width
        before = self.original.ravel()[indices]
        after = self.edited.ravel()[indices]
        boundaries = np.flatnonzero(
            (np.diff(rows) != 0) | (np.diff(columns) != 1)
            | (np.diff(before) != 0) | (np.diff(after) != 0)
        ) + 1
        runs = [
            {
                "row": int(rows[first]), "column": int(columns[first]),
                "length": int(end - first), "before": int(before[first]),
                "after": int(after[first]),
            }
            for first, end in zip(np.r_[0, boundaries], np.r_[boundaries, len(indices)])
            if first < end
        ]
        return {
            "schema_version": 1,
            "frame": self.alignment["parent_frame"],
            "base": {
                "image_sha256": self.metadata["image_sha256"],
                "prior_map_sha256": self.alignment["source"]["map_pcd"]["sha256"],
                "T_map_nav_map": self.alignment["T_map_nav_map"],
                "origin": self.origin.tolist(), "resolution": self.resolution,
                "width": self.width, "height": self.height,
            },
            "runs": runs,
        }

    def save_patch(self, path):
        path = Path(path)
        if path.suffix.lower() != ".json":
            raise ValueError("Save the edit patch as a .json file.")
        recorded_patch = self.alignment.get("map_edit", {}).get("patch")
        if (recorded_patch
                and path.resolve() == (self.alignment_path.parent / recorded_patch).resolve()):
            raise ValueError("Save to a new patch file to preserve the opened map bundle.")
        atomic_write(path, (json.dumps(self.make_patch(), indent=2) + "\n").encode("utf-8"))

    def patch_change(self, path):
        """Validate a patch against the current grid before making any changes."""
        patch = json.loads(Path(path).read_text(encoding="utf-8"))
        if (not isinstance(patch, dict) or patch.get("schema_version") != 1
                or patch.get("frame") != self.alignment["parent_frame"]
                or not isinstance(patch.get("base"), dict)
                or not isinstance(patch.get("runs"), list)):
            raise ValueError("Invalid map patch format or frame.")
        base = patch["base"]
        if (base.get("prior_map_sha256") != self.alignment["source"]["map_pcd"]["sha256"]
                or base.get("T_map_nav_map") != self.alignment["T_map_nav_map"]
                or base.get("resolution") != self.resolution):
            raise ValueError("Patch belongs to a different prior map, transform or resolution.")
        width, height = base.get("width"), base.get("height")
        if any(type(size) is not int or size < 1 for size in (width, height)):
            raise ValueError("Invalid patch grid dimensions.")
        origin = np.asarray(base.get("origin"), dtype=float)
        if origin.shape != (3,) or not all(map(math.isfinite, origin)) or origin[2] != 0.0:
            raise ValueError("Invalid patch grid origin.")
        shift = (origin[:2] - self.origin[:2]) / self.resolution
        if not np.allclose(shift, np.round(shift), rtol=0, atol=1e-6):
            raise ValueError("Patch and current grid origins do not align.")
        offset_x, offset_y = map(int, np.round(shift))
        indices, states = [], []
        previous_end = 0
        for run in patch["runs"]:
            if not isinstance(run, dict):
                raise ValueError("Invalid patch run.")
            row, column, length, before, after = (
                run.get(key) for key in ("row", "column", "length", "before", "after")
            )
            if (any(type(value) is not int for value in (row, column, length, before, after))
                    or before not in STATES or after not in STATES or before == after
                    or not 0 <= row < height or not 0 <= column < column + length <= width
                    or row * width + column < previous_end):
                raise ValueError("Invalid, overlapping or unordered patch run.")
            previous_end = row * width + column + length
            row, column = row + offset_y, column + offset_x
            if not (0 <= row < self.height and 0 <= column < column + length <= self.width):
                raise ValueError("Patch contains cells outside the current map.")
            current = self.edited[row, column:column + length]
            conflict = (current != before) & (current != after)
            if conflict.any():
                x, y = self.cell_center(column + int(np.argmax(conflict)), row)
                raise ValueError(f"Patch conflicts with the current map near ({x:.2f}, {y:.2f}) m.")
            changed = np.flatnonzero(current != after)
            indices.append(changed + row * self.width + column)
            states.append(np.full(len(changed), after, dtype="int8"))
        selected = np.concatenate(indices) if indices else np.empty(0, dtype="intp")
        targets = np.concatenate(states) if states else np.empty(0, dtype="int8")
        return CellChange(selected, self.edited.ravel()[selected], targets)

    def export(self, output):
        """Publish a verified map bundle into a new, independent directory."""
        output = Path(output).resolve()
        if output.exists():
            raise FileExistsError(f"Choose a new map directory: {output}")
        manifest = deepcopy(self.alignment)
        for source in manifest["source"].values():
            absolute = (self.alignment_path.parent / source["path"]).resolve()
            source["path"] = os.path.relpath(absolute, output)
        with tempfile.TemporaryDirectory(dir=output.parent, prefix=".map_export.") as temp:
            stage = Path(temp) / "map"
            stage.mkdir()
            info = write_grid(stage, self.edited, self.resolution, self.origin)
            manifest["map_grid"].update(info)
            manifest["map_grid"]["counts"] = {
                str(value): int(np.count_nonzero(self.edited == value)) for value in STATES
            }
            self.save_patch(stage / PATCH_NAME)
            edit = {
                "base_image_sha256": self.metadata["image_sha256"],
                "patch": PATCH_NAME, "patch_sha256": sha256(stage / PATCH_NAME),
                "changed_cells": int(np.count_nonzero(self.edited != self.original)),
            }
            if self.evidence_sha256:
                shutil.copyfile(self.evidence_path, stage / EVIDENCE_NAME)
                if sha256(stage / EVIDENCE_NAME) != self.evidence_sha256:
                    raise ValueError("Ground evidence changed since the map was opened.")
                edit["evidence_sha256"] = self.evidence_sha256
                edit["evidence_image_sha256"] = (
                    self.alignment.get("map_edit", {}).get("evidence_image_sha256")
                    or self.metadata["image_sha256"]
                )
            manifest["map_edit"] = edit
            atomic_write(stage / "alignment.yaml",
                         yaml.safe_dump(manifest, sort_keys=False).encode("utf-8"))
            decoded, _, _ = read_aligned_grid(stage / "alignment.yaml")
            if not np.array_equal(decoded, self.edited):
                raise ValueError("Exported cells differ from the edited grid.")
            # Reserve the final name exclusively, then replace the empty reservation.
            output.mkdir()
            try:
                stage.replace(output)
            except OSError:
                with suppress(OSError):
                    output.rmdir()
                raise
        return output / "alignment.yaml"
