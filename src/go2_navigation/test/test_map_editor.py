import os
from typing import Callable, cast

import numpy as np
from PyQt5 import QtCore, QtTest, QtWidgets
import pytest
import yaml

from go2_navigation.map_editing import EVIDENCE_NAME, PATCH_NAME, MapDocument
from go2_navigation.map_editor import MapEditor, configure_application
from go2_navigation.map_io import read_aligned_grid, sha256, write_grid


def map_bundle(directory, pcd, grid, origin):
    grid_info = write_grid(directory, grid, 0.1, origin)
    manifest = {
        "schema_version": 1, "parent_frame": "map_nav", "child_frame": "map",
        "T_map_nav_map": {"translation": [0.0, 0.0, 0.5], "quaternion_xyzw": [0, 0, 0, 1]},
        "source": {"map_pcd": {"path": os.path.relpath(pcd, directory), "sha256": sha256(pcd)}},
        "map_grid": grid_info,
    }
    path = directory / "alignment.yaml"
    path.write_text(yaml.safe_dump(manifest))
    np.savez_compressed(directory / EVIDENCE_NAME,
                        mapping_centers=[[origin[0], origin[1], 0.0], [origin[0] + 0.5, origin[1], 0.0]],
                        ground_observations=np.ones(grid.shape, dtype=int))
    return path


@pytest.fixture
def base_map(tmp_path):
    pcd = tmp_path / "map.pcd"
    pcd.write_bytes(b"test prior map")
    path = map_bundle(tmp_path / "original", pcd, np.zeros((7, 10), dtype="int8"), [-1.0, -2.0, 0.0])
    return path, pcd


def test_export_keeps_original_and_reopens_verified_grid(tmp_path, base_map):
    alignment, pcd = base_map
    document = MapDocument(alignment)
    document.paint_change([(1, 0)], 100).apply(document.edited)
    document.paint_change([(2, 5), (4, 5), (4, 6), (2, 6)], -1, polygon=True).apply(document.edited)
    assert document.edited[6, 1] == 100
    assert (document.edited[:2, 2:5] == -1).all()
    original_hashes = {path: sha256(path) for path in alignment.parent.iterdir()}

    parent = tmp_path / "exports"
    parent.mkdir()
    exported = document.export(parent / "edited")
    grid, _, manifest = read_aligned_grid(exported)
    assert np.array_equal(grid, document.edited)
    assert manifest["map_grid"]["counts"] == {"-1": 6, "0": 63, "100": 1}
    assert manifest["map_grid"]["origin"] == document.origin.tolist()
    assert manifest["source"]["map_pcd"]["sha256"] == sha256(pcd)
    assert (exported.parent / manifest["source"]["map_pcd"]["path"]).resolve() == pcd
    patch = exported.parent / PATCH_NAME
    assert sha256(patch) == manifest["map_edit"]["patch_sha256"]
    assert sha256(exported.parent / EVIDENCE_NAME) == sha256(alignment.parent / EVIDENCE_NAME)

    fresh = MapDocument(alignment)
    fresh.patch_change(patch).apply(fresh.edited)
    assert np.array_equal(fresh.edited, grid)
    assert not fresh.patch_change(patch).indices.size
    reopened = MapDocument(exported)
    assert np.array_equal(reopened.edited, grid)
    with pytest.raises(ValueError, match="preserve"):
        reopened.save_patch(patch)
    with pytest.raises(FileExistsError):
        document.export(alignment.parent)
    with pytest.raises(FileExistsError):
        document.export(exported.parent)
    assert {path: sha256(path) for path in alignment.parent.iterdir()} == original_hashes


def test_patch_reuses_aligned_crop_and_rejects_conflicts(tmp_path, base_map):
    alignment, pcd = base_map
    document = MapDocument(alignment)
    document.paint_change([(2, 5), (3, 5)], 100).apply(document.edited)
    patch = tmp_path / "patch.json"
    document.save_patch(patch)
    expanded = np.pad(document.original, ((2, 0), (3, 0)), constant_values=-1)
    path = map_bundle(tmp_path / "expanded", pcd, expanded, [-1.3, -2.2, 0.0])
    target = MapDocument(path)
    target.patch_change(patch).apply(target.edited)
    assert (target.edited[3, 5:7] == 100).all()
    target.edited[3, 5] = -1
    before = target.edited.copy()
    with pytest.raises(ValueError, match="conflicts"):
        target.patch_change(patch)
    assert np.array_equal(target.edited, before)


def test_qt_canvas_paint_polygon_undo_preview_and_overlays(base_map, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    configure_application(app)
    editor = MapEditor(base_map[0])
    editor.show()
    app.processEvents()
    # Focal's QtTest stub describes this static function as an instance method.
    mouse_click = cast(Callable[..., None], QtTest.QTest.mouseClick)
    try:
        view = editor.canvas
        assert editor.windowTitle().endswith("Go2 Map Editor")
        assert {button.text() for button in editor.state_buttons.buttons()} == {"Free", "Occupied", "Unknown"}
        assert editor.ground_toggle.text() == "Ground Observations"
        editor.radius.setValue(0)
        next(button for button in editor.state_buttons.buttons() if button.text() == "Occupied").click()
        mouse_click(view.viewport(), QtCore.Qt.LeftButton, pos=view.mapFromScene(1.5, 0.5))
        assert editor.document.edited[6, 1] == 100

        editor.tool.setCurrentIndex(1)
        next(button for button in editor.state_buttons.buttons() if button.text() == "Unknown").click()
        for x, y in ((2, 3), (5, 3), (5, 5), (2, 5)):
            mouse_click(view.viewport(), QtCore.Qt.LeftButton, pos=view.mapFromScene(x + 0.5, y + 0.5))
        assert editor.apply_polygon.isEnabled()
        editor.apply_polygon.click()
        assert (editor.document.edited[1:4, 2:6] == -1).all()

        editor.undo_stack.undo()
        assert (editor.document.edited[1:4, 2:6] == 0).all()
        editor.undo_stack.redo()
        assert (editor.document.edited[1:4, 2:6] == -1).all()

        editor.before_view.click()
        assert view.map_item.pixmap().toImage().pixelColor(1, 0).red() == 247
        assert not view.editable
        editor.edited_view.click()
        assert view.map_item.pixmap().toImage().pixelColor(1, 0).red() == 30
        editor.ground_toggle.click()
        assert view.ground_item.isVisible() and not view.ground_item.pixmap().isNull()
        assert view.trajectory_item.isVisible() and not view.trajectory_item.path().isEmpty()
    finally:
        editor.undo_stack.setClean()
        editor.close()
