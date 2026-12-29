"""Qt editor for Stage B occupancy grids."""

import argparse
import math
from pathlib import Path
from typing import cast

import numpy as np
from numpy import log1p  # ty: ignore[missing-module-member]
from PyQt5 import QtCore, QtGui, QtWidgets
import yaml

from .map_editing import MapDocument


STATE_COLORS = {-1: (153, 163, 176), 0: (247, 249, 252), 100: (30, 41, 54)}
STATE_LABELS = {0: "Free", 100: "Occupied", -1: "Unknown"}
FILE_ERRORS = (OSError, ValueError, KeyError, TypeError, yaml.YAMLError)


STYLE = """
QMainWindow, QWidget#workspace { background: #f5f7fa; color: #243348; }
QToolBar { background: #ffffff; border: none; border-bottom: 1px solid #dbe3ec;
           padding: 6px 10px; spacing: 6px; }
QToolButton, QPushButton { padding: 6px 10px; border-radius: 5px; }
QToolButton:hover, QPushButton:hover { background: #e8f3f6; }
QFrame#tools { background: #ffffff; border: 1px solid #dbe3ec; border-radius: 8px; }
QLabel#mapName { font-weight: bold; font-size: 15px; }
QLabel#section { color: #41566e; font-weight: bold; padding-top: 7px; }
QLabel#hint { color: #4a6077; }
QToolButton:checked, QPushButton:checked { background: #d8edf1; color: #155964; }
QPushButton#action { background: #176d78; color: #ffffff; }
QPushButton#action:disabled { background: #dce4eb; color: #67798a; }
QGraphicsView { border: 1px solid #273748; border-radius: 5px; }
QStatusBar { background: #ffffff; color: #41566e; }
"""


def configure_application(app):
    app.setApplicationName("Go2 Map Editor")
    app.setStyle("Fusion")
    app.setAttribute(QtCore.Qt.AA_DontUseNativeDialogs)
    QtCore.QLocale.setDefault(QtCore.QLocale(QtCore.QLocale.English, QtCore.QLocale.UnitedStates))
    app.setStyleSheet(STYLE)


def pixmap(rgba):
    height, width, _ = rgba.shape
    image = QtGui.QImage(
        rgba.tobytes(), width, height, width * 4, QtGui.QImage.Format_RGBA8888
    )
    return QtGui.QPixmap.fromImage(image)


def grid_pixmap(grid):
    rgba = np.full((*grid.shape, 4), 255, dtype="uint8")
    for value, color in STATE_COLORS.items():
        rgba[grid == value, :3] = color
    return pixmap(rgba[::-1])


def overlay_pixmap(alpha, color):
    rgba = np.empty((*alpha.shape, 4), dtype="uint8")
    rgba[:, :, :3] = color
    rgba[:, :, 3] = alpha
    return pixmap(rgba[::-1])


def connect(signal, slot):
    # Ubuntu 20.04's Qt stubs omit connect() on runtime signal bindings.
    cast(QtCore.pyqtBoundSignal, signal).connect(slot)  # ty: ignore[missing-attribute]


class MapCanvas(QtWidgets.QGraphicsView):
    cursor_cell = cast(QtCore.pyqtBoundSignal, QtCore.pyqtSignal(object))
    selection_ready = cast(QtCore.pyqtBoundSignal, QtCore.pyqtSignal(object, bool))
    vertex_count = cast(QtCore.pyqtBoundSignal, QtCore.pyqtSignal(int))

    def __init__(self):
        super().__init__()
        self.map_scene = QtWidgets.QGraphicsScene(self)
        self.setScene(self.map_scene)
        self.setBackgroundBrush(QtGui.QColor("#263646"))
        self.setTransformationAnchor(QtWidgets.QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QtWidgets.QGraphicsView.AnchorViewCenter)
        self.setRenderHint(QtGui.QPainter.Antialiasing)
        self.setMouseTracking(True)
        self.map_item = self.map_scene.addPixmap(QtGui.QPixmap())
        self.ground_item = self.map_scene.addPixmap(QtGui.QPixmap())
        self.changes_item = self.map_scene.addPixmap(QtGui.QPixmap())
        route_pen = QtGui.QPen(QtGui.QColor("#246cc7"), 1.6)
        route_pen.setCosmetic(True)
        self.trajectory_item = self.map_scene.addPath(QtGui.QPainterPath(), route_pen)
        edit_pen = QtGui.QPen(QtGui.QColor("#007b87"), 1.5, QtCore.Qt.DashLine)
        edit_pen.setCosmetic(True)
        self.selection_item = self.map_scene.addPath(QtGui.QPainterPath(), edit_pen)
        self.brush_cursor = self.map_scene.addEllipse(0, 0, 0, 0, edit_pen)
        self.brush_cursor.hide()
        self.editable = True
        self.polygon_mode = False
        self.radius = 3
        self.pixels = []
        self.painting = False
        self.pan_anchor = None
        self.width_cells = self.height_cells = 0

    def set_document(self, document):
        self.cancel_selection()
        self.width_cells, self.height_cells = document.width, document.height
        self.map_scene.setSceneRect(0, 0, document.width, document.height)
        points = document.world_to_image(document.mapping_centers[:, :2])
        route = QtGui.QPainterPath()
        previous = None
        for x, y in points:
            if previous is None or math.hypot(x - previous[0], y - previous[1]) * document.resolution > 1.0:
                route.moveTo(x, y)
            else:
                route.lineTo(x, y)
            previous = (x, y)
        self.trajectory_item.setPath(route)
        observations = document.ground_observations
        if observations is None:
            self.ground_item.setPixmap(QtGui.QPixmap())
        else:
            alpha = np.where(observations > 0, 38 + 27 * log1p(observations), 0)
            self.ground_item.setPixmap(overlay_pixmap(np.clip(alpha, 0, 165), (32, 146, 95)))

    def fit_map(self):
        self.fitInView(self.map_scene.sceneRect(), QtCore.Qt.KeepAspectRatio)

    def pixel_at(self, point, clamp=False):
        position = self.mapToScene(point)
        column, row = math.floor(position.x()), math.floor(position.y())
        if clamp:
            return (min(max(column, 0), self.width_cells - 1),
                    min(max(row, 0), self.height_cells - 1))
        if 0 <= column < self.width_cells and 0 <= row < self.height_cells:
            return column, row
        return None

    def update_selection(self, hover=None):
        path = QtGui.QPainterPath()
        if self.pixels:
            column, row = self.pixels[0]
            path.moveTo(column + 0.5, row + 0.5)
            for column, row in self.pixels[1:]:
                path.lineTo(column + 0.5, row + 0.5)
            if self.polygon_mode and hover is not None:
                path.lineTo(hover[0] + 0.5, hover[1] + 0.5)
        self.selection_item.setPath(path)
        show_cursor = self.editable and not self.polygon_mode and hover is not None
        self.brush_cursor.setVisible(show_cursor)
        if show_cursor and hover is not None:
            size = 2 * self.radius + 1
            self.brush_cursor.setRect(hover[0] - self.radius, hover[1] - self.radius, size, size)

    def cancel_selection(self):
        self.pixels = []
        self.painting = False
        self.update_selection()
        self.vertex_count.emit(0)

    def finish_polygon(self):
        if self.editable and self.polygon_mode and len(self.pixels) >= 3:
            selection = self.pixels
            self.cancel_selection()
            self.selection_ready.emit(selection, True)

    def append_pixel(self, pixel):
        if pixel is not None and (not self.pixels or self.pixels[-1] != pixel):
            self.pixels.append(pixel)
            if self.polygon_mode:
                self.vertex_count.emit(len(self.pixels))

    def mousePressEvent(self, event):
        if event.button() == QtCore.Qt.MiddleButton:
            self.pan_anchor = event.pos()
            self.setCursor(QtCore.Qt.ClosedHandCursor)
        elif self.editable and event.button() == QtCore.Qt.LeftButton:
            pixel = self.pixel_at(event.pos())
            if pixel is not None:
                self.painting = not self.polygon_mode
                self.append_pixel(pixel)
                self.update_selection(pixel)
        else:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.pan_anchor is not None:
            delta = event.pos() - self.pan_anchor
            horizontal, vertical = self.horizontalScrollBar(), self.verticalScrollBar()
            horizontal.setValue(horizontal.value() - delta.x())
            vertical.setValue(vertical.value() - delta.y())
            self.pan_anchor = event.pos()
            return
        pixel = self.pixel_at(event.pos())
        self.cursor_cell.emit(pixel)
        if self.painting:
            self.append_pixel(self.pixel_at(event.pos(), clamp=True))
        self.update_selection(pixel)

    def mouseReleaseEvent(self, event):
        if event.button() == QtCore.Qt.MiddleButton:
            self.pan_anchor = None
            self.unsetCursor()
        elif event.button() == QtCore.Qt.LeftButton and self.painting:
            self.append_pixel(self.pixel_at(event.pos(), clamp=True))
            stroke = self.pixels
            self.cancel_selection()
            self.selection_ready.emit(stroke, False)
        else:
            super().mouseReleaseEvent(event)

    def mouseDoubleClickEvent(self, event):
        if self.polygon_mode and self.editable and event.button() == QtCore.Qt.LeftButton:
            self.append_pixel(self.pixel_at(event.pos()))
            self.finish_polygon()
        else:
            super().mouseDoubleClickEvent(event)

    def leaveEvent(self, a0: QtCore.QEvent):
        self.cursor_cell.emit(None)
        self.update_selection()
        super().leaveEvent(a0)

    def wheelEvent(self, event):
        scale = self.transform().m11()
        target = max(0.08, min(24.0, scale * 1.18 ** (event.angleDelta().y() / 120)))
        self.scale(target / scale, target / scale)
        event.accept()


class EditCommand(QtWidgets.QUndoCommand):
    def __init__(self, grid, change, title):
        super().__init__(title)
        self.grid, self.change = grid, change

    def undo(self):
        self.change.apply(self.grid, forward=False)

    def redo(self):
        self.change.apply(self.grid)


class MapEditor(QtWidgets.QMainWindow):
    def __init__(self, alignment_path):
        super().__init__()
        self.resize(1320, 820)
        self.canvas = MapCanvas()
        self.undo_stack = QtWidgets.QUndoStack(self)
        self.state = 0
        self.build_layout()
        connect(self.canvas.selection_ready, self.paint)
        connect(self.canvas.cursor_cell, self.show_cell)
        connect(self.canvas.vertex_count, self.update_polygon_buttons)
        connect(self.undo_stack.indexChanged, self.refresh)
        connect(self.undo_stack.cleanChanged, lambda clean: self.setWindowModified(not clean))
        self.set_document(MapDocument(alignment_path))

    def build_layout(self):
        toolbar = self.addToolBar("Map")
        toolbar.setMovable(False)
        actions = (
            ("Open Map", "Ctrl+O", self.open_map),
            ("Import Patch", "Ctrl+I", self.open_patch),
            ("Save Patch", "Ctrl+S", self.save_patch),
            ("Export Map", "Ctrl+E", self.export_map),
        )
        for title, shortcut, slot in actions:
            action = toolbar.addAction(title, slot)
            action.setShortcut(QtGui.QKeySequence(shortcut))
        toolbar.addSeparator()
        undo = self.undo_stack.createUndoAction(self, "Undo")
        undo.setShortcut(QtGui.QKeySequence.Undo)
        redo = self.undo_stack.createRedoAction(self, "Redo")
        redo.setShortcut(QtGui.QKeySequence("Ctrl+Shift+Z"))
        toolbar.addActions([undo, redo])
        toolbar.addSeparator()
        toolbar.addAction("Fit View", self.canvas.fit_map).setShortcut(QtGui.QKeySequence("F"))

        workspace = QtWidgets.QWidget()
        workspace.setObjectName("workspace")
        self.setCentralWidget(workspace)
        layout = QtWidgets.QHBoxLayout(workspace)
        tools = QtWidgets.QFrame()
        tools.setObjectName("tools")
        tools.setMinimumWidth(236)
        layout.addWidget(tools)
        side = QtWidgets.QVBoxLayout(tools)
        side.setContentsMargins(14, 14, 14, 14)
        self.map_name = QtWidgets.QLabel()
        self.map_name.setObjectName("mapName")
        self.map_name.setWordWrap(True)
        self.map_geometry = QtWidgets.QLabel()
        self.map_geometry.setObjectName("hint")
        side.addWidget(self.map_name)
        side.addWidget(self.map_geometry)

        self.add_label(side, "Edit Tools")
        self.tool = QtWidgets.QComboBox()
        self.tool.addItems(["Brush", "Polygon Selection"])
        connect(self.tool.currentIndexChanged, self.change_tool)
        side.addWidget(self.tool)
        state_row = QtWidgets.QHBoxLayout()
        self.state_buttons = QtWidgets.QButtonGroup(self)
        for value, title in STATE_LABELS.items():
            button = QtWidgets.QPushButton(title)
            button.setCheckable(True)
            color = QtGui.QColor(*STATE_COLORS[value])
            swatch = QtGui.QPixmap(12, 12)
            swatch.fill(color)
            button.setIcon(QtGui.QIcon(swatch))
            button.setChecked(value == self.state)
            connect(button.clicked, lambda checked, state=value: setattr(self, "state", state))
            self.state_buttons.addButton(button)
            state_row.addWidget(button)
        side.addLayout(state_row)
        self.radius = QtWidgets.QSpinBox()
        self.radius.setRange(0, 50)
        self.radius.setValue(self.canvas.radius)
        self.radius.setPrefix("Brush radius ")
        self.radius.setSuffix(" cells")
        self.radius.setToolTip("Set the radius to 0 for a single-cell brush.")
        connect(self.radius.valueChanged, self.change_radius)
        side.addWidget(self.radius)
        self.apply_polygon = QtWidgets.QPushButton("Apply Selection")
        self.apply_polygon.setObjectName("action")
        connect(self.apply_polygon.clicked, self.canvas.finish_polygon)
        self.cancel_polygon = QtWidgets.QPushButton("Cancel Selection")
        connect(self.cancel_polygon.clicked, self.canvas.cancel_selection)
        side.addWidget(self.apply_polygon)
        side.addWidget(self.cancel_polygon)

        self.add_label(side, "Evidence Layers")
        self.route_toggle = QtWidgets.QCheckBox("Mapping Trajectory")
        self.ground_toggle = QtWidgets.QCheckBox("Ground Observations")
        self.diff_toggle = QtWidgets.QCheckBox("Highlight Changes")
        self.route_toggle.setChecked(True)
        self.diff_toggle.setChecked(True)
        connect(self.route_toggle.toggled, self.canvas.trajectory_item.setVisible)
        connect(self.ground_toggle.toggled, self.canvas.ground_item.setVisible)
        connect(self.diff_toggle.toggled, self.refresh)
        for box in (self.route_toggle, self.ground_toggle, self.diff_toggle):
            side.addWidget(box)
        side.addStretch()
        self.add_label(side, "Scroll to zoom. Middle-drag to pan.", "hint")
        self.add_label(side, "Click to add polygon vertices. Enter applies, Esc cancels.", "hint")

        right = QtWidgets.QVBoxLayout()
        layout.addLayout(right, 1)
        preview_row = QtWidgets.QHBoxLayout()
        self.before_view = QtWidgets.QPushButton("Original")
        self.edited_view = QtWidgets.QPushButton("Edited")
        self.preview_buttons = QtWidgets.QButtonGroup(self)
        for button in (self.before_view, self.edited_view):
            button.setCheckable(True)
            self.preview_buttons.addButton(button)
            preview_row.addWidget(button)
        self.edited_view.setChecked(True)
        connect(self.before_view.toggled, self.change_preview)
        preview_row.addStretch()
        right.addLayout(preview_row)
        right.addWidget(self.canvas, 1)
        self.coordinates = QtWidgets.QLabel()
        self.changed_count = QtWidgets.QLabel()
        self.statusBar().addWidget(self.coordinates, 1)
        self.statusBar().addPermanentWidget(self.changed_count)
        QtWidgets.QShortcut(QtGui.QKeySequence("Return"), self, self.canvas.finish_polygon)
        QtWidgets.QShortcut(QtGui.QKeySequence("Esc"), self, self.canvas.cancel_selection)

    @staticmethod
    def add_label(layout, text, style="section"):
        label = QtWidgets.QLabel(text)
        label.setObjectName(style)
        label.setWordWrap(True)
        layout.addWidget(label)

    def change_tool(self, tool):
        self.canvas.polygon_mode = tool == 1
        self.canvas.cancel_selection()
        self.radius.setVisible(tool == 0)
        self.apply_polygon.setVisible(tool == 1)
        self.cancel_polygon.setVisible(tool == 1)

    def change_radius(self, radius):
        self.canvas.radius = radius

    def update_polygon_buttons(self, count):
        self.apply_polygon.setEnabled(count >= 3)
        self.cancel_polygon.setEnabled(count > 0)

    def change_preview(self, show_original):
        self.canvas.editable = not show_original
        self.canvas.cancel_selection()
        self.refresh()

    def refresh(self, _=None):
        show_original = self.before_view.isChecked()
        image = self.original_pixmap if show_original else grid_pixmap(self.document.edited)
        self.canvas.map_item.setPixmap(image)
        changes = self.document.edited != self.document.original
        show_changes = self.diff_toggle.isChecked() and not show_original and bool(changes.any())
        self.canvas.changes_item.setVisible(show_changes)
        if show_changes:
            self.canvas.changes_item.setPixmap(overlay_pixmap(changes * 150, (235, 151, 43)))
        self.changed_count.setText(f"Changed cells ({np.count_nonzero(changes):,})")

    def set_document(self, document):
        self.document = document
        self.original_pixmap = grid_pixmap(document.original)
        self.canvas.set_document(document)
        self.map_name.setText(document.alignment_path.parent.name)
        self.map_name.setToolTip(str(document.alignment_path))
        self.map_geometry.setText(
            f"{document.width:,} x {document.height:,} cells\n{document.resolution:g} m/cell"
        )
        self.setWindowTitle(f"{document.alignment_path.parent.name}[*] - Go2 Map Editor")
        has_route = len(document.mapping_centers) > 0
        has_ground = document.ground_observations is not None
        self.route_toggle.setEnabled(has_route)
        self.ground_toggle.setEnabled(has_ground)
        self.canvas.trajectory_item.setVisible(has_route and self.route_toggle.isChecked())
        self.canvas.ground_item.setVisible(has_ground and self.ground_toggle.isChecked())
        self.undo_stack.clear()
        self.edited_view.setChecked(True)
        self.change_tool(self.tool.currentIndex())
        self.show_cell(None)
        self.refresh()
        QtCore.QTimer.singleShot(0, self.canvas.fit_map)

    def show_cell(self, pixel):
        if pixel is None:
            self.coordinates.setText("Point at the map to inspect a cell.")
            return
        column, image_row = pixel
        row = self.document.height - 1 - image_row
        x, y = self.document.cell_center(column, row)
        before = STATE_LABELS[int(self.document.original[row, column])]
        after = STATE_LABELS[int(self.document.edited[row, column])]
        text = f"map_nav ({x:.2f}, {y:.2f}) m   |   {before} -> {after}"
        if self.document.ground_observations is not None:
            frames = self.document.ground_observations[row, column]
            text += f"   |   Ground observations ({frames} frames)"
        self.coordinates.setText(text)

    def paint(self, pixels, polygon):
        try:
            change = self.document.paint_change(pixels, self.state, polygon, self.radius.value())
        except ValueError as error:
            self.statusBar().showMessage(str(error), 4000)
            return
        if change.indices.size:
            title = "Polygon Fill" if polygon else "Brush Stroke"
            self.undo_stack.push(EditCommand(self.document.edited, change, title))

    def confirm_discard(self):
        if self.undo_stack.isClean():
            return True
        result = QtWidgets.QMessageBox.question(
            self, "Unsaved Changes", "Discard the unsaved edits?",
            QtWidgets.QMessageBox.Discard | QtWidgets.QMessageBox.Cancel,
            QtWidgets.QMessageBox.Cancel,
        )
        return result == QtWidgets.QMessageBox.Discard

    def open_map(self):
        if not self.confirm_discard():
            return
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Open Map Alignment", str(self.document.alignment_path), "Map alignment (*.yaml)"
        )
        if path:
            try:
                self.set_document(MapDocument(path))
            except FILE_ERRORS as error:
                QtWidgets.QMessageBox.warning(self, "Could Not Open Map", str(error))

    def apply_patch_file(self, path):
        change = self.document.patch_change(path)
        if change.indices.size:
            self.edited_view.setChecked(True)
            self.canvas.cancel_selection()
            self.undo_stack.push(EditCommand(self.document.edited, change, "Patch Import"))
        self.statusBar().showMessage(f"Patch applied ({change.indices.size:,} cells)", 5000)

    def open_patch(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Import Map Patch", str(self.document.alignment_path.parent), "Map patch (*.json)"
        )
        if path:
            try:
                self.apply_patch_file(path)
            except FILE_ERRORS as error:
                QtWidgets.QMessageBox.warning(self, "Could Not Import Patch", str(error))

    def save_patch(self):
        directory = self.document.alignment_path.parent
        suggestion = directory.with_name(directory.name + "_patch.json")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save Map Patch", str(suggestion), "Map patch (*.json)"
        )
        if path:
            if not Path(path).suffix:
                path += ".json"
            try:
                self.document.save_patch(path)
                self.undo_stack.setClean()
                self.statusBar().showMessage(f"Patch saved to {path}", 5000)
            except FILE_ERRORS as error:
                QtWidgets.QMessageBox.warning(self, "Could Not Save Patch", str(error))

    def export_map(self):
        parent = QtWidgets.QFileDialog.getExistingDirectory(
            self, "Choose Export Parent Folder", str(self.document.alignment_path.parent.parent)
        )
        if not parent:
            return
        name, confirmed = QtWidgets.QInputDialog.getText(
            self, "Export Map", "New map folder name", text=self.document.alignment_path.parent.name + "_edited"
        )
        if not confirmed:
            return
        if not name.strip() or name in (".", "..") or Path(name).name != name:
            QtWidgets.QMessageBox.warning(self, "Invalid Folder Name", "Enter a single new folder name.")
            return
        try:
            exported = self.document.export(Path(parent) / name)
            self.undo_stack.setClean()
            self.statusBar().showMessage(f"Map exported to {exported}", 8000)
        except FILE_ERRORS as error:
            QtWidgets.QMessageBox.warning(self, "Could Not Export Map", str(error))

    def closeEvent(self, a0: QtGui.QCloseEvent):
        if self.confirm_discard():
            a0.accept()
        else:
            a0.ignore()


def main():
    parser = argparse.ArgumentParser(description="Desktop editor for Stage B navigation maps")
    parser.add_argument("--alignment", type=Path, default=Path("data/go2/nav_map/alignment.yaml"))
    parser.add_argument("--patch", type=Path, help="Apply a saved patch on startup")
    args = parser.parse_args()
    app = QtWidgets.QApplication([])
    configure_application(app)
    try:
        editor = MapEditor(args.alignment)
        if args.patch:
            editor.apply_patch_file(args.patch)
    except FILE_ERRORS as error:
        dialog = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Critical, "Could Not Start Map Editor", str(error))
        dialog.exec_()
        return 1
    editor.show()
    return app.exec_()
