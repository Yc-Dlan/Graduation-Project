"""Standalone PyQt editor for Baylands road sections."""

import argparse
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QLockFile, QPointF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QKeySequence, QPainter, QPainterPath, QPen, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QComboBox, QFrame, QGraphicsItem, QGraphicsScene, QGraphicsView,
    QHBoxLayout, QLabel, QListWidget, QMainWindow, QMessageBox, QPushButton, QShortcut,
    QVBoxLayout, QWidget,
)
from shapely.errors import ShapelyError
from shapely.geometry import LineString, Point, shape

from .baylands_lanes import LaneDocument, cross_section, enclosed_sections, parts
from .baylands_selection import BaylandsMap


SURFACES = {
    'road': ('Dark road', '#62dbef'),
    'path': ('Yellow path', '#ffd077'),
    'parking_north': ('North parking lot', '#c8a6ff'),
    'parking_south': ('South parking lot', '#f3a5c8'),
    'pale_paving': ('Light grey paving', '#e6ded4'),
}
STYLE = """
QWidget { background: #132129; color: #e8f2f6; }
QFrame#panel { background: #1b2d37; border: 1px solid #374e59; border-radius: 7px; }
QFrame#panel QLabel { background: transparent; }
QLabel#title { font-size: 24px; font-weight: bold; }
QLabel#muted { color: #a9c0ce; }
QComboBox, QListWidget, QPushButton {
    background: #243a46; border: 1px solid #4a636f; border-radius: 4px; padding: 6px;
}
QPushButton:checked { background: #386a7e; }
QPushButton:hover { background: #345464; }
QPushButton:disabled { color: #839ba8; }
QListWidget::item { padding: 6px; }
QListWidget::item:selected { background: #386a7e; }
"""


class RoadView(QGraphicsView):
    clicked = pyqtSignal(float, float)
    hovered = pyqtSignal(str)

    def __init__(self, calibration):
        super().__init__()
        self.calibration = calibration
        scene = QGraphicsScene(self)
        self.setScene(scene)
        image = QPixmap(str(calibration.image))
        if image.isNull() or (image.width(), image.height()) != (
            calibration.width, calibration.height,
        ):
            raise ValueError('Map image does not match its calibration.')
        item = scene.addPixmap(image)
        item.setTransformationMode(Qt.SmoothTransformation)
        scene.setSceneRect(item.boundingRect().adjusted(-16, -16, 16, 16))
        self.setBackgroundBrush(QColor('#0c171d'))
        self.setRenderHint(QPainter.Antialiasing)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setMouseTracking(True)
        self.pan = None
        self.fitting = True

    def fit_map(self):
        self.fitInView(self.sceneRect(), Qt.KeepAspectRatio)
        self.fitting = True

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.fitting:
            self.fit_map()

    def zoom(self, factor):
        current = self.transform().m11()
        rect = self.sceneRect()
        minimum = min((self.viewport().width() - 4) / rect.width(),
                      (self.viewport().height() - 4) / rect.height())
        target = max(minimum, min(minimum * 65, current * factor))
        self.scale(target / current, target / current)
        self.fitting = target == minimum

    def wheelEvent(self, event):
        self.zoom(1.2 ** (event.angleDelta().y() / 120))
        event.accept()

    def mousePressEvent(self, event):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self.pan = event.pos()
            self.setCursor(Qt.ClosedHandCursor)
        elif event.button() == Qt.LeftButton:
            point = self.mapToScene(event.pos())
            self.clicked.emit(*self.calibration.pixel_to_world(point.x(), point.y()))
        else:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.pan is not None:
            delta = event.pos() - self.pan
            for bar, offset in ((self.horizontalScrollBar(), delta.x()),
                                (self.verticalScrollBar(), delta.y())):
                bar.setValue(bar.value() - offset)
            self.pan = event.pos()
        point = self.mapToScene(event.pos())
        x, y = self.calibration.pixel_to_world(point.x(), point.y())
        self.hovered.emit(f'X {x:.2f} m   Y {y:.2f} m')

    def mouseReleaseEvent(self, event):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self.pan = None
            self.unsetCursor()
        else:
            super().mouseReleaseEvent(event)

    def point(self, xy):
        return QPointF(*self.calibration.world_to_pixel(*xy))

    def plot(self, geometry, color, opacity=0, width=2):
        path = QPainterPath()
        path.setFillRule(Qt.OddEvenFill)
        for polygon in parts(geometry, 'Polygon'):
            for ring in (polygon.exterior, *polygon.interiors):
                path.moveTo(self.point(ring.coords[0]))
                for xy in list(ring.coords)[1:]:
                    path.lineTo(self.point(xy))
                path.closeSubpath()
        for line in parts(geometry, 'LineString'):
            path.moveTo(self.point(line.coords[0]))
            for xy in list(line.coords)[1:]:
                path.lineTo(self.point(xy))
        pen = QPen(QColor(color), width)
        pen.setCosmetic(True)
        fill = QColor(color)
        fill.setAlpha(opacity)
        return self.scene().addPath(path, pen, fill)

    def label(self, xy, text, color):
        item = self.scene().addSimpleText(text)
        item.setBrush(QColor(color))
        item.setFlag(QGraphicsItem.ItemIgnoresTransformations)
        item.setPos(self.point(xy))
        return item


class LaneEditor(QMainWindow):
    def __init__(self, calibration, document):
        super().__init__()
        self.document = document
        self.first_point = None
        self.junction = None
        pending = document.pending or {}
        self.mode = 'polygon' if 'vertices' in pending else 'two_cuts'
        self.second_cut = pending.get('second_cut')
        self.candidates = []
        if self.second_cut:
            self.candidates = enclosed_sections(
                document.surfaces[pending['surface']], pending['cut'], self.second_cut)
        self.overlays = []
        self.setWindowTitle('Baylands · Road Section Editor')
        self.resize(1210, 770)
        self.setMinimumSize(900, 590)
        self.setStyleSheet(STYLE)
        root = QWidget()
        self.setCentralWidget(root)
        page = QVBoxLayout(root)
        page.setContentsMargins(16, 12, 16, 12)
        page.addWidget(QLabel('Baylands Road Section Editor', objectName='title'))
        body = QHBoxLayout()
        page.addLayout(body, 1)
        self.view = RoadView(calibration)
        self.view.clicked.connect(self.pick)
        body.addWidget(self.view, 1)
        panel = QFrame(objectName='panel')
        panel.setFixedWidth(305)
        body.addWidget(panel)
        side = QVBoxLayout(panel)
        side.setContentsMargins(13, 13, 13, 13)
        modes = QHBoxLayout()
        self.mode_buttons = QButtonGroup(self)
        for index, (label, mode) in enumerate((
            ('Trunk cuts', 'two_cuts'), ('Trunk polygon', 'polygon'), ('Junction', 'junction'),
        )):
            button = QPushButton(label, checkable=True)
            button.clicked.connect(lambda checked, value=mode: self.change_mode(value))
            self.mode_buttons.addButton(button, index)
            button.setChecked(mode == self.mode)
            modes.addWidget(button)
        side.addLayout(modes)
        side.addWidget(QLabel('Selectable surface'))
        self.surface = QComboBox()
        for name, (label, _) in SURFACES.items():
            self.surface.addItem(label, name)
        if document.pending:
            self.surface.setCurrentIndex(self.surface.findData(document.pending['surface']))
        side.addWidget(self.surface)
        self.surface.currentIndexChanged.connect(self.change_surface)
        self.combined = QCheckBox('Combine connected surfaces')
        self.combined.toggled.connect(self.change_surface)
        side.addWidget(self.combined)
        self.instructions = QLabel(wordWrap=True)
        side.addWidget(self.instructions)
        self.hint = QLabel(wordWrap=True, objectName='muted')
        side.addWidget(self.hint)
        self.close_polygon = self.button('Close & save polygon', self.finish_polygon)
        side.addWidget(self.close_polygon)
        self.save_junction = self.button('Save junction', self.finish_junction)
        side.addWidget(self.save_junction)

        saved = QLabel('Saved sections')
        side.addWidget(saved)
        self.sections = QListWidget()
        self.sections.currentRowChanged.connect(self.redraw)
        side.addWidget(self.sections, 1)
        self.undo = self.button('Undo last step', self.undo_step)
        side.addWidget(self.undo)
        self.status = QLabel(wordWrap=True)
        self.status.setMinimumHeight(45)
        side.addWidget(self.status)
        path = QLabel(str(document.output), wordWrap=True, objectName='muted')
        path.setTextInteractionFlags(Qt.TextSelectableByMouse)
        side.addWidget(path)

        footer = QHBoxLayout()
        for label, action in (
            ('−', lambda: self.view.zoom(1 / 1.2)), ('+', lambda: self.view.zoom(1.2)),
            ('Fit map', self.view.fit_map),
        ):
            footer.addWidget(self.button(label, action))
        footer.addWidget(QLabel('Wheel to zoom · Middle or right drag to pan', objectName='muted'))
        footer.addStretch()
        cursor = QLabel(objectName='muted')
        self.view.hovered.connect(cursor.setText)
        footer.addWidget(cursor)
        page.addLayout(footer)
        QShortcut(QKeySequence.Undo, self, activated=self.undo_step)
        QShortcut(QKeySequence('Escape'), self, activated=self.cancel_draft)
        self.surface_items = {
            name: self.view.plot(geometry, SURFACES[name][1], 28, 1)
            for name, geometry in document.surfaces.items()
        }
        self.refresh_list()
        self.change_surface()
        QTimer.singleShot(0, self.view.fit_map)

    @staticmethod
    def button(label, callback):
        button = QPushButton(label)
        button.clicked.connect(callback)
        return button

    def change_mode(self, mode):
        if mode == self.mode:
            return
        if self.first_point or self.document.pending:
            self.status.setText('Finish the current draft or press Esc before switching modes.')
            self.mode_buttons.button(('two_cuts', 'polygon', 'junction').index(self.mode)).setChecked(True)
            return
        self.mode = mode
        self.status.clear()
        self.change_surface()

    def change_surface(self):
        self.first_point = None
        if self.junction is not None:
            self.junction = None
            self.status.clear()
        kind = self.surface.currentData()
        for name, item in self.surface_items.items():
            item.setVisible(name == kind or self.uses_combined_surfaces())
        self.redraw()

    def refresh_list(self):
        self.sections.blockSignals(True)
        self.sections.clear()
        for segment in self.document.segments:
            label = 'Junction' if segment.get('method') == 'junction' else SURFACES[segment['surface']][0]
            self.sections.addItem(f"{segment['id']}   {label}   {segment['area_m2']:.1f} m²")
        self.sections.blockSignals(False)

    def redraw(self):
        for item in self.overlays:
            self.view.scene().removeItem(item)
        self.overlays.clear()
        for i, entry in enumerate(self.document.segments):
            region = shape(entry['geometry'])
            selected = i == self.sections.currentRow()
            color = '#8bdcff' if entry.get('method') == 'junction' else '#95e7ac'
            self.overlays.append(self.view.plot(region, color, 100 if selected else 53,
                                                3 if selected else 1))
            self.overlays.append(self.view.label(
                region.representative_point().coords[0], entry['id'], '#ecffee'))
            if selected:
                for cut in entry['cuts']:
                    self.draw_cut(cut)
                self.draw_connections(entry.get('connections', []))
        if self.junction:
            _, region, connections = self.junction
            self.overlays.append(self.view.plot(region, '#8bdcff', 100, 3))
            self.draw_connections(connections)
        pending = self.document.pending
        vertices = pending.get('vertices', []) if pending else []
        if pending and 'cut' in pending:
            self.draw_cut(pending['cut'])
        if len(vertices) >= 2:
            self.overlays.append(self.view.plot(LineString(vertices), '#ffd077'))
        for index, vertex in enumerate(vertices, 1):
            self.overlays.append(self.view.label(vertex, f'● {index}', '#ffffff'))
        if self.second_cut:
            self.draw_cut(self.second_cut)
            for region in self.candidates:
                self.overlays.append(self.view.plot(region, '#ffd077', 85))
        if self.first_point:
            self.overlays.append(self.view.label(self.first_point, '●', '#ffffff'))
        cut_index = 2 if pending else 1
        point_index = 2 if self.first_point else 1
        self.instructions.setText(
            'Several sections share these cuts. Click the one to save.' if self.candidates else
            f'Cut {cut_index} of 2 · select point {point_index} of 2'
        )
        polygon_mode = self.mode == 'polygon'
        if polygon_mode:
            self.instructions.setText(f'Polygon · {len(vertices)} vertices')
        self.hint.setText(
            'Click vertices in order around the boundary, then close and save.'
            if polygon_mode else 'Pick both points inside the same strip. Each line extends to its two edges.'
        )
        self.close_polygon.setVisible(polygon_mode)
        self.close_polygon.setEnabled(len(vertices) >= 3)
        junction_mode = self.mode == 'junction'
        if junction_mode:
            label = 'Connected surfaces' if self.uses_combined_surfaces() else SURFACES[self.surface.currentData()][0]
            self.instructions.setText(f'{label} · click an unmarked junction between sections.')
            self.hint.setText('Check the highlighted area and shared edges before saving.')
        self.save_junction.setVisible(junction_mode)
        self.save_junction.setEnabled(self.junction is not None)
        self.combined.setVisible(junction_mode)
        self.surface.setEnabled(pending is None and not self.uses_combined_surfaces())
        self.undo.setEnabled(bool(self.junction or self.first_point or pending or self.document.segments))

    def draw_cut(self, cut):
        self.overlays.append(self.view.plot(LineString(cut['edge']), '#f9f8fa', width=3))

    def draw_connections(self, connections):
        for connection in connections:
            self.overlays.append(self.view.plot(shape(connection['boundary']), '#ffdf81', width=4))

    def uses_combined_surfaces(self):
        return self.mode == 'junction' and self.combined.isChecked()

    def junction_surface(self):
        return None if self.uses_combined_surfaces() else self.surface.currentData()

    def preview_junction(self, point):
        self.junction = None
        try:
            region, connections = self.document.junction_candidate(point, self.junction_surface())
            self.junction = point, region, connections
            ids = ', '.join(connection['section_id'] for connection in connections)
            self.status.setText(f'{region.area:.1f} m² · Adjacent sections: {ids}')
        except (ValueError, ShapelyError) as exc:
            self.status.setText(str(exc))
        self.redraw()

    def finish_junction(self):
        if self.junction is None:
            return
        try:
            self.show_saved(self.document.commit_junction(
                self.junction[0], self.junction_surface()))
        except (OSError, ValueError, ShapelyError) as exc:
            self.status.setText(str(exc))
        self.redraw()

    def pick(self, x, y):
        point = (x, y)
        if self.mode == 'junction':
            self.preview_junction(point)
            return
        kind = self.surface.currentData()
        surface = self.document.surfaces[kind]
        if not surface.covers(Point(point)):
            self.status.setText(f'Choose a point on the {SURFACES[kind][0].lower()}.')
            return
        try:
            if self.mode == 'polygon':
                vertices = (self.document.pending or {}).get('vertices', [])
                self.document.save(pending={'surface': kind, 'vertices': [*vertices, point]})
                self.status.clear()
            elif self.candidates:
                matches = [region for region in self.candidates if region.contains(Point(point))]
                if len(matches) == 1:
                    self.finish(self.second_cut, matches[0])
                else:
                    self.status.setText('Click inside one of the highlighted sections.')
            elif self.first_point is None:
                self.first_point = point
                self.status.clear()
            else:
                cut = cross_section(surface, self.first_point, point)
                self.first_point = None
                if self.document.pending is None:
                    self.document.save(pending={'surface': kind, 'cut': cut})
                    self.status.setText('First cut saved.')
                else:
                    regions = enclosed_sections(surface, self.document.pending['cut'], cut)
                    if len(regions) == 1:
                        self.finish(cut, regions[0])
                    else:
                        self.document.save(pending={**self.document.pending, 'second_cut': cut})
                        self.second_cut, self.candidates = cut, regions
                        self.status.setText('Click the highlighted section you want to keep.')
        except (OSError, ValueError, ShapelyError) as exc:
            self.status.setText(str(exc))
        self.redraw()

    def finish(self, cut, region):
        self.show_saved(self.document.commit(cut, region))

    def finish_polygon(self):
        try:
            self.show_saved(self.document.commit_polygon())
        except (OSError, ValueError, ShapelyError) as exc:
            self.status.setText(str(exc))
        self.redraw()

    def show_saved(self, entry):
        self.junction = None
        self.second_cut, self.candidates = None, []
        self.refresh_list()
        self.sections.setCurrentRow(len(self.document.segments) - 1)
        self.status.setText(f"Saved {entry['id']} · {entry['area_m2']:.1f} m²")

    def cancel_draft(self):
        try:
            if self.document.pending:
                self.document.save(pending=None)
        except OSError as exc:
            self.status.setText(str(exc))
            return
        self.junction = None
        self.first_point = self.second_cut = None
        self.candidates = []
        self.status.setText('Current draft cleared.')
        self.redraw()

    def undo_step(self):
        if self.junction:
            self.junction = None
        elif self.first_point:
            self.first_point = None
        elif self.candidates:
            try:
                pending = self.document.pending.copy()
                pending.pop('second_cut')
                self.document.save(pending=pending)
            except OSError as exc:
                self.status.setText(str(exc))
                return
            self.second_cut, self.candidates = None, []
        elif self.document.pending and self.mode == 'polygon':
            pending = self.document.pending
            vertices = pending['vertices'][:-1]
            try:
                self.document.save(pending={**pending, 'vertices': vertices} if vertices else None)
            except OSError as exc:
                self.status.setText(str(exc))
                return
        elif self.document.pending:
            self.cancel_draft()
            return
        elif self.document.segments:
            try:
                self.document.undo_last_section()
            except OSError as exc:
                self.status.setText(str(exc))
                return
            self.refresh_list()
        self.status.setText('Last step undone.')
        self.redraw()


def default_output(share):
    source = Path(__file__).resolve().parents[1]
    candidates = [source, *(parent / 'src' / 'nav_driver' for parent in share.parents)]
    for candidate in candidates:
        if (candidate / 'setup.py').is_file() and (candidate / 'map').is_dir():
            return candidate / 'map' / 'baylands_lanes.json'
    return share / 'map' / 'baylands_lanes.json'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='Defaults to nav_driver/map/baylands_lanes.json')
    args = parser.parse_args()
    app = QApplication([sys.argv[0]])
    share = Path(get_package_share_directory('nav_driver'))
    output = (args.output or default_output(share)).expanduser().resolve()
    lock = QLockFile(str(output) + '.lock')
    try:
        output.parent.mkdir(parents=True, exist_ok=True)
        if not lock.tryLock(0):
            raise ValueError(f'Another editor holds the lock, or the file is not writable:\n{output}')
        assets = share / 'map'
        document = LaneDocument(assets / 'baylands-surfaces.json', output)
        window = LaneEditor(BaylandsMap.read(assets / 'baylands-map.json'), document)
        window.show()
        return app.exec_()
    except (OSError, ValueError, KeyError, TypeError, ShapelyError) as exc:
        QMessageBox.critical(None, 'Cannot open Baylands editor', str(exc))
        return 1
    finally:
        lock.unlock()
