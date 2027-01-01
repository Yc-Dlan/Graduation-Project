"""Select island route endpoints and inspect the result on an interactive map."""

import argparse
from html import escape
import json
from math import atan2, degrees
import os
from pathlib import Path
import sys
from tempfile import mkdtemp

from PyQt5.QtCore import QPointF, QProcess, QRectF, QTimer, QUrl, Qt, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QFont, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFileDialog, QFormLayout, QHBoxLayout, QLabel,
    QMainWindow, QMenu, QMessageBox, QPushButton, QRadioButton, QSplitter,
    QTreeWidget, QTreeWidgetItem, QVBoxLayout, QWidget,
)
from shapely.geometry import LineString, Point, shape

from .island_geometry import lane_gate
from .island_route import load_planner
from .island_turn_review import MOVES, RoadMap


PICKABLE = {'lane', 'side_road_section', 'junction', 'parking'}
ROUTE, START, GOAL = '#075cce', '#087e60', '#b63330'


def simulation_log_root():
    cwd = Path.cwd()
    for directory in (cwd, *cwd.parents, *Path(__file__).resolve().parents):
        if (directory / 'src/nav_driver/package.xml').is_file():
            return directory / 'log/island-drive'
    ros_home = Path(os.environ.get('ROS_HOME', str(Path.home() / '.ros'))).expanduser()
    ros_log = os.environ.get('ROS_LOG_DIR')
    return ((Path(ros_log).expanduser() if ros_log else ros_home / 'log') / 'island-drive').resolve()


def map_bounds(geometries, padding):
    xmin, ymin, xmax, ymax = zip(*(g.bounds for g in geometries))
    return QRectF(QPointF(min(xmin)-padding, -max(ymax)-padding),
                  QPointF(max(xmax)+padding, -min(ymin)+padding))


class SelectableMap(RoadMap):
    picked = pyqtSignal(str)
    missed = pyqtSignal()

    def __init__(self, features):
        super().__init__(features)
        self.pickable = {key: geo for key, (props, geo) in features.items()
                         if props['kind'] in PICKABLE}
        self.full_bounds = map_bounds(self.pickable.values(), 10)
        self.setSceneRect(self.full_bounds.adjusted(-20, -20, 20, 20))
        self.bounds = self.full_bounds
        self.pan_origin = None
        self.selection_enabled = True
        for key, (props, geo) in features.items():
            if props['kind'] == 'parking':
                item = self.scene().addSimpleText(key, QFont('', 11, QFont.Bold))
                item.setBrush(QColor('#344662'))
                item.setFlag(item.ItemIgnoresTransformations)
                item.setPos(*self.scene_xy(geo.representative_point().coords[0]))
                item.setZValue(1)

    def mousePressEvent(self, event):
        if event.button() == Qt.MiddleButton:
            self.pan_origin = event.pos()
            self.viewport().setCursor(Qt.ClosedHandCursor)
            return
        if event.button() != Qt.LeftButton:
            super().mousePressEvent(event)
            return
        if not self.selection_enabled:
            return
        xy = self.mapToScene(event.pos())
        point = Point(xy.x(), -xy.y())
        for ident, geometry in self.pickable.items():
            if geometry.covers(point):
                self.choose(ident, event.globalPos())
                return
        self.missed.emit()

    def mouseMoveEvent(self, event):
        if self.pan_origin is None:
            super().mouseMoveEvent(event)
            return
        delta = event.pos()-self.pan_origin
        self.pan_origin = event.pos()
        for bar, shift in ((self.horizontalScrollBar(), delta.x()), (self.verticalScrollBar(), delta.y())):
            bar.setValue(bar.value()-shift)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MiddleButton:
            self.pan_origin = None
            self.viewport().unsetCursor()
            return
        super().mouseReleaseEvent(event)

    def choose(self, ident, global_pos):
        props = self.features[ident][0]
        if props['kind'] != 'side_road_section':
            self.picked.emit(ident)
            return
        menu = QMenu(self)
        points = props['reference_axis_xy_m']
        for direction in props['allowed_axis_directions']:
            name = 'Forward (+1)' if direction == 1 else 'Reverse (−1)'
            src, dst = (points[0], points[-1]) if direction == 1 else (points[-1], points[0])
            dx, dy = dst[0]-src[0], dst[1]-src[1]
            bearing = ('east' if dx > 0 else 'west') if abs(dx) > abs(dy) else ('north' if dy > 0 else 'south')
            menu.addAction(f'{name}  ·  {bearing}').setData(f'{ident}:{direction:+d}')
        action = menu.exec_(global_pos)
        if action is not None:
            self.picked.emit(action.data())

    def reset_view(self):
        self.bounds = self.full_bounds
        self.fit_selection()

    def show_route(self, selections, route=None):
        self.clear_overlay()
        lanes = route['lanes'] if route else []
        areas = set()
        highlighted = {lane['id'] for lane in lanes}
        for ident in highlighted:
            self.track(self.draw(self.features[ident][1], ROUTE, ROUTE, .9))
        for lane in lanes:
            self.draw_direction(lane)
        for move in route['actions'] if route else ():
            ident = move['junction']
            a = lane_gate(self.features, ident, 'incoming', move['incoming'])
            b = lane_gate(self.features, ident, 'outgoing', move['outgoing'])
            pen = QPen(QColor(ROUTE), 3, Qt.DashLine)
            pen.setCosmetic(True)
            self.track(self.scene().addLine(*self.scene_xy(a), *self.scene_xy(b), pen))
            if ident not in areas:
                areas.add(ident)
                self.label(ident, self.features[ident][0]['center_xy_m'], '#263b54')

        for (ident, feature_id), name, color, index, role in zip(
            selections, ('Start', 'Goal'), (START, GOAL), (0, -1), ('outgoing', 'incoming')
        ):
            if not ident:
                continue
            props, geo = self.features[feature_id]
            xy = tuple(geo.representative_point().coords[0])
            if lanes and 'approaches' in props:
                xy = lane_gate(self.features, feature_id, role, lanes[index])
            self.draw_pin(f'{name}  {ident}', xy, color)
            areas.add(feature_id)
        return [self.features[key][1] for key in areas | highlighted]

    def draw_direction(self, lane):
        props, geo = self.features[lane['id']]
        section = props['parent'] if props['kind'] == 'lane' else lane['id']
        axis = LineString(self.features[section][0]['reference_axis_xy_m'])
        center = geo.representative_point()
        s = axis.project(center)
        a, b = axis.interpolate(max(0, s-1)), axis.interpolate(s+1)
        dx, dy = (b.x-a.x)*lane['axis_direction'], (b.y-a.y)*lane['axis_direction']
        polygon = QPolygonF([QPointF(x, y) for x, y in (
            (-8, -1), (1, -1), (1, -4), (8, 0), (1, 4), (1, 1), (-8, 1),
        )])
        arrow = self.track(self.scene().addPolygon(polygon, QPen(Qt.NoPen), QBrush(Qt.white)))
        arrow.setFlag(arrow.ItemIgnoresTransformations)
        arrow.setPos(*self.scene_xy(center.coords[0]))
        arrow.setRotation(degrees(atan2(-dy, dx)))

    def draw_pin(self, text, xy, color):
        pen = QPen(QColor('white'), 1.5)
        pin = self.track(self.scene().addEllipse(-5, -5, 10, 10, pen, QBrush(QColor(color))))
        pin.setFlag(pin.ItemIgnoresTransformations)
        pin.setPos(*self.scene_xy(xy))
        label = self.track(self.scene().addSimpleText('   '+text, QFont('', 10, QFont.Bold)))
        label.setBrush(QColor(color))
        label.setFlag(label.ItemIgnoresTransformations)
        label.setPos(*self.scene_xy(xy))
        label.setZValue(3)


class RouteWindow(QMainWindow):
    def __init__(self, data, planner, *, map_file=None, review_file=None):
        super().__init__()
        self.setWindowTitle('Island V0.6 · Route planner')
        self.resize(1240, 780)
        self.planner = planner
        self.map_file, self.review_file = map_file, review_file
        self.route = None
        self.route_geometry = []
        self.closing = False
        self.stopping = False
        self.sim_output = b''
        self.simulation = QProcess(self)
        self.simulation.setProcessChannelMode(QProcess.MergedChannels)
        self.simulation.started.connect(self.simulation_started)
        self.simulation.readyReadStandardOutput.connect(self.read_simulation_output)
        self.simulation.finished.connect(self.simulation_finished)
        self.simulation.errorOccurred.connect(self.simulation_error)
        features = {f['id']: (f['properties'], shape(f['geometry'])) for f in data['features']}
        self.map = SelectableMap(features)
        self.map.picked.connect(self.pick)
        self.map.missed.connect(lambda: self.status.setText('Select a lane, road section, junction or parking area.'))

        pane = QWidget()
        sidebar = QVBoxLayout(pane)
        title = QLabel('Plan a route')
        title.setStyleSheet('font-size: 22px; font-weight: bold; color: #233951')
        sidebar.addWidget(title)

        mode_layout = QHBoxLayout()
        self.pick_start = QRadioButton('Pick start')
        self.pick_goal = QRadioButton('Pick goal')
        self.pick_start.setChecked(True)
        mode_layout.addWidget(self.pick_start)
        mode_layout.addWidget(self.pick_goal)
        sidebar.addLayout(mode_layout)

        form = QFormLayout()
        self.start, self.goal = QComboBox(), QComboBox()
        for label, combo in (('Start', self.start), ('Goal', self.goal)):
            combo.addItem('Select on the map or choose an ID', ('', ''))
            for ident, (props, _) in sorted(features.items()):
                if props['kind'] not in PICKABLE:
                    continue
                if props['kind'] == 'side_road_section':
                    for direction in props['allowed_axis_directions']:
                        directed = f'{ident}:{direction:+d}'
                        combo.addItem(directed, (directed, ident))
                else:
                    combo.addItem(ident, (ident, ident))
            combo.currentIndexChanged.connect(self.selection_changed)
            form.addRow(label, combo)
        self.algorithm = QComboBox()
        self.algorithm.addItem('Dijkstra', 'dijkstra')
        self.algorithm.addItem('A*', 'astar')
        self.algorithm.currentIndexChanged.connect(self.selection_changed)
        form.addRow('Algorithm', self.algorithm)
        self.trajectory_method = QComboBox()
        self.trajectory_method.addItem('Centerline anchors', 'quintic_centerline')
        self.trajectory_method.addItem('Tangent-circle anchors', 'quintic_fillet')
        form.addRow('Trajectory', self.trajectory_method)
        sidebar.addLayout(form)

        actions = QHBoxLayout()
        self.generate = QPushButton('Generate route')
        self.generate.setStyleSheet('padding: 6px 10px; font-weight: bold')
        self.generate.clicked.connect(self.plan)
        self.full_view = QPushButton('Full map')
        self.full_view.clicked.connect(self.map.reset_view)
        self.zoom_route = QPushButton('Fit route')
        self.zoom_route.clicked.connect(self.fit_route)
        for button in (self.generate, self.full_view, self.zoom_route):
            actions.addWidget(button)
        sidebar.addLayout(actions)
        self.status = QLabel(wordWrap=True)
        sidebar.addWidget(self.status)
        self.turns = QTreeWidget()
        self.turns.setRootIsDecorated(False)
        self.turns.setAlternatingRowColors(True)
        self.turns.setHeaderLabels(['Junction', 'Action', 'Exit lane'])
        self.turns.setColumnWidth(0, 78)
        self.turns.setColumnWidth(1, 110)
        sidebar.addWidget(self.turns, 1)
        self.export = QPushButton('Save route JSON…')
        self.export.clicked.connect(self.save)
        sidebar.addWidget(self.export)
        simulation_actions = QHBoxLayout()
        self.simulate = QPushButton('Run simulation')
        self.simulate.clicked.connect(self.toggle_simulation)
        simulation_actions.addWidget(self.simulate)
        self.show_gazebo = QCheckBox('Show Gazebo')
        self.show_gazebo.setChecked(True)
        simulation_actions.addWidget(self.show_gazebo)
        sidebar.addLayout(simulation_actions)
        self.sim_status = QLabel(wordWrap=True)
        self.sim_status.setTextFormat(Qt.PlainText)
        sidebar.addWidget(self.sim_status)
        self.run_link = QLabel()
        self.run_link.setOpenExternalLinks(True)
        sidebar.addWidget(self.run_link)
        usage = QLabel('Scroll to zoom · Middle-drag to pan', wordWrap=True)
        usage.setStyleSheet('color: #53687a')
        sidebar.addWidget(usage)

        splitter = QSplitter()
        splitter.addWidget(self.map)
        splitter.addWidget(pane)
        splitter.setSizes([885, 355])
        splitter.setStretchFactor(0, 1)
        self.setCentralWidget(splitter)
        self.selection_changed()

    def selections(self):
        return self.start.currentData(), self.goal.currentData()

    def pick(self, ident):
        start = self.pick_start.isChecked()
        combo = self.start if start else self.goal
        for index in range(combo.count()):
            if combo.itemData(index)[0] == ident:
                combo.setCurrentIndex(index)
                break
        if start:
            self.pick_goal.setChecked(True)

    def selection_changed(self):
        self.route = None
        self.route_geometry = []
        self.turns.clear()
        selections = self.selections()
        self.map.show_route(selections)
        ready = all(ident for ident, _ in selections)
        self.generate.setEnabled(ready)
        self.simulate.setEnabled(ready)
        self.export.setEnabled(False)
        self.zoom_route.setEnabled(False)
        self.status.setText('Ready to generate.' if ready else 'Choose a start and goal.')
        self.sim_status.clear()

    def plan(self):
        start, goal = (ident for ident, _ in self.selections())
        try:
            self.route = self.planner.plan(start, goal, algorithm=self.algorithm.currentData())
        except ValueError:
            self.status.setText(f'No permitted route from {start} to {goal}.')
            return
        self.route_geometry = self.map.show_route(self.selections(), self.route)
        self.turns.clear()
        for move in self.route['actions']:
            out = move['outgoing']
            self.turns.addTopLevelItem(QTreeWidgetItem([
                move['junction'], MOVES.get(move['action'], move['action']),
                f"{out['id']} ({out['axis_direction']:+d})",
            ]))
        self.status.setText(f"{self.route['road_distance_m']:.1f} m along roads · "
                            f"{len(self.route['lanes'])} sections · {len(self.route['actions'])} junction actions")
        self.export.setEnabled(True)
        self.zoom_route.setEnabled(True)
        self.fit_route()

    def fit_route(self):
        if self.route_geometry:
            self.map.bounds = map_bounds(self.route_geometry, 9)
            self.map.fit_selection()

    def toggle_simulation(self):
        if self.simulation.state() != QProcess.NotRunning:
            self.stop_simulation()
            return
        if self.route is None:
            self.plan()
        if self.route is None:
            return
        if not self.route['lanes']:
            self.sim_status.setText('Choose a route with distinct start and goal positions.')
            return
        try:
            root = simulation_log_root()
            root.mkdir(parents=True, exist_ok=True)
            directory = Path(mkdtemp(prefix='qt-route-', dir=root))
            route_file = directory / 'route.json'
            route_file.write_text(json.dumps(self.route, ensure_ascii=False, indent=2)+'\n',
                                  encoding='utf-8')
        except OSError as exc:
            self.sim_status.setText(f'Cannot save simulation files: {exc}')
            return
        args = ['-m', 'nav_driver.island_route_simulation', str(route_file), '--run-dir', str(directory),
                '--method', self.trajectory_method.currentData()]
        for flag, value in (('--map', self.map_file), ('--reviews', self.review_file)):
            if value is not None:
                args.extend((flag, str(value)))
        if not self.show_gazebo.isChecked():
            args.append('--headless')
        url = QUrl.fromLocalFile(str(directory)).toString(QUrl.FullyEncoded)
        self.run_link.setText(f'<a href="{escape(url)}">Open run files</a>')
        self.sim_output = b''
        self.stopping = False
        self.set_simulation_active(True)
        self.sim_status.setText('Preparing simulation…')
        self.simulation.start(sys.executable, args)

    def stop_simulation(self):
        self.stopping = True
        self.sim_status.setText('Stopping simulation…')
        self.simulate.setEnabled(False)
        if self.simulation.state() == QProcess.Running:
            self.simulation.terminate()

    def simulation_started(self):
        if self.stopping:
            self.simulation.terminate()

    def set_simulation_active(self, active):
        self.map.selection_enabled = not active
        for widget in (self.start, self.goal, self.pick_start, self.pick_goal, self.algorithm,
                       self.trajectory_method, self.generate, self.show_gazebo):
            widget.setEnabled(not active)
        self.simulate.setEnabled(True)
        self.simulate.setText('Stop simulation' if active else 'Run simulation')

    def read_simulation_output(self):
        self.sim_output += bytes(self.simulation.readAllStandardOutput())
        lines = self.sim_output.split(b'\n')
        self.sim_output = lines.pop()
        if lines:
            self.sim_status.setText(lines[-1].decode('utf-8', errors='replace').strip())

    def simulation_finished(self, exit_code, _status):
        self.read_simulation_output()
        if self.sim_output:
            self.sim_status.setText(self.sim_output.decode('utf-8', errors='replace').strip())
        if self.stopping:
            self.sim_status.setText('Simulation stopped.')
        elif exit_code and not self.sim_status.text().startswith('Simulation failed:'):
            self.sim_status.setText(f'Simulation exited with code {exit_code}. See run files.')
        self.set_simulation_active(False)
        if self.closing:
            QTimer.singleShot(0, self.close)

    def simulation_error(self, error):
        if error == QProcess.FailedToStart:
            self.sim_status.setText(f'Cannot start simulation: {self.simulation.errorString()}')
            self.set_simulation_active(False)
            if self.closing:
                QTimer.singleShot(0, self.close)

    def closeEvent(self, event):
        if self.simulation.state() != QProcess.NotRunning:
            self.closing = True
            self.stop_simulation()
            event.ignore()
        else:
            super().closeEvent(event)

    def save(self):
        name, _ = QFileDialog.getSaveFileName(self, 'Save route', 'island_route.json', 'JSON (*.json)')
        if not name:
            return
        try:
            Path(name).write_text(json.dumps(self.route, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        except OSError as exc:
            QMessageBox.warning(self, 'Save failed', str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, help='Path to partitions.geojson')
    parser.add_argument('--reviews', type=Path, help='Path to turn-reviews.json')
    args = parser.parse_args()
    try:
        data, planner = load_planner(args.map, args.reviews)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')
    app = QApplication([sys.argv[0]])
    window = RouteWindow(data, planner, map_file=args.map, review_file=args.reviews)
    window.show()
    return app.exec_()


if __name__ == '__main__':
    raise SystemExit(main())
