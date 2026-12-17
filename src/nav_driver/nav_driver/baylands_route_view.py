"""Choose, inspect and preview a single-Prius route on the Baylands map."""

import argparse
from bisect import bisect_right
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import sys
from time import monotonic
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QPointF, QProcess, QRectF, QTemporaryDir, Qt, QTimer
from PyQt5.QtGui import QColor, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication, QFileDialog, QGraphicsItem, QHBoxLayout, QLabel, QListWidget, QMainWindow,
    QMessageBox, QPushButton, QSlider, QVBoxLayout, QWidget,
)
from shapely.geometry import LineString
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .baylands_lane_editor import RoadView, STYLE, default_output
from .baylands_lanes import LaneDocument
from .baylands_route import BaylandsRouter
from .baylands_selection import BaylandsMap, FRAME, WorldPose
from .prius_autonomy import START_SERVICE, STATUS_TOPIC, STOP_SERVICE
from .prius_trajectory import TrajectoryError, build_trajectory


ACTION_NAMES = {
    'FOLLOW': 'Follow', 'STRAIGHT': 'Straight', 'TURN_LEFT': 'Turn left', 'TURN_RIGHT': 'Turn right',
    'U_TURN': 'U-turn', 'CHANGE_LANE_LEFT': 'Change lane left', 'CHANGE_LANE_RIGHT': 'Change lane right', 'STOP': 'Stop',
}


class RouteWindow(QMainWindow):
    def __init__(self, calibration, router):
        super().__init__()
        self.calibration = calibration
        self.router = router
        self.endpoints = {}
        self.active = 'start'
        self.route = None
        self.autonomous = False
        self.drive_context = None
        self.drive_request = None
        self.start_client = self.stop_client = self.status_subscription = None
        self.start_deadline = None
        self.overlays = []
        self.trajectory_marker = None
        self.trajectory_suggestion = None
        self.preview_time = 0
        self.temp = QTemporaryDir()
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.ForwardedChannels)
        self.process.started.connect(lambda: self.notice.setText('Starting Gazebo…'))
        self.process.errorOccurred.connect(lambda _: self.gazebo_finished(self.process.errorString()))
        self.process.finished.connect(self.gazebo_finished)
        self.timer = QTimer(self, interval=30)
        self.timer.timeout.connect(self.advance)
        self.drive_timer = QTimer(self, interval=100)
        self.drive_timer.timeout.connect(self.poll_drive)
        self.setWindowTitle('Baylands · Prius Route Planner')
        self.resize(1280, 800)
        self.setStyleSheet(STYLE)

        root = QWidget()
        self.setCentralWidget(root)
        layout = QHBoxLayout(root)
        self.view = RoadView(calibration)
        self.view.clicked.connect(self.pick)
        layout.addWidget(self.view, 1)
        panel = QWidget()
        panel.setFixedWidth(335)
        layout.addWidget(panel)
        side = QVBoxLayout(panel)
        side.addWidget(QLabel('Prius Route Planner', objectName='title'))
        for region in router.regions.values():
            self.view.plot(region, '#66868f', opacity=24, width=1)

        choices = QHBoxLayout()
        self.select_start = QPushButton('Set start', checkable=True)
        self.select_goal = QPushButton('Set goal', checkable=True)
        self.select_start.clicked.connect(lambda: self.select('start'))
        self.select_goal.clicked.connect(lambda: self.select('goal'))
        choices.addWidget(self.select_start)
        choices.addWidget(self.select_goal)
        side.addLayout(choices)
        self.coordinates = QLabel(wordWrap=True)
        side.addWidget(self.coordinates)

        map_tools = QHBoxLayout()
        for title, handler in (('Demo route', self.demo), ('Full map', self.view.fit_map), ('Fit route', self.focus_route)):
            button = QPushButton(title)
            button.clicked.connect(handler)
            map_tools.addWidget(button)
        side.addLayout(map_tools)
        self.summary = QLabel('Driving instructions')
        side.addWidget(self.summary)
        self.actions = QListWidget()
        self.actions.itemClicked.connect(self.seek_action)
        side.addWidget(self.actions, 1)

        preview = QHBoxLayout()
        self.play_button = QPushButton('Play')
        self.play_button.clicked.connect(self.toggle_playback)
        preview.addWidget(self.play_button)
        self.seek = QSlider(Qt.Horizontal)
        self.seek.valueChanged.connect(self.move_preview)
        preview.addWidget(self.seek, 1)
        side.addLayout(preview)

        outputs = QHBoxLayout()
        self.export_button = QPushButton('Export JSON')
        self.export_button.clicked.connect(self.export)
        self.launch_button = QPushButton('Open Gazebo')
        self.launch_button.clicked.connect(self.launch_gazebo)
        outputs.addWidget(self.export_button)
        outputs.addWidget(self.launch_button)
        side.addLayout(outputs)
        driving = QHBoxLayout()
        self.drive_button = QPushButton('Start autonomous drive')
        self.drive_button.clicked.connect(self.start_drive)
        self.stop_button = QPushButton('Stop')
        self.stop_button.clicked.connect(self.stop_drive)
        driving.addWidget(self.drive_button, 1)
        driving.addWidget(self.stop_button)
        side.addLayout(driving)
        self.drive_status = QLabel(wordWrap=True)
        self.drive_status.hide()
        side.addWidget(self.drive_status)
        self.notice = QLabel('Click a drivable area. Scroll to zoom or right-drag to pan.', wordWrap=True)
        side.addWidget(self.notice)
        self.select('start')
        self.refresh()

    def select(self, kind):
        self.active = kind
        self.select_start.setChecked(kind == 'start')
        self.select_goal.setChecked(kind == 'goal')

    def pick(self, x, y):
        if self.autonomous:
            self.notice.setText('Close Gazebo before changing the autonomous route.')
            return
        try:
            self.router.locate((x, y), start=self.active == 'start')
        except ValueError as exc:
            self.notice.setText(str(exc))
            return
        self.endpoints[self.active] = (x, y)
        if self.active == 'start':
            self.select('goal')
        self.refresh()

    def demo(self):
        if self.autonomous:
            self.notice.setText('Close Gazebo before changing the autonomous route.')
            return
        try:
            self.endpoints = {kind: tuple(self.router.regions[key].representative_point().coords[0])
                              for kind, key in (('start', 'L012'), ('goal', 'J071'))}
        except KeyError:
            self.notice.setText('This map lacks the sections used by the demo.')
            return
        self.select('goal')
        self.refresh()
        self.focus_route()

    def refresh(self):
        self.pause()
        self.clear_trajectory_marker()
        for item in self.overlays:
            self.view.scene().removeItem(item)
        self.overlays.clear()
        self.actions.clear()
        self.route = None
        labels = []
        for kind, name, color in (('start', 'Start', '#72efca'), ('goal', 'Goal', '#ffbf6c')):
            if kind not in self.endpoints:
                labels.append(f'{name} · Select on map')
                continue
            x, y = self.endpoints[kind]
            key = self.router.locate((x, y), start=kind == 'start')
            labels.append(f'{name} · {key}    ({x:.1f}, {y:.1f}) m')
            self.overlays.append(self.view.label((x, y), f'● {name}', color))
            self.overlays[-1].setZValue(3)
        self.coordinates.setText('\n'.join(labels))
        self.summary.setText('Driving instructions')
        self.notice.setText('Select a start and goal.')
        if len(self.endpoints) == 2:
            try:
                self.route = self.router.plan(self.endpoints['start'], self.endpoints['goal'])
            except ValueError as exc:
                self.notice.setText(str(exc))
        self.update_buttons()
        if self.route is None:
            return

        self.summary.setText(f'{self.route.distance_m:.1f} m · {len(self.route.steps)} instructions')
        if len(self.route.points) > 1:
            line = LineString(self.route.points)
            self.overlays.append(self.view.plot(line, '#102b33', width=8))
            self.overlays.append(self.view.plot(line, '#68ead0', width=4))
        for step in self.route.steps:
            name = ACTION_NAMES.get(step.action, step.action)
            destination = f' → {step.exit}' if step.exit else ''
            self.actions.addItem(f'{name}    {step.section}{destination}    · {step.distance_m:.0f} m')

        self.car = self.view.scene().addPolygon(
            QPolygonF([QPointF(11, 0), QPointF(-7, 6), QPointF(-4, 0), QPointF(-7, -6)]),
            QPen(QColor('#11242b'), 1.5), QColor('#fff4cb'),
        )
        self.car.setFlag(QGraphicsItem.ItemIgnoresTransformations)
        self.car.setZValue(4)
        self.overlays.append(self.car)
        self.distances = [0.0]
        for a, b in zip(self.route.points, self.route.points[1:]):
            self.distances.append(self.distances[-1] + math.dist(a, b))
        self.seek.blockSignals(True)
        self.seek.setRange(0, math.ceil(self.route.distance_m * 10))
        self.seek.setValue(0)
        self.seek.blockSignals(False)
        self.move_preview(0)
        self.notice.setText('Click an instruction to jump to it, or play the route preview.')

    def update_buttons(self):
        valid = self.route is not None
        moving = valid and len(self.route.points) > 1
        self.play_button.setEnabled(moving)
        self.seek.setEnabled(moving)
        self.export_button.setEnabled(valid)
        self.launch_button.setEnabled(moving or self.process.state() != QProcess.NotRunning)
        self.drive_button.setEnabled(moving and (self.autonomous or self.process.state() == QProcess.NotRunning))
        self.stop_button.setEnabled(self.autonomous)

    def focus_route(self):
        if self.route:
            xs, ys = zip(*self.route.points)
            bounds = QRectF(self.view.point((min(xs), max(ys))), self.view.point((max(xs), min(ys))))
            self.view.fitInView(bounds.adjusted(-45, -45, 45, 45), Qt.KeepAspectRatio)
            self.view.fitting = False

    def move_preview(self, value):
        if self.route is None:
            return
        distance = min(value / 10, self.route.distance_m)
        if value == self.seek.maximum():
            distance = self.route.distance_m
        points = self.route.points
        x, y = points[0]
        yaw = 0.0
        if len(points) > 1:
            i = max(0, min(len(points) - 2, bisect_right(self.distances, distance) - 1))
            a, b = points[i:i+2]
            f = min(1.0, (distance - self.distances[i]) / (self.distances[i + 1] - self.distances[i]))
            x, y = (a[j] + f * (b[j] - a[j]) for j in (0, 1))
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        self.car.setPos(self.view.point((x, y)))
        self.car.setRotation(-math.degrees(yaw))
        self.actions.setCurrentRow(bisect_right([s.distance_m for s in self.route.steps], distance) - 1)

    def seek_action(self, item):
        self.pause()
        row = self.actions.row(item)
        distance = self.route.steps[row].distance_m
        self.seek.setValue(math.ceil(distance * 10))
        self.view.centerOn(self.view.point(self.route.steps[row].points[0]))

    def pause(self):
        self.timer.stop()
        self.play_button.setText('Play')

    def toggle_playback(self):
        if self.timer.isActive():
            self.pause()
            return
        if self.seek.value() == self.seek.maximum():
            self.seek.setValue(0)
        self.preview_time = monotonic() - self.seek.value() / 100
        self.timer.start()
        self.play_button.setText('Pause')

    def advance(self):
        self.seek.setValue(int((monotonic() - self.preview_time) * 100))
        if self.seek.value() == self.seek.maximum():
            self.pause()

    def payload(self):
        x, y = self.route.points[0]
        yaw = self.calibration.spawn.yaw_rad
        if len(self.route.points) > 1:
            line = LineString(self.route.points)
            ahead = line.interpolate(min(2.0, line.length))
            yaw = math.atan2(ahead.y - y, ahead.x - x)
        spawn = WorldPose(x, y, self.calibration.spawn.z, yaw)
        return {
            'frame_id': FRAME, 'units': 'm', 'vehicle': 'prius',
            'spawn': asdict(spawn), 'goal': list(self.route.points[-1]),
            'distance_m': self.route.distance_m, 'points': self.route.points,
            'steps': [asdict(step) for step in self.route.steps],
        }

    def export(self):
        name, _ = QFileDialog.getSaveFileName(self, 'Export route and instructions', 'baylands_route.json', 'JSON (*.json)')
        if name:
            try:
                Path(name).write_text(json.dumps(self.payload(), indent=2) + '\n', encoding='utf-8')
                self.notice.setText(f'Saved {Path(name).name}')
            except OSError as exc:
                self.notice.setText(str(exc))

    def launch_gazebo(self):
        if self.process.state() != QProcess.NotRunning:
            self.process.terminate()
            return
        self.launch_route(self.payload())

    def launch_route(self, data, log_path=None):
        try:
            if not self.temp.isValid():
                raise OSError('Could not create the Gazebo route directory.')
            route_file = Path(self.temp.path()) / 'route.json'
            route_file.write_text(json.dumps(data), encoding='utf-8')
        except OSError as exc:
            self.notice.setText(str(exc))
            return False
        self.launch_button.setText('Close Gazebo')
        session = f'nav_prius_{uuid4().hex}'
        if log_path:
            self.start_client = self.drive_node.create_client(Trigger, f'/{session}{START_SERVICE}')
            self.stop_client = self.drive_node.create_client(Trigger, f'/{session}{STOP_SERVICE}')
            self.status_subscription = self.drive_node.create_subscription(
                String, f'/{session}{STATUS_TOPIC}', self.show_drive_status, 1,
            )
        self.process.start('ros2', [
            'launch', 'nav_driver', 'prius_route.launch.py',
            f'route_file:={route_file}', f'session:={session}',
            *([f'drive_log:={log_path}', 'autonomous:=true'] if log_path else []),
        ])
        self.update_buttons()
        return True

    def start_drive(self):
        if self.start_deadline is not None or self.drive_request is not None:
            return
        if self.process.state() != QProcess.NotRunning and not self.autonomous:
            self.notice.setText('Close the manual simulation before starting autonomous driving.')
            return
        if not self.autonomous:
            self.clear_trajectory_marker()
            try:
                trajectory = build_trajectory(self.router, self.route)
                data = self.payload()
                data['trajectory'] = trajectory
                data['spawn']['yaw_rad'] = trajectory[0][3]
                directory = Path(os.environ.get('ROS_LOG_DIR') or Path.home() / '.ros' / 'log')
                directory.mkdir(parents=True, exist_ok=True)
                log_path = directory.resolve() / f'prius-drive-{Path(self.temp.path()).name}.csv'
                if self.drive_context is None:
                    self.drive_context = Context()
                    rclpy.init(args=[], context=self.drive_context)
                    self.drive_node = rclpy.create_node('baylands_route_window', context=self.drive_context)
                    self.drive_executor = SingleThreadedExecutor(context=self.drive_context)
                    self.drive_executor.add_node(self.drive_node)
                self.autonomous = True
                if not self.launch_route(data, log_path):
                    self.autonomous = False
                    self.update_buttons()
                    return
                line = LineString([sample[1:3] for sample in trajectory])
                self.overlays.append(self.view.plot(line, '#ffbf6c', width=4))
                self.overlays[-1].setZValue(2)
                self.summary.setText(f'{trajectory[-1][0]:.1f} m · {len(self.route.steps)} instructions')
                self.notice.setToolTip(f'Driving log: {log_path}')
                self.drive_status.setText('Waiting for autonomous controller…')
                self.drive_status.show()
            except TrajectoryError as exc:
                self.trajectory_marker = self.view.label(exc.point, '● Trajectory limit', '#ff9b79')
                self.trajectory_marker.setZValue(5)
                if exc.suggestion is not None:
                    self.trajectory_suggestion = self.view.label(
                        exc.suggestion, '● Suggested point', '#72efca',
                    )
                    self.trajectory_suggestion.setZValue(5)
                self.view.centerOn(self.view.point(exc.point))
                self.notice.setText(str(exc))
                return
            except (OSError, ValueError) as exc:
                self.notice.setText(str(exc))
                return
        self.start_deadline = monotonic() + 45
        self.drive_timer.start()

    def clear_trajectory_marker(self):
        if self.trajectory_marker is not None:
            self.view.scene().removeItem(self.trajectory_marker)
            self.trajectory_marker = None
        if self.trajectory_suggestion is not None:
            self.view.scene().removeItem(self.trajectory_suggestion)
            self.trajectory_suggestion = None

    def poll_drive(self):
        self.drive_executor.spin_once(timeout_sec=0)
        if self.drive_request is not None and self.drive_request.done():
            response = self.drive_request.result()
            self.drive_request = None
            self.notice.setText(response.message)
            if response.success or response.message != 'Waiting for Gazebo ground truth.':
                self.start_deadline = None
        if self.start_deadline is not None:
            if monotonic() > self.start_deadline:
                self.start_deadline = None
                if self.drive_request is not None:
                    self.drive_request.cancel()
                    self.drive_request = None
                self.notice.setText('Gazebo driving service did not become ready.')
            elif self.drive_request is None and self.start_client.service_is_ready():
                self.drive_request = self.start_client.call_async(Trigger.Request())

    def show_drive_status(self, message):
        labels = {
            'ready': 'Ready', 'driving': 'Autonomous driving', 'arrived': 'Arrived and stopped',
            'tracking_error': 'Stopped · route deviation', 'feedback_timeout': 'Stopped · feedback timeout',
            'operator_stop': 'Stopped by operator',
        }
        self.drive_status.setText(labels.get(message.data, message.data))

    def stop_drive(self):
        self.start_deadline = None
        if self.drive_request is not None or not self.stop_client.service_is_ready():
            self.process.terminate()
            return
        self.drive_request = self.stop_client.call_async(Trigger.Request())
        self.drive_timer.start()

    def gazebo_finished(self, status, *_):
        self.autonomous = False
        self.drive_timer.stop()
        self.drive_status.hide()
        self.start_deadline = self.drive_request = None
        if self.start_client is not None:
            self.drive_node.destroy_client(self.start_client)
            self.drive_node.destroy_client(self.stop_client)
            self.drive_node.destroy_subscription(self.status_subscription)
            self.start_client = self.stop_client = self.status_subscription = None
        self.launch_button.setText('Open Gazebo')
        self.update_buttons()
        self.notice.setText('Gazebo closed.' if status == 0 else f'Gazebo exited ({status}). See the terminal output.')

    def closeEvent(self, event):
        if self.process.state() != QProcess.NotRunning:
            self.process.terminate()
            if not self.process.waitForFinished(5000):
                self.notice.setText('Gazebo is shutting down. Close this window once it has exited.')
                event.ignore()
                return
        if self.drive_context is not None:
            self.drive_executor.shutdown()
            self.drive_node.destroy_node()
            self.drive_context.try_shutdown()
        super().closeEvent(event)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, help='Use a different Baylands annotations file')
    args = parser.parse_args()
    app = QApplication([sys.argv[0]])
    share = Path(get_package_share_directory('nav_driver'))
    try:
        map_path = args.map or default_output(share)
        if not map_path.is_file():
            raise ValueError(f'Could not find the annotated map {map_path}')
        assets = share / 'map'
        router = BaylandsRouter(LaneDocument(assets / 'baylands-surfaces.json', map_path))
        window = RouteWindow(BaylandsMap.read(assets / 'baylands-map.json'), router)
        window.show()
        return app.exec_()
    except (OSError, ValueError, KeyError, TypeError) as exc:
        QMessageBox.critical(None, 'Could not open Baylands Route Planner', str(exc))
        return 1
