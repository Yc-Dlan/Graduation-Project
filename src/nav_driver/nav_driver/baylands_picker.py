"""PyQt5 map editor for choosing Baylands spawn and goal poses."""

from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import shlex
import sys

from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QKeySequence, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QDoubleSpinBox, QFileDialog, QFormLayout, QFrame,
    QGraphicsScene, QGraphicsView, QHBoxLayout, QLabel, QMainWindow, QMessageBox,
    QPushButton, QShortcut, QVBoxLayout, QWidget,
)
import rclpy
from geometry_msgs.msg import PoseArray

from .baylands_selection import (
    FRAME, TOPIC, BaylandsMap, WorldPose, selection_message, selection_qos,
)


COLORS = {'spawn': '#63d9f6', 'goal': '#ffc578'}
STYLE = """
QMainWindow, QWidget#root { background: #101a21; color: #e5edf2; }
QLabel { color: #e5edf2; }
QLabel#muted { color: #a1b7c3; }
QLabel#title { font-size: 24px; font-weight: 650; }
QLabel#section { font-size: 15px; font-weight: 650; }
QFrame#inspector { background: #192730; border: 1px solid #30434d; border-radius: 8px; }
QPushButton { color: #e5edf2; background: #243640; border: 1px solid #3d535e;
              border-radius: 5px; padding: 7px 10px; min-height: 19px; }
QPushButton:hover { background: #334b58; }
QPushButton:checked { background: #274858; border-color: #63d9f6; }
QPushButton#publish { background: #63d9f6; color: #112631; font-weight: 650; }
QPushButton#publish:hover { background: #92eafe; }
QPushButton:disabled, QPushButton#publish:disabled { background: #263640; color: #8298a4; }
QDoubleSpinBox { color: #e5edf2; background: #101d24; border: 1px solid #405763;
                 border-radius: 4px; padding: 5px; min-width: 103px; }
QDoubleSpinBox:focus { border-color: #63d9f6; }
QGraphicsView { border: 1px solid #30434d; }
"""


class MapView(QGraphicsView):
    picked = pyqtSignal(str, float, float)
    selected = pyqtSignal(str)
    hovered = pyqtSignal(str)
    nudged = pyqtSignal(float, float)
    rotated = pyqtSignal(str, float)

    def __init__(self, calibration):
        super().__init__()
        self.calibration = calibration
        self.poses = {}
        self.active = 'spawn'
        self.dragging = None
        self.rotating = None
        self.pan_position = None
        self.fitted = True
        scene = QGraphicsScene(self)
        pixmap = QPixmap(str(calibration.image))
        if pixmap.isNull() or (pixmap.width(), pixmap.height()) != (
            calibration.width, calibration.height
        ):
            raise ValueError('Map image does not match its calibration')
        self.bounds = QRectF(0, 0, pixmap.width(), pixmap.height())
        scene.setSceneRect(self.bounds.adjusted(-16, -16, 16, 16))
        scene.addPixmap(pixmap).setTransformationMode(Qt.SmoothTransformation)
        self.setScene(scene)
        self.setBackgroundBrush(QColor('#0d171d'))
        self.setRenderHint(QPainter.Antialiasing)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)

    def fit_map(self):
        self.fitInView(self.sceneRect(), Qt.KeepAspectRatio)
        self.fitted = True

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.fitted:
            self.fit_map()

    def zoom(self, factor):
        scale = self.transform().m11()
        fit = min(self.viewport().width() / self.sceneRect().width(),
                  self.viewport().height() / self.sceneRect().height())
        target = min(max(scale * factor, fit), fit * 25)
        self.scale(target / scale, target / scale)
        self.fitted = math.isclose(target, fit)

    def wheelEvent(self, event):
        if event.angleDelta().y():
            self.zoom(1.2 ** (event.angleDelta().y() / 120))
        event.accept()

    def marker_at(self, pixel):
        hits = []
        for name, pose in self.poses.items():
            if pose is None:
                continue
            marker = self.mapFromScene(QPointF(*self.calibration.world_to_pixel(pose.x, pose.y)))
            distance = (pixel - marker).manhattanLength()
            if distance <= 18:
                hits.append((distance, name != self.active, name))
        return min(hits)[2] if hits else None

    def place(self, name, point):
        x, y = self.calibration.pixel_to_world(
            min(max(point.x(), 0), self.bounds.width()),
            min(max(point.y(), 0), self.bounds.height()),
        )
        self.picked.emit(name, x, y)

    def rotate_toward(self, name, point):
        pose = self.poses[name]
        delta = point - QPointF(*self.calibration.world_to_pixel(pose.x, pose.y))
        if delta.manhattanLength() * self.transform().m11() >= 3:
            self.rotated.emit(name, math.atan2(-delta.y(), delta.x()))

    def mousePressEvent(self, event):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self.pan_position = event.pos()
            self.setCursor(Qt.ClosedHandCursor)
            return
        if event.button() == Qt.LeftButton:
            self.setFocus()
            hit = self.marker_at(event.pos())
            point = self.mapToScene(event.pos())
            if hit is not None:
                self.selected.emit(hit)
                if event.modifiers() & Qt.ShiftModifier:
                    self.rotating = hit
                else:
                    self.dragging = hit
                    self.drag_offset = point - QPointF(*self.calibration.world_to_pixel(
                        self.poses[hit].x, self.poses[hit].y))
            elif self.bounds.contains(point):
                self.dragging = self.active
                self.drag_offset = QPointF()
                self.place(self.active, point)
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.pan_position is not None:
            delta = event.pos() - self.pan_position
            self.pan_position = event.pos()
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - delta.x())
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - delta.y())
        point = self.mapToScene(event.pos())
        if self.dragging is not None:
            self.place(self.dragging, point - self.drag_offset)
        if self.rotating is not None:
            self.rotate_toward(self.rotating, point)
        if self.bounds.contains(point):
            x, y = self.calibration.pixel_to_world(point.x(), point.y())
            self.hovered.emit(f'Cursor   X {x:.2f} m   Y {y:.2f} m')
        else:
            self.hovered.emit('')

    def mouseReleaseEvent(self, event):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self.pan_position = None
            self.unsetCursor()
        elif event.button() == Qt.LeftButton:
            if self.dragging is not None:
                self.place(self.dragging, self.mapToScene(event.pos()) - self.drag_offset)
            if self.rotating is not None:
                self.rotate_toward(self.rotating, self.mapToScene(event.pos()))
            self.dragging = None
            self.rotating = None
        else:
            super().mouseReleaseEvent(event)

    def keyPressEvent(self, event):
        offsets = {
            Qt.Key_Left: (-1, 0), Qt.Key_Right: (1, 0),
            Qt.Key_Up: (0, 1), Qt.Key_Down: (0, -1),
        }
        if event.key() in offsets:
            step = 1.0 if event.modifiers() & Qt.ShiftModifier else 0.1
            dx, dy = offsets[event.key()]
            self.nudged.emit(dx * step, dy * step)
        else:
            super().keyPressEvent(event)

    def drawForeground(self, painter, rect):
        scale = self.transform().m11()
        for name, pose in self.poses.items():
            if pose is None:
                continue
            point = QPointF(*self.calibration.world_to_pixel(pose.x, pose.y))
            painter.save()
            painter.translate(point)
            painter.scale(1 / scale, 1 / scale)
            color = QColor(COLORS[name])
            direction = QPointF(math.cos(pose.yaw_rad), -math.sin(pose.yaw_rad))
            normal = QPointF(-direction.y(), direction.x())
            tip = direction * 26
            painter.setPen(QPen(QColor('#14232b'), 6, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(QPointF(), tip)
            painter.setPen(QPen(color, 3, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(QPointF(), tip)
            for side in (-1, 1):
                painter.drawLine(tip, tip - direction * 7 + normal * (4 * side))
            painter.setPen(QPen(QColor('#14232b'), 2))
            painter.setBrush(color)
            radius = 8 if self.active == name else 6
            painter.drawEllipse(QPointF(), radius, radius)
            painter.setBrush(QColor('#14232b'))
            painter.setPen(Qt.NoPen)
            painter.drawRoundedRect(QRectF(13, 8, 58, 22), 5, 5)
            painter.setPen(color)
            painter.drawText(QRectF(13, 8, 58, 22), Qt.AlignCenter, name.title())
            painter.restore()


class PickerWindow(QMainWindow):
    def __init__(self, calibration, node):
        super().__init__()
        self.calibration = calibration
        self.node = node
        self.publisher = node.create_publisher(PoseArray, TOPIC, selection_qos())
        self.poses = {'spawn': calibration.spawn, 'goal': None}
        self.active = 'spawn'
        self.last_published = None
        self.setWindowTitle('Baylands · Pose Picker')
        self.resize(1150, 760)
        self.setMinimumSize(870, 580)
        self.setStyleSheet(STYLE)

        root = QWidget(objectName='root')
        self.setCentralWidget(root)
        page = QVBoxLayout(root)
        page.setContentsMargins(18, 15, 18, 14)
        page.setSpacing(12)

        header = QHBoxLayout()
        header.addWidget(QLabel('Baylands Pose Picker', objectName='title'))
        header.addStretch()
        page.addLayout(header)

        content = QHBoxLayout()
        page.addLayout(content, 1)
        self.map = MapView(calibration)
        content.addWidget(self.map, 1)
        self.map.picked.connect(self.place)
        self.map.selected.connect(self.select)
        self.map.nudged.connect(self.nudge)
        self.map.rotated.connect(self.rotate)

        side = QFrame(objectName='inspector')
        side.setFixedWidth(275)
        content.addWidget(side)
        panel = QVBoxLayout(side)
        panel.setContentsMargins(14, 14, 14, 14)
        panel.setSpacing(10)

        panel.addWidget(QLabel('Edit pose', objectName='section'))
        selectors = QHBoxLayout()
        group = QButtonGroup(self)
        self.buttons = {}
        for name, label in (('spawn', '1  Spawn'), ('goal', '2  Goal')):
            button = QPushButton(label, checkable=True)
            button.clicked.connect(lambda checked, value=name: self.select(value))
            group.addButton(button)
            selectors.addWidget(button)
            self.buttons[name] = button
        panel.addLayout(selectors)
        self.instructions = QLabel(wordWrap=True, objectName='muted')
        panel.addWidget(self.instructions)

        form = QFormLayout()
        form.setVerticalSpacing(8)
        self.fields = {}
        for key, label, lower, upper, decimals, step in (
            ('x', 'X  East (m)', calibration.xmin, calibration.xmax, 3, 0.1),
            ('y', 'Y  North (m)', calibration.ymin, calibration.ymax, 3, 0.1),
            ('z', 'Z  Height (m)', -1000, 1000, 3, 0.05),
            ('yaw', 'Yaw (°)', -180, 180, 4, 1),
        ):
            field = QDoubleSpinBox(objectName=key)
            field.setDecimals(decimals)
            field.setRange(lower, upper)
            field.setSingleStep(step)
            field.setKeyboardTracking(False)
            field.valueChanged.connect(lambda value, name=key: self.update_field(name, value))
            self.fields[key] = field
            form.addRow(label, field)
        panel.addLayout(form)
        hint = QLabel('Shift-drag a marker to aim. Arrow keys nudge 0.1 m, or 1 m with Shift. '
                      'Set Z from the road surface.',
                      wordWrap=True, objectName='muted')
        panel.addWidget(hint)
        panel.addStretch()

        self.publish_button = QPushButton('Publish spawn + goal', objectName='publish')
        self.publish_button.clicked.connect(self.publish)
        panel.addWidget(self.publish_button)
        panel.addWidget(self.button('Copy spawn launch command', self.copy_command))
        file_buttons = QHBoxLayout()
        file_buttons.addWidget(self.button('Open JSON', self.open_selection))
        self.save_button = self.button('Save JSON', self.save_selection)
        file_buttons.addWidget(self.save_button)
        panel.addLayout(file_buttons)
        self.status = QLabel(wordWrap=True, objectName='muted')
        panel.addWidget(self.status)

        footer = QHBoxLayout()
        footer.addWidget(self.button('−', lambda: self.map.zoom(1 / 1.2)))
        footer.addWidget(self.button('+', lambda: self.map.zoom(1.2)))
        footer.addWidget(self.button('Fit map', self.map.fit_map))
        footer.addWidget(QLabel('Scroll to zoom · Middle or right drag to pan', objectName='muted'))
        footer.addStretch()
        cursor = QLabel(objectName='muted')
        self.map.hovered.connect(cursor.setText)
        footer.addWidget(cursor)
        page.addLayout(footer)

        for key, action in (
            ('1', lambda: self.select('spawn')), ('2', lambda: self.select('goal')),
            ('F', self.map.fit_map),
        ):
            shortcut = QShortcut(QKeySequence(key), self.map)
            shortcut.setContext(Qt.WidgetShortcut)
            shortcut.activated.connect(action)
        self.refresh()
        QTimer.singleShot(0, self.map.fit_map)

    @staticmethod
    def button(text, action):
        button = QPushButton(text)
        button.clicked.connect(action)
        return button

    def select(self, name):
        self.active = name
        self.refresh()

    def place(self, name, x, y):
        pose = self.poses[name] or WorldPose(x, y, 0.0, 0.0)
        self.poses[name] = replace(pose, x=round(x, 3), y=round(y, 3))
        self.select(name)

    def nudge(self, dx, dy):
        pose = self.poses[self.active]
        if pose is not None:
            x = min(max(pose.x + dx, self.calibration.xmin), self.calibration.xmax)
            y = min(max(pose.y + dy, self.calibration.ymin), self.calibration.ymax)
            self.place(self.active, x, y)

    def rotate(self, name, yaw):
        self.poses[name] = replace(self.poses[name], yaw_rad=yaw)
        self.refresh()

    def update_field(self, name, value):
        pose = self.poses[self.active]
        if pose is None:
            return
        if name == 'yaw':
            pose = replace(pose, yaw_rad=math.radians(value))
        else:
            pose = replace(pose, **{name: value})
        self.poses[self.active] = pose
        self.refresh()

    def refresh(self):
        self.buttons[self.active].setChecked(True)
        self.map.active = self.active
        self.map.poses = self.poses
        self.map.viewport().update()
        pose = self.poses[self.active]
        values = (pose.x, pose.y, pose.z, math.degrees(pose.yaw_rad)) if pose else (0, 0, 0, 0)
        for field, value in zip(self.fields.values(), values):
            blocked = field.blockSignals(True)
            field.setEnabled(pose is not None)
            field.setValue(value)
            field.blockSignals(blocked)
        self.instructions.setText(
            'Click the map to place the goal.' if pose is None else
            'Click to place or drag the marker. Edit coordinates and heading below.'
        )
        complete = self.poses['goal'] is not None
        self.publish_button.setEnabled(complete)
        self.save_button.setEnabled(complete)
        if not complete:
            self.status.setText('Choose a goal to publish or save the pair.')
        elif self.last_published == self.poses:
            self.status.setText(f'Published to {TOPIC}')
        else:
            self.status.setText('Draft · ready to publish')

    def publish(self):
        self.publisher.publish(selection_message(
            self.poses['spawn'], self.poses['goal'], self.node.get_clock().now().to_msg()))
        self.last_published = self.poses.copy()
        self.refresh()

    def copy_command(self):
        pose_arg = shlex.quote(self.poses['spawn'].launch_argument())
        QApplication.clipboard().setText(
            f'ros2 launch nav_driver prius_baylands.launch.py prius_pose:={pose_arg}')
        self.status.setText('Spawn launch command copied.')

    def open_selection(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Open poses', '', 'JSON (*.json)')
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text())
            if data['version'] != 1 or data['frame_id'] != FRAME:
                raise ValueError('Expected a version 1 Baylands selection')
            poses = {}
            for name in self.poses:
                pose = WorldPose(**data[name])
                if not self.calibration.contains(pose) or not -1000 <= pose.z <= 1000:
                    raise ValueError(f'{name.title()} is outside the editable bounds')
                poses[name] = replace(pose, yaw_rad=math.remainder(pose.yaw_rad, math.tau))
            self.poses = poses
            self.refresh()
        except (OSError, ValueError, TypeError, KeyError) as exc:
            QMessageBox.warning(self, 'Cannot open selection', str(exc))

    def save_selection(self):
        path, _ = QFileDialog.getSaveFileName(self, 'Save poses', 'baylands-selection.json', 'JSON (*.json)')
        if not path:
            return
        try:
            data = {'version': 1, 'frame_id': FRAME}
            data.update({name: asdict(pose) for name, pose in self.poses.items()})
            Path(path).write_text(json.dumps(data, indent=2) + '\n')
            self.status.setText(f'Saved {Path(path).name}')
        except OSError as exc:
            QMessageBox.warning(self, 'Cannot save selection', str(exc))


def main():
    rclpy.init(args=sys.argv)
    node = None
    try:
        app = QApplication(rclpy.utilities.remove_ros_args(args=sys.argv))
        try:
            share = Path(get_package_share_directory('nav_driver'))
            calibration = BaylandsMap.read(share / 'map' / 'baylands-map.json')
            node = rclpy.create_node('baylands_picker')
            window = PickerWindow(calibration, node)
        except (OSError, ValueError, KeyError) as exc:
            QMessageBox.critical(None, 'Cannot open Baylands picker', str(exc))
            return 1
        window.show()
        return app.exec_()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
