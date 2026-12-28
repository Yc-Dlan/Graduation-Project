"""Review Island V0.6 junction movements and save explicit decisions."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile

from PyQt5.QtCore import QLockFile, QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication, QComboBox, QFormLayout, QGraphicsItem, QGraphicsScene, QGraphicsView,
    QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton,
    QSplitter, QTreeWidget, QTreeWidgetItem, QVBoxLayout, QWidget,
)
from shapely import get_parts
from shapely.geometry import LineString, shape

from .island_geometry import lane_gate
from .island_map import FRAME, movement_id, read_reviews

MOVES = {'straight': 'Straight', 'follow': 'Follow road', 'left': 'Left',
         'right': 'Right', 'u_turn': 'U-turn'}
SOURCE = {'unreviewed': 'Needs review', 'forbidden': 'Historical ban', 'auto_selected': 'Auto-selected'}
COLORS = {'grass': '#d8e5ce', 'lane': '#8fb9be', 'side_road_section': '#e5c581',
          'junction': '#b8a3cf', 'building': '#b66c50', 'parking': '#adb7c8'}
IN_COLOR, OUT_COLOR = '#087d65', '#bf481e'


def vehicle_heading(features, junction, movement, role):
    key = f'{role}_heading_deg'
    if key in movement:
        return movement[key]
    stream = movement[role]
    approaches = features[junction][0]['approaches']
    approach = next(a for a in approaches if stream in a[role])
    axis = LineString(features[approach['section']][0]['reference_axis_xy_m'])
    station = 0 if approach['end'] == 'start' else axis.length
    a = axis.interpolate(max(0, station-.16))
    b = axis.interpolate(min(axis.length, station+.16))
    return (math.degrees(math.atan2(b.y-a.y, b.x-a.x))
            + (180 if stream['axis_direction'] == -1 else 0)) % 360


def write_review(path, key, decision, fallback=None):
    path.parent.mkdir(parents=True, exist_ok=True)
    lock = QLockFile(str(path) + '.lock')
    if not lock.tryLock(250):
        raise OSError(f'Review file is busy: {path}')
    temporary = None
    try:
        data = read_reviews(path, fallback=fallback)
        if decision is None:
            data['decisions'].pop(key, None)
        else:
            data['decisions'][key] = decision
        with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as f:
            temporary = Path(f.name)
            json.dump(data, f, indent=2, ensure_ascii=False, sort_keys=True)
            f.write('\n')
        temporary.replace(path)
        return data['decisions']
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
        lock.unlock()


class RoadMap(QGraphicsView):
    def __init__(self, features):
        super().__init__(QGraphicsScene())
        self.features = features
        self.scene().setParent(self)
        self.setRenderHint(QPainter.Antialiasing)
        self.setBackgroundBrush(QColor('#e8f0f2'))
        self.setMinimumWidth(460)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.overlay, self.bounds = [], None
        for key, (props, geometry) in features.items():
            if props['kind'] in COLORS:
                self.draw(geometry, COLORS[props['kind']], '#738688', .55)

    def draw(self, geometry, fill, outline, width):
        path = QPainterPath()
        path.setFillRule(Qt.OddEvenFill)
        for polygon in get_parts(geometry):
            for ring in (polygon.exterior, *polygon.interiors):
                path.moveTo(*self.scene_xy(ring.coords[0]))
                for xy in list(ring.coords)[1:]:
                    path.lineTo(*self.scene_xy(xy))
                path.closeSubpath()
        pen = QPen(QColor(outline), width)
        pen.setCosmetic(True)
        return self.scene().addPath(path, pen, QColor(fill))

    @staticmethod
    def scene_xy(xy):
        return xy[0], -xy[1]

    def track(self, item):
        item.setZValue(2)
        self.overlay.append(item)
        return item

    def label(self, text, xy, color):
        item = self.track(self.scene().addSimpleText(text))
        item.setBrush(QColor(color))
        item.setFlag(QGraphicsItem.ItemIgnoresTransformations)
        item.setPos(*self.scene_xy(xy))

    def arrow(self, start, end, color):
        (ax, ay), (bx, by) = start, end
        dx, dy = bx-ax, by-ay
        length = math.hypot(dx, dy)
        if length < .03:
            return
        dx, dy = dx/length, dy/length
        pen = QPen(QColor(color), 3)
        pen.setCosmetic(True)
        self.track(self.scene().addLine(*self.scene_xy(start), *self.scene_xy(end), pen))
        size = min(1., length*.36)
        points = [end, (bx-size*(dx+dy*.48), by-size*(dy-dx*.48)),
                  (bx-size*(dx-dy*.48), by-size*(dy+dx*.48))]
        self.track(self.scene().addPolygon(QPolygonF([QPointF(*self.scene_xy(p)) for p in points]),
                                          QPen(Qt.NoPen), QColor(color)))

    def clear_overlay(self):
        for item in self.overlay:
            self.scene().removeItem(item)
        self.overlay.clear()

    def emphasize(self, junction, movement):
        self.clear_overlay()
        props, area = self.features[junction]
        self.track(self.draw(area, '#c5b1dc', '#654590', 2))
        center = props['center_xy_m']
        self.label(junction, center, '#402761')
        points = [center]
        for role, color in (('incoming', IN_COLOR), ('outgoing', OUT_COLOR)):
            stream = movement[role]
            surface = self.features[stream['id']][1]
            approach = next(a for a in props['approaches'] if stream in a[role])
            contact = lane_gate(self.features, junction, role, stream)
            axis = LineString(self.features[approach['section']][0]['reference_axis_xy_m'])
            step = min(3.2, axis.length*.65)
            heading = math.radians(vehicle_heading(self.features, junction, movement, role))
            sign = -1 if role == 'incoming' else 1
            target = (contact[0] + sign*step*math.cos(heading), contact[1] + sign*step*math.sin(heading))
            self.track(self.draw(surface, '#7dd9b7' if role == 'incoming' else '#ffb490', color, 2))
            a, b = target, contact
            self.arrow(a, b, color) if role == 'incoming' else self.arrow(b, a, color)
            self.label(('IN  ' if role == 'incoming' else 'OUT  ') + stream['id'], a, color)
            points.extend([a, b])
        xmin, ymin, xmax, ymax = area.bounds
        xs, ys = zip(*points)
        self.bounds = QRectF(QPointF(min(xmin, *xs)-7, -max(ymax, *ys)-7),
                             QPointF(max(xmax, *xs)+7, -min(ymin, *ys)+7))
        self.fit_selection()

    def fit_selection(self):
        if self.bounds is not None:
            self.fitInView(self.bounds, Qt.KeepAspectRatio)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.fit_selection()

    def wheelEvent(self, event):
        scale = 1.18 ** (event.angleDelta().y() / 120.)
        self.scale(scale, scale)


class ReviewWindow(QMainWindow):
    def __init__(self, data, review_path, review_fallback=None):
        super().__init__()
        self.setWindowTitle('Island V0.6 · Junction movement review')
        self.resize(1320, 790)
        if data.get('frame_id') != FRAME:
            raise ValueError('Expected an island_v06 map')
        self.review_path = review_path
        self.review_fallback = review_fallback
        self.decisions = read_reviews(review_path, fallback=review_fallback)['decisions']
        self.rows = {}
        features = {f['id']: (f['properties'], shape(f['geometry'])) for f in data['features']}
        for junction, (props, _) in features.items():
            for movement in props.get('movement_candidates', []):
                self.rows[movement_id(junction, movement)] = (junction, movement)
        self.key = None
        self.focus_junction = None
        self.map = RoadMap(features)

        pane = QWidget()
        controls = QVBoxLayout(pane)
        self.filter = QComboBox()
        self.filter.addItems(['Needs review + historical bans', 'Pending decisions',
                              'Historical bans', 'All movements', 'Current junction'])
        self.filter.currentIndexChanged.connect(self.populate)
        controls.addWidget(self.filter)
        self.count = QLabel()
        controls.addWidget(self.count)
        self.list = QTreeWidget()
        self.list.setHeaderLabels(['Junction', 'Entry → Exit', 'Heading Δ', 'Decision'])
        self.list.currentItemChanged.connect(self.choose)
        self.list.setColumnWidth(0, 75)
        self.list.setColumnWidth(1, 232)
        self.list.setColumnWidth(2, 85)
        controls.addWidget(self.list, 1)

        self.detail = QLabel(wordWrap=True)
        controls.addWidget(self.detail)
        form = QFormLayout()
        self.action = QComboBox()
        for key, label in MOVES.items():
            self.action.addItem(label, key)
        self.note = QLineEdit(placeholderText='Optional reason or yield condition')
        form.addRow('Action', self.action)
        form.addRow('Note', self.note)
        controls.addLayout(form)
        buttons = QHBoxLayout()
        self.save_buttons = []
        for text, value in (('Allow', 'allowed'), ('Forbid', 'forbidden'), ('Leave pending', 'unreviewed'),
                            ('Restore source', None)):
            button = QPushButton(text)
            button.clicked.connect(lambda _, decision=value: self.save(decision))
            buttons.addWidget(button)
            self.save_buttons.append(button)
        controls.addLayout(buttons)
        self.saved = QLabel(f'Decisions saved to {review_path.name}', wordWrap=True)
        self.saved.setToolTip(str(review_path))
        controls.addWidget(self.saved)
        splitter = QSplitter()
        splitter.addWidget(pane)
        splitter.addWidget(self.map)
        splitter.setSizes([545, 775])
        self.setCentralWidget(splitter)
        self.populate()

    def populate(self, _=None):
        selected = self.key
        focus = self.focus_junction
        entries = []
        mode = self.filter.currentIndex()
        self.list.clear()
        counts = Counter(m['status'] for _, m in self.rows.values())
        for key, (junction, movement) in self.rows.items():
            source = movement['status']
            decision = self.decisions.get(key, {})
            if mode == 0 and source == 'auto_selected':
                continue
            if mode == 1 and not (source != 'auto_selected' and not decision
                                   or decision.get('status') == 'unreviewed'):
                continue
            if mode == 2 and source != 'forbidden':
                continue
            if mode == 4 and junction != focus:
                continue
            status = decision.get('status', SOURCE[source])
            ids = f"{movement['incoming']['id']} → {movement['outgoing']['id']}"
            item = QTreeWidgetItem([junction, ids, f"{movement['heading_change_deg']:+.1f}°", status])
            item.setData(0, Qt.UserRole, key)
            self.list.addTopLevelItem(item)
            entries.append(item)
        self.count.setText(f"{counts['unreviewed']} need review · {counts['forbidden']} historical bans · "
                           f"{len(self.decisions)} saved")
        if entries:
            self.list.setCurrentItem(next((item for item in entries if item.data(0, Qt.UserRole) == selected), entries[0]))
        else:
            self.choose(None)

    def choose(self, item, _=None):
        self.key = item.data(0, Qt.UserRole) if item is not None else None
        for button in self.save_buttons:
            button.setEnabled(self.key is not None)
        if self.key is None:
            self.detail.setText('No movements in this filter.')
            return
        junction, movement = self.rows[self.key]
        self.focus_junction = junction
        decision = self.decisions.get(self.key, {})
        hint = movement['maneuver_hint']
        self.action.setCurrentIndex(self.action.findData(decision.get('action', hint)))
        self.note.setText(decision.get('note', ''))
        source = SOURCE[movement['status']]
        reason = movement.get('reason')
        heading_in = (90 - vehicle_heading(self.map.features, junction, movement, 'incoming')) % 360
        heading_out = (90 - vehicle_heading(self.map.features, junction, movement, 'outgoing')) % 360
        self.detail.setText(f"{junction} · {MOVES[hint]} · Δ {movement['heading_change_deg']:+.1f}° · {source}"
                            f'\nVehicle bearing {heading_in:.1f}° → {heading_out:.1f}° (north = 0°)'
                            + (f'\n{reason}' if reason else ''))
        self.map.emphasize(junction, movement)

    def save(self, status):
        if self.key is None:
            return
        junction, m = self.rows[self.key]
        decision = None if status is None else {
            'junction': junction, 'incoming': m['incoming'], 'outgoing': m['outgoing'],
            'status': status, 'action': self.action.currentData(), 'note': self.note.text().strip(),
        }
        try:
            self.decisions = write_review(self.review_path, self.key, decision, self.review_fallback)
            self.populate()
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, 'Save failed', str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, help='Path to the generated island partitions')
    parser.add_argument('--reviews', type=Path, help='Path to the writable review JSON')
    args = parser.parse_args()
    app = QApplication([sys.argv[0]])
    workspace_map = Path.cwd()/'src/nav_driver/map/island_v06/partitions.geojson'
    local_map = args.map is not None or workspace_map.is_file()
    try:
        map_path = args.map or workspace_map
        if not local_map:
            from ament_index_python.packages import get_package_share_directory

            share = Path(get_package_share_directory('nav_driver'))
            map_path = share/'map/island_v06/partitions.geojson'
        review_path = args.reviews or (
            map_path.with_name('turn-reviews.json') if local_map
            else Path.home()/'.local/share/nav_driver/island_v06/turn-reviews.json'
        )
        review_fallback = (map_path.with_name('turn-reviews.json')
                           if args.reviews is None and not local_map else None)
        data = json.loads(map_path.expanduser().read_text(encoding='utf-8'))
        window = ReviewWindow(data, review_path.expanduser(), review_fallback)
        window.show()
        return app.exec_()
    except (OSError, ValueError, KeyError) as exc:
        QMessageBox.critical(None, 'Cannot open junction review', str(exc))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
