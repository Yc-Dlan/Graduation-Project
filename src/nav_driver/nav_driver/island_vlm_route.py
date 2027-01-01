"""Render the Qt island overview for multimodal route planning."""

import base64
import json
from math import hypot
import os

from PyQt5.QtCore import QPointF
from PyQt5.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QApplication, QGraphicsSimpleTextItem
from shapely.geometry import LineString, Point, shape

from .island_geometry import lane_gate
from .island_llm_route import lane_name, run_cli
from .island_route_view import GOAL, START, SelectableMap


VISION_GUIDE = (
    '总览图上北下南。绿色箭头表示起点允许驶出的朝向，红色箭头表示驶达终点的朝向。'
    '有多个同色箭头时表示有多个可选车道方向。按图理解相对位置，'
    '按 JSON 路网确定车道编号、行驶方向和允许的动作。'
)


def vision_messages(prompt, graph, image_path):
    encoded = base64.b64encode(image_path.read_bytes()).decode('ascii')
    return [{'role': 'user', 'content': [
        {'type': 'image_url', 'image_url': {'url': f'data:image/png;base64,{encoded}'}},
        {'type': 'text', 'text': f'{prompt}\n{VISION_GUIDE}\n{graph}'},
    ]}]


class Overview:
    def __init__(self, data, context, output_path):
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        self.app = QApplication.instance() or QApplication([])
        self.features = {f['id']: (f['properties'], shape(f['geometry'])) for f in data['features']}
        self.context = context
        self.input_path = output_path.with_name(f'{output_path.stem}-input.png')
        self.preview_path = output_path.with_name(f'{output_path.stem}-preview.png')
        self.answer_path = output_path.with_name(f'{output_path.stem}-answers.json')
        self.view = SelectableMap(self.features)
        self.view.resize(1500, 1260)
        self.view.show()
        self.app.processEvents()

    def save_answers(self, answers):
        self.answer_path.write_text(json.dumps(answers, ensure_ascii=False, indent=2)+'\n',
                                    encoding='utf-8')

    def direction(self, feature, role, lane):
        props, surface = self.features[lane['id']]
        section = props['parent'] if props['kind'] == 'lane' else lane['id']
        axis = LineString(self.features[section][0]['reference_axis_xy_m'])
        anchor = surface.representative_point().coords[0]
        if 'approaches' in self.features[feature][0]:
            anchor = lane_gate(self.features, feature, role, lane)
        station = axis.project(Point(anchor))
        a = axis.interpolate(max(0, station-.6))
        b = axis.interpolate(min(axis.length, station+.6))
        dx, dy = b.x-a.x, b.y-a.y
        length = hypot(dx, dy)
        if not length:
            return
        ux = dx*lane['axis_direction']/length
        uy = dy*lane['axis_direction']/length
        x, y = anchor
        if role == 'incoming':
            x, y = x-8*ux, y-8*uy
        points = QPolygonF([QPointF(*self.view.scene_xy((
            x+advance*ux-lateral*uy, y+advance*uy+lateral*ux,
        ))) for advance, lateral in (
            (0, -.75), (5.3, -.75), (5.3, -2.1), (8, 0), (5.3, 2.1), (5.3, .75), (0, .75),
        )])
        pen = QPen(QColor('white'), 1.25)
        pen.setCosmetic(True)
        color = START if role == 'outgoing' else GOAL
        arrow = self.view.scene().addPolygon(points, pen, QBrush(QColor(color)))
        self.view.track(arrow).setZValue(3)

    def render(self, route=None):
        endpoints = []
        for key in ('start', 'goal'):
            ident = self.context[key]
            feature = ident if ident in self.features else ident.rsplit(':', 1)[0]
            endpoints.append((ident, feature))
        self.view.show_route(endpoints, route)
        selected = {feature for _, feature in endpoints}
        for item in self.view.scene().items():
            if isinstance(item, QGraphicsSimpleTextItem) and item.text() in selected:
                item.hide()
        for i, ((_, feature), key, role) in enumerate(zip(
            endpoints, ('start_lanes', 'goal_lanes'), ('outgoing', 'incoming')
        )):
            chosen = route['lanes'][0 if i == 0 else -1] if route else None
            for direction in self.context[key]:
                ident, sign = direction.rsplit(':', 1)
                lane = {'id': ident, 'axis_direction': int(sign)}
                if chosen is None or direction == lane_name((chosen['id'], chosen['axis_direction'])):
                    self.direction(feature, role, lane)
        self.view.reset_view()
        self.app.processEvents()
        map_image = self.view.grab()
        image = QImage(map_image.width(), map_image.height()+78, QImage.Format_RGB32)
        image.fill(QColor('#f7fafb'))
        painter = QPainter(image)
        try:
            painter.drawPixmap(0, 78, map_image)
            painter.setPen(QColor('#233951'))
            painter.setFont(QFont('Sans Serif', 17, QFont.Bold))
            painter.drawText(22, 30, f"Island V0.6   {self.context['start']} → {self.context['goal']}")
            painter.setFont(QFont('Sans Serif', 11))
            painter.drawText(24, 57, 'North is up   ·   Green: departure heading   ·   '
                             'Red: arrival heading' + ('   ·   Blue: validated route' if route else ''))
        finally:
            painter.end()
        output = self.preview_path if route else self.input_path
        output.parent.mkdir(parents=True, exist_ok=True)
        if not image.save(str(output), 'PNG'):
            raise OSError(f'无法保存总览图 {output}')


def main():
    return run_cli(visual=True)


if __name__ == '__main__':
    raise SystemExit(main())
