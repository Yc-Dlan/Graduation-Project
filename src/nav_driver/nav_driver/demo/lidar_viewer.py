"""Display the Prius point cloud from above and publish forward obstacle ranges."""

import sys

import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import QApplication, QLabel
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Float32


class LidarView:
    def __init__(self, node):
        self.window = QLabel('Waiting for Prius lidar…')
        self.window.setAlignment(Qt.AlignCenter)
        self.window.setWindowTitle('Prius LiDAR · Forward obstacle distances')
        self.window.resize(720, 600)
        self.window.show()
        self.image = node.create_publisher(Image, '/prius/lidar/top_view', qos_profile_sensor_data)
        self.ranges = {
            side: node.create_publisher(Float32, f'/prius/lidar/distance/{side}', 10)
            for side in ('left', 'right')
        }
        self.subscription = node.create_subscription(
            PointCloud2, '/prius/lidar/scan/points', self.receive, qos_profile_sensor_data)
        self.latest = None
        self.render_timer = QTimer(self.window)
        self.render_timer.timeout.connect(self.render)
        self.render_timer.start(125)

    def receive(self, message):
        self.latest = message

    def render(self):
        message = self.latest
        if message is None:
            return
        self.latest = None
        data = read_points(message, field_names=('x', 'y', 'z'), skip_nans=True)
        x, y, z = (data[name] for name in ('x', 'y', 'z'))
        # The flat test pad is about 1.26 m below the scanner.
        ahead = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & (x > 0.2)
        obstacles = ahead & (z > -1.16) & (np.abs(y) < 3)
        rgb = QImage(720, 600, QImage.Format_RGB888)
        rgb.fill(QColor('#101a22'))
        painter = QPainter(rgb)
        painter.setFont(QFont('Sans Serif', 11))
        painter.setPen(QPen(QColor('#344959')))
        for metre in range(-6, 7):
            u = 360 - metre * 45
            painter.drawLine(u, 65, u, 545)
        for metre in range(0, 11, 2):
            v = 545 - metre * 45
            painter.drawLine(90, v, 630, v)
            painter.drawText(44, v + 5, f'{metre} m')

        plot = ahead & (x <= 10.5) & (np.abs(y) <= 6)
        painter.setPen(QColor('#607b91'))
        for a, b in zip(x[plot], y[plot]):
            painter.drawPoint(int(360 - b * 45), int(545 - a * 45))

        painter.setPen(QColor('#eaf4fb'))
        painter.drawText(46, 37, 'PRIUS LiDAR')
        painter.drawText(317, 577, '▲  LiDAR')
        for side, mask, color, label_x in (
            ('left', y >= 0, '#66e1f1', 245), ('right', y < 0, '#ffc37a', 467),
        ):
            indices = np.flatnonzero(obstacles & mask)
            distance = float('inf')
            painter.setPen(QPen(QColor(color), 3))
            if len(indices):
                distances = np.sqrt(x[indices] ** 2 + y[indices] ** 2 + z[indices] ** 2)
                distance = float(np.min(distances))
                for idx in indices:
                    if x[idx] <= 10.5:
                        painter.drawPoint(int(360 - y[idx] * 45), int(545 - x[idx] * 45))
                nearest = indices[int(np.argmin(distances))]
                if x[nearest] <= 10.5:
                    painter.drawLine(360, 545, int(360 - y[nearest] * 45), int(545 - x[nearest] * 45))
            status = f'{distance:.2f} m' if np.isfinite(distance) else 'No return'
            painter.drawText(label_x, 37, f'{side.title()}   {status}')
            self.ranges[side].publish(Float32(data=distance))
        painter.end()
        self.window.setPixmap(QPixmap.fromImage(rgb))

        output = Image()
        output.header = message.header
        output.width, output.height = rgb.width(), rgb.height()
        output.encoding = 'rgb8'
        output.step = rgb.bytesPerLine()
        pixels = rgb.constBits()
        output.data = pixels.asstring(rgb.sizeInBytes())
        self.image.publish(output)


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('prius_lidar_viewer')
    try:
        app = QApplication(rclpy.utilities.remove_ros_args(args=sys.argv))
        viewer = LidarView(node)
        ros_timer = QTimer(viewer.window)
        ros_timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0))
        ros_timer.start(20)
        return app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
