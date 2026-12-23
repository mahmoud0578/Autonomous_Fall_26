"""Custom-drawn widgets: track map, camera picture, history plot."""
import math
import time
from collections import deque

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import QSizePolicy, QWidget

INK, MUTED, LINE = '#15191E', '#59626C', '#C9CFD5'
BG, PANEL, FLOOR = '#E4E8EC', '#FFFFFF', '#D3D8DD'
BLUE, RED, AMBER, GREEN, BOX = '#0A5FD0', '#C21919', '#8F5600', '#176B40', '#A87C4E'


def font(px, bold=False):
    f = QFont()
    f.setPixelSize(px)
    f.setBold(bold)
    return f


class TrackView(QWidget):
    """The whole 10 m road seen from above. Across-road distances are exaggerated to fit."""

    def __init__(self, cfg):
        super().__init__()
        self.track, self.robot = cfg['track'], cfg['robot']
        self.task = 1
        self.pose = None
        self.trail, self.detected = [], []
        self.range = None
        self.setFixedHeight(154)

    def clear(self):
        self.trail, self.detected = [], []

    def set_pose(self, pose, distance, alert, running):
        self.pose = pose
        self.range = distance if distance is not None and distance < alert else None
        if pose is None or not running:
            return
        if not self.trail or math.dist(self.trail[-1], pose[:2]) > 0.02:
            self.trail.append(pose[:2])
        if self.range is not None and self.task == 2:
            d = self.robot['front_offset'] + self.range
            hit = (pose[0] + d * math.cos(pose[2]), pose[1])   # drawn in the lane the robot is in
            if all(abs(hit[0] - o[0]) > 1.0 for o in self.detected):
                self.detected.append(hit)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(FLOOR))
        L, lw = self.track['length'], self.track['lane_width']
        lanes = 2 if self.task == 2 else 1
        left, right, top, bottom = 74, 58, 14, 30
        sx = (self.width() - left - right) / L
        road = (self.height() - top - bottom) * (1.0 if lanes == 2 else 0.62)
        sy = road / (lanes * lw)
        y_low = top + (self.height() - top - bottom + road) / 2   # screen y of the right-hand tape

        def P(x, y):
            return QPointF(left + x * sx, y_low - (y + lw / 2) * sy)

        # tape
        p.setPen(QPen(QColor(INK), 5, Qt.SolidLine, Qt.FlatCap))
        for i in range(lanes + 1):
            p.drawLine(P(0, (i - 0.5) * lw), P(L, (i - 0.5) * lw))
        # scale and labels
        p.setFont(font(12))
        step = 0.5 if L <= 4.0 else (1.0 if L <= 7.0 else 2.0)
        m = 0.0
        while m <= L + 1e-6:
            pt = P(m, -lw / 2)
            p.setPen(QPen(QColor(MUTED), 1))
            p.drawLine(QPointF(pt.x(), pt.y() + 5), QPointF(pt.x(), pt.y() + 10))
            p.drawText(QRectF(pt.x() - 30, pt.y() + 10, 60, 16), Qt.AlignCenter, f'{m:g} m')
            m = round(m + step, 3)
        p.setPen(QColor(INK))
        for i in range(lanes):
            name = 'Lane' if lanes == 1 else ('Right lane', 'Left lane')[i]
            p.drawText(QRectF(4, P(0, i * lw).y() - 9, left - 12, 18),
                       Qt.AlignRight | Qt.AlignVCenter, name)
        p.drawText(QRectF(P(L, 0).x() + 8, P(L, (lanes - 1) * lw / 2).y() - 9, right - 8, 18),
                   Qt.AlignLeft | Qt.AlignVCenter, 'Finish')
        p.setPen(QPen(QColor(MUTED), 1, Qt.DashLine))
        p.drawLine(P(L, -lw / 2), P(L, (lanes - 0.5) * lw))
        # obstacles: dashed = where the rules put them, solid = what the robot saw
        if lanes == 2:
            for o in self.track['obstacles']:
                if o['x'] > L:
                    continue
                oy = lw if o['lane'] == 'left' else 0
                c = P(o['x'], oy)
                p.setPen(QPen(QColor(BOX).darker(140), 1.5, Qt.DashLine))
                p.setBrush(Qt.NoBrush)
                p.drawRect(QRectF(c.x() - 0.10 * sx, c.y() - 0.13 * sy, 0.20 * sx, 0.26 * sy))
            for hx, hy in self.detected:
                lane_y = lw if hy > lw / 2 else 0
                c = P(hx, lane_y)
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(BOX))
                p.drawRect(QRectF(c.x(), c.y() - 0.13 * sy, 0.20 * sx, 0.26 * sy))
        # trail and robot
        if len(self.trail) > 1:
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(BLUE), 2.5))
            p.drawPolyline(QPolygonF([P(*q) for q in self.trail]))
        if self.pose:
            x, y, a = self.pose
            if self.range is not None:
                d = self.robot['front_offset'] + self.range
                p.setPen(QPen(QColor(RED), 2, Qt.DotLine))
                p.drawLine(P(x, y), P(x + d * math.cos(a), y + d * math.sin(a)))
            hl, hw = self.robot['length'] / 2, self.robot['width'] / 2
            c, s = math.cos(a), math.sin(a)
            body = [(hl, 0), (hl * 0.45, hw), (-hl, hw), (-hl, -hw), (hl * 0.45, -hw)]
            p.setPen(QPen(QColor(PANEL), 1.5))
            p.setBrush(QColor(BLUE))
            p.drawPolygon(QPolygonF([P(x + c * u - s * v, y + s * u + c * v) for u, v in body]))


class CameraView(QWidget):
    def __init__(self):
        super().__init__()
        self.image, self.note = None, 'No camera picture yet'
        self.setMinimumSize(300, 200)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def show_image(self, image, note=''):
        self.image, self.note = image, note
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(INK))
        if self.image is not None:
            size = self.image.size().scaled(self.size(), Qt.KeepAspectRatio)
            r = QRectF((self.width() - size.width()) / 2, (self.height() - size.height()) / 2,
                       size.width(), size.height())
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            p.drawImage(r, self.image)
        if self.note:
            p.setFont(font(14))
            box = QRectF(0, self.height() / 2 - 22, self.width(), 44)
            p.fillRect(box, QColor(21, 25, 30, 215))
            p.setPen(QColor('white'))
            p.drawText(box, Qt.AlignCenter, self.note)


class History(QWidget):
    """One value over the last 20 seconds."""
    SPAN = 20.0

    def __init__(self, title, low, high, limit=None, fmt='{:.1f}', unit=''):
        super().__init__()
        self.title, self.low, self.high, self.limit = title, low, high, limit
        self.fmt, self.unit = fmt, unit
        self.data = deque(maxlen=600)
        self.setMinimumHeight(104)

    def add(self, value):
        self.data.append((time.monotonic(), value))

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w = self.width()
        p.setFont(font(13))
        p.setPen(QColor(MUTED))
        p.drawText(QRectF(0, 0, w, 24), Qt.AlignLeft | Qt.AlignVCenter, self.title)
        now_val = self.data[-1][1] if self.data else None
        bad = now_val is not None and self.limit is not None and abs(now_val) >= self.limit
        p.setPen(QColor(RED if bad else INK))
        p.setFont(font(19, True))
        p.drawText(QRectF(0, 0, w, 24), Qt.AlignRight | Qt.AlignVCenter,
                   'No data' if now_val is None else f'{self.fmt.format(now_val)} {self.unit}')
        box = QRectF(34, 30, w - 34, self.height() - 36)
        t1 = time.monotonic()

        def P(t, v):
            v = max(self.low, min(self.high, v))
            return QPointF(box.right() - (t1 - t) / self.SPAN * box.width(),
                           box.bottom() - (v - self.low) / (self.high - self.low) * box.height())

        p.setFont(font(11))
        ticks = [self.limit, 0, -self.limit] if self.limit else [self.high, self.low]
        for v in ticks:
            y = P(t1, v).y()
            p.setPen(QPen(QColor(INK if self.limit and v else LINE), 2 if self.limit and v else 1))
            p.drawLine(QPointF(box.left(), y), QPointF(box.right(), y))
            p.setPen(QColor(MUTED))
            p.drawText(QRectF(0, y - 8, 28, 16), Qt.AlignRight | Qt.AlignVCenter, f'{v:g}')
        path, pen_down = QPainterPath(), False
        for t, v in self.data:
            if v is None or t1 - t > self.SPAN:
                pen_down = False
                continue
            path.lineTo(P(t, v)) if pen_down else path.moveTo(P(t, v))
            pen_down = True
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor(BLUE), 2))
        p.drawPath(path)
