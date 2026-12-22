"""Small kinematic robot used by demo mode and by the fake_robot node."""
import math
import random

from PyQt5.QtCore import QPointF, Qt
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF


class SimRobot:
    def __init__(self, cfg):
        self.cfg = cfg
        self.lane_w = cfg['track']['lane_width']
        self.front = cfg['robot']['front_offset']
        self.estop = False
        self.task = 1
        self.reset()

    def reset(self):
        self.x, self.y, self.yaw, self.v, self.w = 0.0, 0.02, 0.0, 0.0, 0.0
        self.lane = 0            # 0 = right lane (y = 0), 1 = left lane (y = lane width)
        self.state = 'IDLE'
        self.t = 0.0
        self.gust = 0.0

    def command(self, text):
        if text.startswith('start_task') and not self.estop:
            self.reset()
            self.task = int(text[-1])
            self.state = 'LANE_FOLLOWING'
        elif text == 'stop':
            self.state = 'IDLE'

    def set_estop(self, on):
        self.estop = on
        if on:
            self.state = 'ESTOP'
        elif self.state == 'ESTOP':
            self.state = 'IDLE'

    @property
    def offset(self):
        """Distance from the centre of the lane the robot is physically in."""
        if self.task == 1:
            return self.y
        return self.y - (self.lane_w if self.y > self.lane_w / 2 else 0.0)

    def range(self):
        best = 3.0
        if self.task == 2:
            for o in self.cfg['track']['obstacles']:
                oy = self.lane_w if o['lane'] == 'left' else 0.0
                gap = o['x'] - 0.10 - (self.x + self.front)
                if gap > 0 and abs(self.y + gap * math.tan(self.yaw) - oy) < 0.14:
                    best = min(best, gap)
        return max(0.03, best + random.gauss(0, 0.006))

    def step(self, dt):
        self.t += dt
        driving = self.state in ('LANE_FOLLOWING', 'SWITCH_LEFT', 'SWITCH_RIGHT')
        if driving:
            if self.task == 2 and self.state == 'LANE_FOLLOWING' and self.range() < 1.0:
                self.lane = 1 - self.lane
                self.state = 'SWITCH_LEFT' if self.lane else 'SWITCH_RIGHT'
            err = self.y - self.lane * self.lane_w
            if self.state.startswith('SWITCH') and abs(err) < 0.03 and abs(self.yaw) < 0.12:
                self.state = 'LANE_FOLLOWING'
            self.gust += (-self.gust * 0.8 + random.gauss(0, 1.1)) * dt
            aim = max(-0.6, min(0.6, -3.2 * err))
            self.w = max(-3.0, min(3.0, 5.0 * (aim - self.yaw))) + self.gust * 0.5
            target = 0.55 if self.state == 'LANE_FOLLOWING' else 0.42
            if self.x >= self.cfg['track']['length']:
                self.state = 'FINISHED'
        if not driving:
            target, self.w = 0.0, 0.0
        self.v += max(-1.5 * dt, min(0.6 * dt, target - self.v))
        if self.estop:
            self.v = 0.0
        self.yaw += self.w * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt

    # ---- camera picture ----
    def _project(self, X, Y, w, h):
        dx, dy = X - self.x, Y - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        f, l = c * dx + s * dy, -s * dx + c * dy
        f = max(f, 0.12)
        return QPointF(w / 2 - l / f * w * 0.62, h * 0.30 + 0.20 / f * w * 0.62)

    def picture(self, lanes=False, w=480, h=320):
        img = QImage(w, h, QImage.Format_RGB888)
        img.fill(QColor(176, 171, 162))
        p = QPainter(img)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(0, 0, w, int(h * 0.30), QColor(214, 211, 204))
        lw, L = self.lane_w, self.cfg['track']['length']
        edges = [-lw / 2, lw / 2] + ([1.5 * lw] if self.task == 2 else [])
        near = self.x + 0.12
        p.setPen(Qt.NoPen)
        for e in edges:
            pts, back, X = [], [], near
            while X < min(L + 0.5, self.x + 5):
                pts.append(self._project(X, e - 0.01, w, h))
                back.append(self._project(X, e + 0.01, w, h))
                X += 0.1 if X < self.x + 1 else 0.4
            p.setBrush(QColor(28, 28, 30))
            p.drawPolygon(QPolygonF(pts + back[::-1]))
        if self.task == 2:
            for o in sorted(self.cfg['track']['obstacles'], key=lambda o: -o['x']):
                front = o['x'] - 0.10
                if front - self.x < 0.15:
                    continue
                oy = lw if o['lane'] == 'left' else 0.0
                a, b = self._project(front, oy + 0.13, w, h), self._project(front, oy - 0.13, w, h)
                p.setBrush(QColor(168, 124, 78))
                p.drawRect(int(a.x()), int(a.y() - (b.x() - a.x()) * 0.8),
                           int(b.x() - a.x()), int((b.x() - a.x()) * 0.8))
        if lanes:
            base = lw if self.task == 2 and self.y > lw / 2 else 0.0
            for e, col in ((base - lw / 2, QColor(0, 120, 212)), (base + lw / 2, QColor(0, 120, 212)),
                           (base, QColor(232, 93, 4))):
                p.setPen(QPen(col, 4))
                xs = [near + 0.1 + i * 0.12 for i in range(12)]
                p.drawPolyline(QPolygonF([self._project(X, e, w, h) for X in xs]))
        p.end()
        return img
