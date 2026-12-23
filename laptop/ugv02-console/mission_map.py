"""Metric route canvas for the offline mission editor."""
from math import ceil, cos, degrees, floor, log10, sin

from PyQt6.QtCore import Qt, QPointF
from PyQt6.QtGui import QPainter, QPixmap, QPolygonF
from PyQt6.QtWidgets import QWidget

from model import OUTLINE, WALLS, FIXTURES
from paint import Ink, alpha, pen, SOFT, TEXT, RECESS, MINT, LIME, BLUE, RED


class MissionMap(QWidget):
    def __init__(self):
        super().__init__()
        self.player = self.background = self.drag = None
        self.schematic = False
        self.setMinimumSize(220, 145)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setToolTip('Scroll to zoom · drag to pan · double-click to fit the route')

    def load(self, player, workshop):
        self.player, self.workshop = player, workshop
        self.paths = [list(v.points()) for v in player.plan.visits]
        points = [(0., 0.)] + [xy for path in self.paths for xy in path]
        if workshop:
            points.extend(OUTLINE)
        xs, ys = zip(*points)
        self.centre = ((min(xs)+max(xs))/2, (min(ys)+max(ys))/2)
        self.span = (max(.5, max(xs)-min(xs)), max(.5, max(ys)-min(ys)))
        self.fit()

    def fit(self):
        self.zoom, self.offset = 1., QPointF()
        self.invalidate()

    def invalidate(self):
        self.background = None
        self.update()

    def resizeEvent(self, event):
        self.invalidate()

    def mouseDoubleClickEvent(self, event):
        self.fit()

    def wheelEvent(self, event):
        zoom = min(10., max(.4, self.zoom * (1.25 if event.angleDelta().y() > 0 else .8)))
        p = event.position() - QPointF(self.width()/2, self.height()/2)
        self.offset = p - (p - self.offset) * (zoom/self.zoom)
        self.zoom = zoom
        self.invalidate()

    def mousePressEvent(self, event):
        self.drag = event.position() - self.offset
        self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def mouseReleaseEvent(self, event):
        self.drag = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)

    def mouseMoveEvent(self, event):
        if self.drag is not None:
            self.offset = event.position() - self.drag
            self.invalidate()

    def xy(self, x, y):
        return self.ox + x*self.scale, self.oy - y*self.scale

    def draw_path(self, ink, i, color, width):
        if self.paths[i]:
            stroke = pen(color, width)
            if self.player.plan.steps[self.player.plan.visits[i].row].op == 'G':
                stroke.setStyle(Qt.PenStyle.DashLine)
            ink.p.setPen(stroke)
            ink.p.drawPolyline(QPolygonF([QPointF(*self.xy(*xy)) for xy in self.paths[i]]))

    def scene(self):
        w, h = self.width(), self.height()
        self.scale = self.zoom*min((w-114)/self.span[0], (h-96)/self.span[1])
        self.ox = w/2 + self.offset.x() - self.centre[0]*self.scale
        self.oy = h/2 + self.offset.y() + self.centre[1]*self.scale
        ratio = self.devicePixelRatioF()
        self.background = QPixmap(round(w*ratio), round(h*ratio))
        self.background.setDevicePixelRatio(ratio)
        self.background.fill(Qt.GlobalColor.transparent)
        p = QPainter(self.background)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        ink = Ink(p)
        ink.rect(0, 0, w, h, 7, RECESS)
        step = 10 ** floor(log10(62/self.scale))
        step *= next(k for k in (1, 2, 5, 10) if step*k*self.scale >= 62)
        gap = step*self.scale
        for vertical, origin, size in ((True, self.ox, w), (False, self.oy, h)):
            for j in range(ceil(-origin*4/gap), ceil((size-origin)*4/gap)):
                pos = origin + j*gap/4
                color = '#39484d' if j == 0 else '#232d33' if j % 4 == 0 else '#181e23'
                if vertical:
                    ink.line(pos, 0, pos, h, color)
                else:
                    ink.line(0, pos, w, pos, color)
        if self.workshop:
            ink.poly([self.xy(*a) for a in OUTLINE], alpha(BLUE, 10), '#627787', 2)
            for a, b in WALLS:
                ink.line(*self.xy(*a), *self.xy(*b), '#627787', 3)
            for x, y, xx, yy in FIXTURES:
                ink.rect(*self.xy(x, yy), (xx-x)*self.scale, (yy-y)*self.scale, 2, '#374652')
        ink.rect(10, 10, 130, 25, 5, alpha(RECESS, 223))
        ink.label(18, 22, 'GRID   ' + f'{step:g} m', 11, SOFT, 600, mono=True)
        ink.label(w-14, 22, '+Y ↑    +X →', 12, SOFT, 600, 'right')
        plan = self.player.plan
        markers = []
        for i, v in enumerate(plan.visits):
            if not self.paths[i]:
                continue
            s = plan.steps[v.row]
            color = RED if i in plan.conflicts else BLUE if s.op == 'G' else MINT
            self.draw_path(ink, i, color, 3)
            x, y = self.xy(*v.pose[:2])
            if len(markers) < 70 and all((x-a)**2 + (y-b)**2 > 26**2 for a, b, *_ in markers):
                markers.append((x, y, v.row+1, color))
        for x, y, n, color in markers:
            ink.circle(x, y, 11 if n < 100 else 14, RECESS, color, 1.6)
            ink.label(x, y, str(n), 11, TEXT, 600, 'center')
        x, y = self.xy(0, 0)
        if 34 < x < w-34 and 30 < y < h-60:
            ink.tag(x, y+31, 'START', LIME, 'center')
        p.end()

    def paintEvent(self, event):
        if not self.player:
            return
        if self.background is None:
            self.scene()
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.drawPixmap(0, 0, self.background)
        ink = Ink(p)
        player = self.player
        if not player.plan.visits:
            ink.label(self.width()/2, self.height()/2, 'Waiting for a valid plan', 15, SOFT, 500, 'center')
        else:
            color = RED if player.index in player.plan.conflicts else LIME
            self.draw_path(ink, player.index, color, 4)
            end_x, end_y = self.xy(*player.visit.pose[:2])
            if self.paths[player.index]:
                ink.circle(end_x, end_y, 11, RECESS, color, 1.6)
                ink.label(end_x, end_y, str(player.visit.row+1), 11, TEXT, 600, 'center')
            if self.schematic:
                ink.label(16, self.height()-19, 'Planned route only   /   See Monitor for live position',
                          12, SOFT, 600)
                p.end()
                return
            x, y, yaw = player.visit.at(player.clock)
            xx, yy = self.xy(x, y)
            ink.circle(xx, yy, 21, alpha(LIME, 29), alpha(LIME, 110))
            ink.poly([(xx + r*cos(yaw+a), yy - r*sin(yaw+a))
                      for r, a in ((18, 0), (14, 2.42), (7, 3.14159), (14, -2.42))], LIME, RECESS, 2)
            info = f'X {x:+.2f}    Y {y:+.2f} m    Yaw {-degrees(yaw)%360:.0f}°'
            ink.rect(8, self.height()-33, min(10+len(info)*7.8, self.width()-16), 25, 5, alpha(RECESS, 224))
            ink.label(17, self.height()-20, info, 12, SOFT, 500, mono=True)
            if player.plan.goals:
                ink.label(self.width()-14, self.height()-20, '– –  Goal estimate', 12, BLUE, 600, 'right')
        p.end()
