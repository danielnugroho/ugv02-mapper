"""A small set of device-independent drawing primitives for the instrument panels."""
from functools import lru_cache
from math import cos, sin, radians
from PyQt6.QtCore import QPointF as Pt, QRectF as Rect, Qt
from PyQt6.QtGui import (QBrush, QColor, QFont, QFontDatabase, QFontMetricsF,
                         QLinearGradient, QPainter, QPainterPath, QPen, QPolygonF)
from PyQt6.QtSvg import QSvgRenderer

BG, TOP, CARD, RECESS = '#0d1013', '#13171b', '#181d22', '#101418'
EDGE, DIV, MID = '#2e353b', '#2b3137', '#3e474e'
TEXT, SOFT, DIM = '#f0f3f5', '#aab5bf', '#83909d'
LIME, MINT, BLUE = '#c0fa72', '#6de2b1', '#7ecbff'
AMBER, RED = '#ffc16d', '#ff706e'
CLEAR = Qt.PenStyle.NoPen
NONE = Qt.BrushStyle.NoBrush
ICONS = {
    'drive': '<path d="M2.5 16.5 4.1 9A5.2 5.2 0 0 1 9 5h6a5.2 5.2 0 0 1 4.9 4l1.6 7.5c.8 3.9-2.6 4.2-4.4 2l-1.9-2.4H8.8l-1.9 2.4c-1.8 2.2-5.2 1.9-4.4-2Z"/><path d="M6.2 10.6h4m-2-2v4m7.1-1.1h.15m1.65-2.4h.15"/>',
    'route': '<circle cx="5" cy="18" r="2.6"/><circle cx="19" cy="6" r="2.6"/><path d="M8 18h9a3 3 0 0 0 0-6H7a3 3 0 0 1 0-6h9"/>',
    'terminal': '<rect x="2" y="4" width="20" height="16" rx="3"/><path d="m6 9 3 3-3 3m6 0h4"/>',
    'watch': '<circle cx="12" cy="13.3" r="8"/><path d="M10 2h4m-2 11.5V9m6-2 1.6-1.6"/>',
    'clock': '<circle cx="12" cy="12" r="9.5"/><path d="M12 6.5V12l4 2"/>',
    'camera': '<rect x="2" y="5.5" width="13.7" height="13" rx="2.5"/><path d="m16 10 5.5-3v10L16 14"/>',
    'expand': '<path d="M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5"/>',
    'shrink': '<path d="M9 4v5H4m16 0h-5V4M4 15h5v5m6 0v-5h5"/>',
    'down': '<path d="m6 9 6 6 6-6"/>',
    'right': '<path d="m9 6 6 6-6 6"/>',
    'map': '<path d="m2 6 6-3 8 3 6-3v15l-6 3-8-3-6 3Zm6-3v15m8-12v15"/>',
    'target': '<circle cx="12" cy="12" r="7"/><circle cx="12" cy="12" r="2"/><path d="M12 2v3m7 7h3M12 19v3M2 12h3"/>',
    'cross': '<path d="M5 5l14 14m0-14L5 19"/>',
    'layers': '<path d="m2 7 10-5 10 5-10 5Zm0 5 10 5 10-5M2 17l10 5 10-5"/>',
    'stick': '<path d="m7 12-4.5 4a1.3 1.3 0 0 0 .4 2L12 22l9.1-4a1.3 1.3 0 0 0 .4-2L17 12M12 8v7"/><circle cx="12" cy="5" r="3"/>',
    'keys': '<rect x="1.5" y="5" width="21" height="14" rx="2"/><path d="M5 9h.1M9.6 9h.1m4.6 0h.1m4.6 0h.1M5 12.3h.1m4.5 0h.1m4.6 0h.1m4.6 0h.1M8 15.5h8"/>',
    'radar': '<path d="M21.5 11a9.5 9.5 0 1 1-7-8M17 12a5 5 0 1 1-5-5M12 12l8-8"/><circle cx="12" cy="12" r="1.2"/>',
    'power': '<path d="M14 2 4 14h7l-1 8 10-13h-7Z"/>',
    'battery': '<rect x="1.5" y="6" width="18" height="12" rx="2"/><path d="M22.5 10v4M5 9.5v5M9 9.5v5m4-5v5"/>',
    'pulse': '<path d="M2 12h5l3-9 4.1 18 3-9H22"/>',
    'chip': '<rect x="5" y="5" width="14" height="14" rx="2"/><path d="M9 2v3m6-3v3m4 4h3m-3 6h3M9 19v3m6-3v3M2 9h3m-3 6h3M9 9h6v6H9Z"/>',
    'wifi': '<path d="M1.5 8a16 16 0 0 1 21 0M5 12a11 11 0 0 1 14 0m-10.7 4a6 6 0 0 1 7.4 0M12 20h.05"/>',
    'cube': '<path d="m12 2 9 5v10l-9 5-9-5V7Zm0 20V12l9-5M3 7l9 5"/>',
    'shield': '<path d="M12 2 4 5v6c0 5 3 8 8 11 5-3 8-6 8-11V5Z"/><path d="m8.5 11.5 2.5 2.6 4.8-5"/>',
    'check': '<path d="m4 12 5 5L20 6"/>',
    'plus': '<path d="M5 12h14m-7-7v14"/>',
    'minus': '<path d="M5 12h14"/>',
    'flask': '<path d="M8 2h8m-6 0v7l-6.4 9A2 2 0 0 0 5 21h14a2 2 0 0 0 1.4-3L14 9V2M7 13.5h10"/>',
    'play': '<path d="M6 4v16l13-8Z"/>',
    'arrow': '<path d="M12 20V4m-6 6 6-6 6 6"/>',
    'replay': '<path d="M4.1 9A8.4 8.4 0 1 1 4 15M4 3v6h6"/>',
    'circle': '<circle cx="12" cy="12" r="9"/><path d="m8 12 3 3 5-6"/>',
    'cog': '<path d="M6 5v14M18 5v14M12 5v14"/><path d="M3.5 9h5m1 6h5m1-5h5" stroke-width="3"/>',
    'warn': '<path d="M12 3 2 20h20Zm0 6v4m0 3v.3"/>',
    'log': '<path d="M3 6h4l2 12 3-12 2 9 2-5h5"/>',
    'flag': '<path d="M5 22V3c5-3 9 3 15 0v10c-6 3-10-3-15 0"/>',
    'save': '<path d="M12 3v12m-5-5 5 5 5-5M4 16v4h16v-4"/>',
    'box': '<path d="M4 7H2V4h20v3h-2v13H4ZM4 7h16m-10 4h4"/>',
    'external': '<path d="M14 3h7v7M21 3l-9 9M9 5H4v15h15v-5"/>',
}


@lru_cache(maxsize=256)
def symbol(name, color, sw):
    return QSvgRenderer((f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none" '
                         f'stroke="{color}" stroke-width="{sw}" stroke-linecap="round" '
                         f'stroke-linejoin="round">{ICONS[name]}</svg>').encode())


@lru_cache(maxsize=1)
def families():
    fonts = set(QFontDatabase.families())
    return [next((f for f in choices if f in fonts), choices[-1]) for choices in (
        ('Inter', 'Adwaita Sans', 'Segoe UI', 'Helvetica Neue', 'Noto Sans', 'DejaVu Sans'),
        ('Adwaita Mono', 'JetBrains Mono', 'Consolas', 'Menlo', 'DejaVu Sans Mono'))]


@lru_cache(maxsize=128)
def font(size, wt, mono, tracking):
    f = QFont(families()[int(mono)])
    f.setWeight(QFont.Weight(wt))
    f.setPixelSize(size)
    f.setHintingPreference(QFont.HintingPreference.PreferNoHinting)
    f.setLetterSpacing(QFont.SpacingType.AbsoluteSpacing, tracking)
    return f, QFontMetricsF(f)


def alpha(c, a):
    color = QColor(c)
    color.setAlpha(a)
    return color


def brush(v):
    return QBrush(QColor(v) if isinstance(v, str) else v) if v else NONE


def pen(c, w=1):
    return QPen(QColor(c), w, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                Qt.PenJoinStyle.RoundJoin) if c else CLEAR


def point(x, y, r, degrees):
    angle = radians(degrees)
    return x + r*cos(angle), y + r*sin(angle)


def grad(x, y, xx, yy, *colors):
    g = QLinearGradient(x, y, xx, yy)
    for i, c in enumerate(colors):
        g.setColorAt(i/(len(colors)-1), QColor(c))
    return g


class Ink:
    def __init__(self, painter):
        self.p = painter

    def label(self, x, y, s, size=14, color=TEXT, weight=500, align='left',
              mono=False, track=0., limit=None):
        f, fm = font(size, weight, mono, track)
        if limit:
            s = fm.elidedText(s, Qt.TextElideMode.ElideRight, limit)
        advance = fm.horizontalAdvance(s)
        if align == 'right':
            x -= advance
        elif align == 'center':
            x -= advance / 2
        self.p.setFont(f)
        self.p.setPen(QColor(color))
        self.p.drawText(Pt(x, y + (fm.ascent() - fm.descent())/2), s)
        return advance

    def tag(self, x, y, s, color=DIM, align='left'):
        return self.label(x, y, s, 11, color, 600, align, track=1.25)

    def rect(self, x, y, w, h, radius, fill, line=None, width=1):
        self.p.setPen(pen(line, width))
        self.p.setBrush(brush(fill))
        self.p.drawRoundedRect(Rect(x, y, w, h), radius, radius)

    def line(self, x, y, xx, yy, c=DIV, w=1):
        self.p.setPen(pen(c, w))
        self.p.drawLine(Pt(x, y), Pt(xx, yy))

    def circle(self, x, y, r, fill, line=None, width=1):
        self.p.setBrush(brush(fill))
        self.p.setPen(pen(line, width))
        self.p.drawEllipse(Pt(x, y), r, r)

    def poly(self, points, fill, line=None, width=1):
        self.p.setBrush(brush(fill))
        self.p.setPen(pen(line, width))
        self.p.drawPolygon(QPolygonF([Pt(*a) for a in points]))

    def path(self, points, color, width=1):
        self.p.setBrush(NONE)
        self.p.setPen(pen(color, width))
        self.p.drawPolyline(QPolygonF([Pt(*a) for a in points]))

    def icon(self, name, x, y, size=18, color=SOFT, sw=1.8):
        symbol(name, color, sw).render(self.p, Rect(x-size/2, y-size/2, size, size))

    def dot(self, x, y, c=LIME, r=3.4):
        self.circle(x, y, r+3, alpha(c, 20))
        self.circle(x, y, r, c)

    def clip(self, x, y, w, h, r=0):
        self.p.save()
        path = QPainterPath()
        path.addRoundedRect(Rect(x, y, w, h), r, r)
        self.p.setClipPath(path, Qt.ClipOperation.IntersectClip)

    def endclip(self):
        self.p.restore()
