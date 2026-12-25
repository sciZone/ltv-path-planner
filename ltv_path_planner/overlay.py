# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""The plan drawn over the map, and the tools for clicking on the map."""

import math

from qgis.core import QgsPointXY
from qgis.gui import QgsMapCanvasItem, QgsMapTool
from qgis.PyQt.QtCore import QPointF, QRectF, Qt, pyqtSignal
from qgis.PyQt.QtGui import QColor, QFont, QPainter, QPen, QPolygonF

ROUTE_COLORS = ("#0b63ce", "#c2410c", "#7c3aed")
AREA_COLORS = {"keep_out": "#d92d20", "time_limit": "#6941c6", "caution": "#dc8a00"}


class PlanOverlay(QgsMapCanvasItem):
    """Paints stops, areas and routes without adding layers to the project."""

    def __init__(self, canvas):
        super().__init__(canvas)
        self.canvas = canvas
        self.stops, self.areas, self.routes = [], [], []
        self.shown = self.selected = 0
        self.half_width = 0.0
        self.sketch = []            # corners of the area being drawn
        self.setZValue(50)
        self.updatePosition()

    def updatePosition(self):
        self.setRect(self.canvas.extent())

    def refresh(self):
        self.updatePosition()
        self.update()

    def spot(self, x, y):
        return self.toCanvasCoordinates(QgsPointXY(x, y)) - self.pos()

    def paint(self, painter, option=None, widget=None):
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        for area in self.areas:
            self.polygon(painter, area.ring, QColor(AREA_COLORS[area.kind]), area.name)
        if self.sketch:
            self.polygon(painter, self.sketch, QColor("#d92d20"), "")
        order = [k for k in range(len(self.routes)) if k != self.shown]
        for k in order + ([self.shown] if self.shown < len(self.routes) else []):
            self.route(painter, self.routes[k], QColor(ROUTE_COLORS[k % 3]), k == self.shown)
        seen = {}
        for k, stop in enumerate(self.stops):
            seen.setdefault((round(stop.x, 1), round(stop.y, 1)), []).append(k)
        for numbers in seen.values():
            self.stop(painter, numbers)

    def polygon(self, painter, ring, color, name):
        shape = QPolygonF([self.spot(x, y) for x, y in ring])
        fill = QColor(color)
        fill.setAlpha(50)
        painter.setBrush(fill)
        painter.setPen(QPen(color, 2))
        painter.drawPolygon(shape)
        if name:
            self.label(painter, shape.boundingRect().center(), name)

    def route(self, painter, route, color, shown):
        points = [self.spot(p.x, p.y) for p in route.points]
        painter.setBrush(Qt.BrushStyle.NoBrush)
        if shown:       # the lane: how much room the vehicle may use
            per_pixel = self.canvas.mapUnitsPerPixel()
            for a, b, p in zip(points, points[1:], route.points[1:]):
                lane = QColor(color)
                lane.setAlpha(60)
                width = 2 * (self.half_width + p.corridor) / per_pixel
                painter.setPen(QPen(lane, width, Qt.PenStyle.SolidLine,
                                    Qt.PenCapStyle.RoundCap))
                painter.drawLine(a, b)
        for a, b, p in zip(points, points[1:], route.points[1:]):
            style = Qt.PenStyle.DashLine if p.drive == "reverse" else Qt.PenStyle.SolidLine
            painter.setPen(QPen(color, 3 if shown else 1.5, style))
            painter.drawLine(a, b)
            if shown:
                self.arrow(painter, a, b, color, p.drive == "reverse")
        if shown:
            painter.setPen(QPen(color, 1.5))
            painter.setBrush(QColor("white"))
            for q, p in zip(points, route.points):
                if p.stop is None:
                    painter.drawEllipse(q, 3.5, 3.5)

    @staticmethod
    def arrow(painter, a, b, color, reverse):
        length = math.hypot(b.x() - a.x(), b.y() - a.y())
        if length < 40:
            return
        ux, uy = (b.x() - a.x()) / length, (b.y() - a.y()) / length
        m = QPointF((a.x() + b.x()) / 2, (a.y() + b.y()) / 2)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("white") if reverse else color)
        if reverse:
            painter.setPen(QPen(color, 1.5))
        painter.drawPolygon(QPolygonF([
            QPointF(m.x() + 8 * ux, m.y() + 8 * uy),
            QPointF(m.x() - 5 * ux - 6 * uy, m.y() - 5 * uy + 6 * ux),
            QPointF(m.x() - 5 * ux + 6 * uy, m.y() - 5 * uy - 6 * ux)]))

    def stop(self, painter, numbers):
        stop = self.stops[numbers[0]]
        at = self.spot(stop.x, stop.y)
        text = ", ".join(str(k + 1) for k in numbers)
        font = QFont(painter.font())
        font.setPointSize(9)
        font.setBold(True)
        painter.setFont(font)
        width = max(22, painter.fontMetrics().boundingRect(text).width() + 12)
        box = QRectF(at.x() - width / 2, at.y() - 11, width, 22)
        chosen = self.selected in numbers
        for k in numbers:
            if self.stops[k].heading is not None:
                a = math.radians(self.stops[k].heading)
                painter.setPen(QPen(QColor("#101828"), 2.5))
                painter.drawLine(at, QPointF(at.x() + 26 * math.sin(a), at.y() - 26 * math.cos(a)))
        painter.setPen(QPen(QColor("white"), 1.5))
        painter.setBrush(QColor("#e0650a" if chosen else "#101828"))
        painter.drawRoundedRect(box, 11, 11)
        painter.drawText(box, Qt.AlignmentFlag.AlignCenter, text)
        self.label(painter, QPointF(at.x(), at.y() + 22), stop.name)

    @staticmethod
    def label(painter, at, text):
        font = QFont(painter.font())
        font.setPointSize(9)
        font.setBold(False)
        painter.setFont(font)
        box = QRectF(painter.fontMetrics().boundingRect(text)).adjusted(-4, -1, 4, 1)
        box.moveCenter(at)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(255, 255, 255, 215))
        painter.drawRoundedRect(box, 3, 3)
        painter.setPen(QColor("#101828"))
        painter.drawText(box, Qt.AlignmentFlag.AlignCenter, text)


class ClickTool(QgsMapTool):
    """Left click gives a place; right click or Esc ends."""
    clicked = pyqtSignal(float, float)
    ended = pyqtSignal()

    def __init__(self, canvas):
        super().__init__(canvas)
        self.setCursor(Qt.CursorShape.CrossCursor)

    def canvasReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            p = self.toMapCoordinates(event.pos())
            self.clicked.emit(p.x(), p.y())
        elif event.button() == Qt.MouseButton.RightButton:
            self.ended.emit()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key.Key_Escape:
            self.ended.emit()
            event.accept()
