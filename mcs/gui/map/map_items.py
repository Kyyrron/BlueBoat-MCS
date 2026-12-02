"""Graphics items composing the mission map.

All items live directly in ROS world coordinates (metres, x east-ish,
y north-ish per the local frame of ``robot_interface.py``).  The view
applies a y-flip so +y points up on screen.  Items that must keep constant
*pixel* size regardless of zoom (markers, the robot glyph) use
``ItemIgnoresTransformations`` around a world-anchored origin.

Z-order (back to front): tiles(-100) < grid(view background) < mission path
< its start "S" < pinger raw fixes < pinger 95 % ellipse < trajectories <
target line < prediction < markers < robot.
"""

from __future__ import annotations

import math

import numpy as np
from PySide6.QtCore import QLineF, QPointF, QRectF, Qt
from PySide6.QtGui import QBrush, QColor, QFont, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import (
    QGraphicsEllipseItem,
    QGraphicsItem,
    QGraphicsItemGroup,
    QGraphicsLineItem,
    QGraphicsPathItem,
    QGraphicsPolygonItem,
    QGraphicsSimpleTextItem,
)

from mcs.gui import theme


def _cosmetic_pen(color: QColor, width: float, style=Qt.PenStyle.SolidLine) -> QPen:
    pen = QPen(color, width, style, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
    pen.setCosmetic(True)  # constant pixel width at any zoom
    return pen


class PolylineItem(QGraphicsPathItem):
    """Efficient polyline rebuilt from an (n, 2) numpy array."""

    def __init__(self, color: QColor, width: float = 2.0,
                 style=Qt.PenStyle.SolidLine, z: float = 0.0) -> None:
        super().__init__()
        self.setPen(_cosmetic_pen(color, width, style))
        self.setZValue(z)

    def set_points(self, xy: np.ndarray) -> None:
        path = QPainterPath()
        if len(xy) >= 2:
            path.moveTo(xy[0, 0], xy[0, 1])
            for i in range(1, len(xy)):
                path.lineTo(xy[i, 0], xy[i, 1])
        self.setPath(path)


class RobotItem(QGraphicsItemGroup):
    """Boat glyph (constant pixel size), rotated to the boat's heading.

    Yaw convention: identical to the stack (``master_control`` /
    ``bridge_node`` both take yaw from ``R.from_quat(...).as_euler('xyz')``:
    CCW-positive about +z in the y-up world frame). The glyph uses
    ``ItemIgnoresTransformations`` and is therefore rotated in **device**
    space, where +y points down and Qt rotations are clockwise-positive — a
    world yaw θ must be applied as ``setRotation(-degrees(θ))`` there,
    otherwise the glyph renders mirrored about the x-axis (the original
    "arrow not properly oriented" defect).
    """

    def __init__(self) -> None:
        super().__init__()
        self.setZValue(50)
        # Constant-pixel-size hull glyph, drawn pointing +x, then rotated.
        self._glyph = QGraphicsPolygonItem(QPolygonF([
            QPointF(14, 0), QPointF(-8, 7), QPointF(-4, 0), QPointF(-8, -7),
        ]))
        self._glyph.setBrush(QBrush(theme.C_ROBOT))
        self._glyph.setPen(QPen(QColor("white"), 1.2))
        self._glyph.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.addToGroup(self._glyph)

    def set_pose(self, x: float, y: float, heading: float) -> None:
        """Place the glyph at scene (x, y) pointing at scene ``heading``.

        The hosting view is always north-up and never rotates, so the scene
        is axis-aligned: the caller passes coordinates and heading already in
        scene axes (ENU true heading once georeferenced, raw world yaw
        before). The glyph ignores view transforms and is rotated in
        **device** space (y-down, CW-positive), hence ``-degrees(heading)``.
        This is the whole orientation contract — there is no view-rotation
        term."""
        self._glyph.setPos(x, y)
        self._glyph.setRotation(-math.degrees(heading))


class MarkerItem(QGraphicsItemGroup):
    """Constant-pixel-size circular marker with an optional text label."""

    def __init__(self, color: QColor, radius_px: float = 6.0,
                 label: str = "", z: float = 40.0) -> None:
        super().__init__()
        self.setZValue(z)
        self._dot = QGraphicsEllipseItem(-radius_px, -radius_px,
                                         2 * radius_px, 2 * radius_px)
        self._dot.setBrush(QBrush(color))
        self._dot.setPen(QPen(QColor("white"), 1.2))
        self._dot.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.addToGroup(self._dot)
        self._text = QGraphicsSimpleTextItem(label, self._dot)
        self._text.setBrush(QBrush(QColor(theme.TEXT)))
        self._text.setPos(radius_px + 3, -radius_px)

    def set_world_pos(self, x: float, y: float) -> None:
        self._dot.setPos(x, y)

    def scene_pos(self) -> tuple[float, float]:
        """Current scene position. The group itself never moves — the
        position is carried by the child item — so this is the only way to
        read back where the marker was placed."""
        p = self._dot.pos()
        return p.x(), p.y()

    def set_label(self, text: str) -> None:
        self._text.setText(text)


class CrosshairItem(QGraphicsItemGroup):
    """Constant-pixel-size crosshair marking the manual target."""

    def __init__(self, color: QColor, z: float = 45.0) -> None:
        super().__init__()
        self.setZValue(z)
        self._group = QGraphicsItemGroup()
        pen = QPen(color, 2)
        s = 9.0
        for line in (QLineF(-s, 0, s, 0), QLineF(0, -s, 0, s)):
            item = QGraphicsLineItem(line, self._group)
            item.setPen(pen)
        ring = QGraphicsEllipseItem(-s * 0.7, -s * 0.7, s * 1.4, s * 1.4, self._group)
        ring.setPen(pen)
        self._group.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.addToGroup(self._group)

    def set_world_pos(self, x: float, y: float) -> None:
        self._group.setPos(x, y)

    def scene_pos(self) -> tuple[float, float]:
        """Current scene position (carried by the child group, see
        :meth:`MarkerItem.scene_pos`)."""
        p = self._group.pos()
        return p.x(), p.y()


class TargetLineItem(QGraphicsLineItem):
    """Thin straight line between the robot and the current target."""

    def __init__(self) -> None:
        super().__init__()
        self.setPen(_cosmetic_pen(theme.C_TARGET_LINE, 1.0, Qt.PenStyle.DashLine))
        self.setZValue(30)

    def set_endpoints(self, x0: float, y0: float, x1: float, y1: float) -> None:
        self.setLine(QLineF(x0, y0, x1, y1))


class MissionPathItem(PolylineItem):
    """The published/requested mission path with small waypoint ticks."""

    def __init__(self) -> None:
        super().__init__(theme.C_MISSION_PATH, 2.0, Qt.PenStyle.SolidLine, z=10)
        self.setOpacity(0.9)


class StartMarkerItem(QGraphicsItemGroup):
    """Constant-pixel circled "S" on the first point of the mission path.

    Says where a run begins: the boat drives there first when a GPS-anchored
    run starts, and a placed path begins under the boat. Drawn in the path's
    colour, just above it (z 11), below every live marker.
    """

    def __init__(self, z: float = 11.0, radius_px: float = 9.0) -> None:
        super().__init__()
        self.setZValue(z)
        self._ring = QGraphicsEllipseItem(-radius_px, -radius_px,
                                          2 * radius_px, 2 * radius_px)
        self._ring.setBrush(QBrush(QColor(theme.BG_DARK)))
        self._ring.setPen(QPen(theme.C_MISSION_PATH, 2.0))
        self._ring.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.addToGroup(self._ring)
        # A child of the ring, so it is untransformed (upright) as well.
        self._text = QGraphicsSimpleTextItem("S", self._ring)
        font = QFont()
        font.setBold(True)
        font.setPointSizeF(9.5)
        self._text.setFont(font)
        self._text.setBrush(QBrush(theme.C_MISSION_PATH))
        rect = self._text.boundingRect()
        self._text.setPos(-rect.width() / 2.0, -rect.height() / 2.0)

    def set_world_pos(self, x: float, y: float) -> None:
        self._ring.setPos(x, y)

    def scene_pos(self) -> tuple[float, float]:
        """Current scene position (carried by the child ring, see
        :meth:`MarkerItem.scene_pos`)."""
        p = self._ring.pos()
        return p.x(), p.y()


def draw_north_indicator(painter, viewport_w: int) -> None:
    """Small compass hint: 'N ^'. The scene is ENU by construction, so the map
    is always north-up (CLAUDE.md N5) and there is no other case to draw."""
    painter.save()
    painter.resetTransform()
    painter.setFont(QFont("DejaVu Sans", 9, QFont.Weight.Bold))
    painter.setPen(QColor(230, 235, 240))
    painter.drawText(QPointF(viewport_w - 34.0, 20.0), "N")
    painter.setPen(_cosmetic_pen(QColor(230, 235, 240), 2.0))
    painter.drawLine(QLineF(viewport_w - 22.0, 22.0, viewport_w - 22.0, 8.0))
    painter.drawLine(QLineF(viewport_w - 26.0, 12.0, viewport_w - 22.0, 8.0))
    painter.drawLine(QLineF(viewport_w - 18.0, 12.0, viewport_w - 22.0, 8.0))
    painter.restore()


def draw_scale_bar(painter, viewport_h: int,
                   px_per_m: float, spacing_m: float) -> None:
    """Draw the grid-scale indicator (bar + label) in device coordinates.

    Called from a view's ``drawForeground`` with the grid spacing chosen by
    :func:`draw_grid`, so the bar length always equals exactly one grid cell.
    """
    if spacing_m <= 0 or px_per_m <= 0:
        return
    bar_px = spacing_m * px_per_m
    x0, y0 = 16.0, viewport_h - 16.0
    painter.save()
    painter.resetTransform()  # scene -> device coordinates
    pen = QPen(QColor(230, 235, 240), 2)
    painter.setPen(pen)
    painter.drawLine(QLineF(x0, y0, x0 + bar_px, y0))
    for x in (x0, x0 + bar_px):
        painter.drawLine(QLineF(x, y0 - 4, x, y0 + 4))
    label = f"{spacing_m:g} m"
    painter.setFont(QFont("DejaVu Sans Mono", 9))
    painter.setPen(QColor(230, 235, 240))
    painter.drawText(QPointF(x0 + bar_px + 8, y0 + 4), label)
    painter.restore()


def draw_grid(painter, rect: QRectF, px_per_m: float,
              high_contrast: bool = False) -> float:
    """Draw an adaptive metric grid in view background coordinates.

    Returns the chosen grid spacing in metres (for the scale indicator).
    Spacing follows a 1/2/5 decade progression targeting >= ~60 px cells.
    ``high_contrast`` is used over satellite imagery: lines are drawn with a
    dark halo underneath a brighter stroke so the grid stays legible on any
    background.
    """
    target_px = 60.0
    raw = target_px / max(px_per_m, 1e-9)
    exp = math.floor(math.log10(max(raw, 1e-9)))
    base = raw / (10 ** exp)
    for mult in (1.0, 2.0, 5.0, 10.0):
        if base <= mult:
            spacing = mult * 10 ** exp
            break
    else:  # pragma: no cover
        spacing = 10 ** (exp + 1)

    if high_contrast:
        passes = [
            (_cosmetic_pen(QColor(0, 0, 0, 140), 2.6),
             _cosmetic_pen(QColor(0, 0, 0, 170), 3.0)),
            (_cosmetic_pen(QColor(255, 255, 255, 150), 1.1),
             _cosmetic_pen(QColor(255, 255, 255, 220), 1.4)),
        ]
    else:
        passes = [(_cosmetic_pen(theme.C_GRID, 1.0),
                   _cosmetic_pen(theme.C_GRID_MAJOR, 1.0))]

    for pen_minor, pen_major in passes:
        x0 = math.floor(rect.left() / spacing) * spacing
        y0 = math.floor(rect.top() / spacing) * spacing
        i = 0
        x = x0
        while x <= rect.right():
            painter.setPen(pen_major if abs((x / spacing) % 5) < 1e-6 else pen_minor)
            painter.drawLine(QLineF(x, rect.top(), x, rect.bottom()))
            x += spacing
            i += 1
            if i > 400:
                break
        i = 0
        y = y0
        while y <= rect.bottom():
            painter.setPen(pen_major if abs((y / spacing) % 5) < 1e-6 else pen_minor)
            painter.drawLine(QLineF(rect.left(), y, rect.right(), y))
            y += spacing
            i += 1
            if i > 400:
                break
    return spacing


class FixPointsItem(QGraphicsItem):
    """Raw pinger fixes as constant-pixel dots, coloured by the filter's
    decision (``theme.fix_color``). One item draws every point: a cosmetic
    round pen of ``2 * radius_px`` turns each ``drawPoint`` into a dot of
    that pixel size at any zoom. ``pad_m`` (set by the view from its scale)
    keeps the bounding rect around the dots."""

    def __init__(self, z: float = 17.0, radius_px: float = 3.0) -> None:
        super().__init__()
        self.setZValue(z)
        self._radius = radius_px
        self._xy = np.empty((0, 2))
        self._codes = np.empty(0, dtype=int)
        self._groups: list[tuple[QColor, QPolygonF]] = []
        self._rect = QRectF()

    def set_points(self, xy: np.ndarray, codes, pad_m: float) -> None:
        self.prepareGeometryChange()
        self._xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        self._codes = np.asarray(codes, dtype=int).reshape(-1)
        # Polygons built once per change, not per repaint (pan / zoom).
        # Grey first, accepted last (on top).
        self._groups = [
            (theme.fix_color(code),
             QPolygonF([QPointF(float(x), float(y))
                        for x, y in self._xy[self._codes == code]]))
            for code in sorted(set(self._codes.tolist()), key=lambda c: (c < 3, -c))]
        if len(self._xy):
            lo, hi = self._xy.min(axis=0), self._xy.max(axis=0)
            self._rect = QRectF(lo[0] - pad_m, lo[1] - pad_m,
                                hi[0] - lo[0] + 2 * pad_m, hi[1] - lo[1] + 2 * pad_m)
        else:
            self._rect = QRectF()
        self.update()

    def point_count(self) -> int:
        return len(self._xy)

    def codes(self) -> list[int]:
        return [int(c) for c in self._codes]

    def boundingRect(self) -> QRectF:
        return self._rect

    def paint(self, painter, _option, _widget=None) -> None:
        for color, poly in self._groups:
            painter.setPen(_cosmetic_pen(color, 2.0 * self._radius))
            painter.drawPoints(poly)


class VertexDotsItem(QGraphicsItem):
    """(2026-11-26) The points of a polyline as constant-pixel squares of one colour
    (the safety way back's points, like the designer's handles; not interactive).
    ``pad_m`` keeps the bounding rect around the squares, as in FixPointsItem."""

    def __init__(self, color: QColor, z: float = 21.5, half_px: float = 3.0) -> None:
        super().__init__()
        self.setZValue(z)
        self._pen = QPen(color, 2.0 * half_px, Qt.PenStyle.SolidLine,
                         Qt.PenCapStyle.SquareCap)
        self._pen.setCosmetic(True)
        self._poly = QPolygonF()
        self._rect = QRectF()

    def set_points(self, xy: np.ndarray, pad_m: float) -> None:
        self.prepareGeometryChange()
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        self._poly = QPolygonF([QPointF(float(x), float(y)) for x, y in xy])
        if len(xy):
            lo, hi = xy.min(axis=0), xy.max(axis=0)
            self._rect = QRectF(lo[0] - pad_m, lo[1] - pad_m,
                                hi[0] - lo[0] + 2 * pad_m, hi[1] - lo[1] + 2 * pad_m)
        else:
            self._rect = QRectF()
        self.update()

    def point_count(self) -> int:
        return self._poly.count()

    def boundingRect(self) -> QRectF:
        return self._rect

    def paint(self, painter, _option, _widget=None) -> None:
        painter.setPen(self._pen)
        painter.drawPoints(self._poly)


class EllipseItem(QGraphicsEllipseItem):
    """The filtered pinger's 95 % uncertainty ellipse, in METRES (it scales
    with the map), placed and rotated from the estimate's own ``ellipse``
    block: semi-axes ``a`` (major) and ``b``, ``theta`` radians CCW from east
    of the major axis. The scene is ENU (y north), so a scene rotation of
    +degrees(theta) maps the major axis onto (cos theta, sin theta)."""

    def __init__(self, color: QColor, z: float = 18.0) -> None:
        super().__init__()
        self.setZValue(z)
        self.setPen(_cosmetic_pen(color, 1.4, Qt.PenStyle.DashLine))
        fill = QColor(color)
        fill.setAlpha(40)
        self.setBrush(QBrush(fill))
        self._geom: tuple[float, float, float, float, float] | None = None

    def set_ellipse(self, x: float, y: float, a: float, b: float, theta: float) -> None:
        a, b = max(float(a), 0.0), max(float(b), 0.0)
        self.setRect(QRectF(-a, -b, 2.0 * a, 2.0 * b))
        self.setPos(x, y)
        self.setRotation(math.degrees(theta))
        self._geom = (float(x), float(y), a, b, float(theta))

    def geometry(self) -> tuple[float, float, float, float, float] | None:
        """(x, y, a, b, theta) last placed, for tests."""
        return self._geom


class LinkAreaItem(QGraphicsPathItem):
    """(2026-12-02) Where the WiFi link to the Base Station was low: translucent red
    squares in scene metres (core/link.LinkArea cells, projected by the view), darker
    where it was BAD. No outline; under the paths and trails (z 9). Not a layer the
    operator can hide: Clear Paths empties it."""

    def __init__(self, z: float = 9.0) -> None:
        super().__init__()
        self.setZValue(z)
        self.setPen(QPen(Qt.PenStyle.NoPen))
        self.setBrush(QBrush(theme.C_LINK_WEAK))
        self._bad = QGraphicsPathItem(self)
        self._bad.setPen(QPen(Qt.PenStyle.NoPen))
        self._bad.setBrush(QBrush(theme.C_LINK_BAD))

    def set_cells(self, rects) -> None:
        """``rects``: [(x0, y0, x1, y1, rank)] in scene metres; rank 2 = BAD."""
        weak, bad = QPainterPath(), QPainterPath()
        weak.setFillRule(Qt.FillRule.WindingFill)
        bad.setFillRule(Qt.FillRule.WindingFill)
        for x0, y0, x1, y1, rank in rects:
            (bad if rank >= 2 else weak).addRect(
                QRectF(QPointF(x0, y0), QPointF(x1, y1)).normalized())
        self.setPath(weak)
        self._bad.setPath(bad)

    def cell_counts(self) -> tuple[int, int]:
        """(weak, bad) squares drawn (the smoke test reads it)."""
        return (self.path().elementCount() // 5, self._bad.path().elementCount() // 5)
