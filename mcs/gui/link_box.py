"""Floating SIGNAL STRENGTH box — the boat's WiFi link to the Base Station
(owner order, 2026-12-02).

Top-left of the map, beside the GUARDIAN box of the left column; shown only in a
real-robot session (the SEA STATE and REPLAY boxes, which use the same corner, never
show in one). The rules are Qt-free in ``mcs.core.link``; this widget only draws what
the main window hands it:

* a bar from 0 % (left, red) to 100 % (right, green) filled to the signal strength,
  in the level's colour, with ticks at the WEAK / FAIR / GOOD edges;
* the POC's line: ``-68 dBm · 64 % · FAIR`` (GOOD / FAIR / WEAK - risky /
  BAD - loss likely / NO BOAT on the WiFi / NO DATA);
* rows Heartbeat (the autopilot's, SILENT after 3 s), Auto-return (the weak-link
  return's state), Router (why there is no data, several stations);
* **Motors back ON** after a cancelled or unconfirmed return (``enable``);
* (2026-12-02) **Take back control** while the guardian drives the boat (a weak-link
  return or a link-loss takeover), highlighted once the link is fine: one press;
* a small **?** beside the level line: the window that sums up every behaviour of the
  boat and edits the laptop-side settings (``dialogs/link_help_dialog.py``).
"""

from __future__ import annotations

import re

from PySide6.QtCore import QRectF, Qt, Signal
from PySide6.QtGui import QColor, QLinearGradient, QPainter, QPen
from PySide6.QtWidgets import (
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from mcs.core.link import LinkSample, pct
from mcs.gui import theme
from mcs.gui.widgets import CollapsibleSection

_BOX_W = 300                   # minimum width: the box grows to show every text whole
_LEVEL_COLOUR = {"ok": theme.OK, "warn": theme.WARN, "err": theme.ERR,
                 "info": theme.TEXT, "off": theme.TEXT_DIM}

# (2026-12-03, owner order) Short wording for the box: the rules' full sentences
# (mcs.core.link, the companion) stay unchanged and are the tooltips; only what the box
# shows is shortened. First match wins; no match = the text as it is.
_SHORT: list[tuple[re.Pattern, str]] = [(re.compile(p), r) for p, r in (
    # signal line
    (r"^(.* · )WEAK - risky$", r"\1WEAK"),
    (r"^(.* · )BAD - loss likely$", r"\1BAD"),
    (r"^0 % · NO BOAT on the WiFi$", "NO BOAT on WiFi"),
    # Auto-return row
    (r"^RETURNING — link fine: Take back control$", "RETURNING · link fine"),
    (r"^RETURNING — the guardian drives home$", "RETURNING home"),
    (r"^RETURNING — ordering the guardian…$", "ordering return…"),
    (r"^taking back control…$", "handing back…"),
    (r"^TAKEN OVER — link fine: Take back control$", "TAKEN OVER · link fine"),
    (r"^TAKEN OVER \(link lost\) — the guardian drives home$", "TAKEN OVER · going home"),
    (r"^motors held — Motors back ON$", "motors held"),
    (r"^off: real-robot sessions only$", "off (real boat only)"),
    (r"^off: auto-return off in the config.*$", "off (config)"),
    (r"^off: guardian companion not reporting$", "off: no guardian.py"),
    (r"^off: old script on the autopilot.*$", "off: old script"),
    (r"^off: E-STOP latched$", "off: E-STOP"),
    (r"^off: boat disarmed$", "off: disarmed"),
    (r"^off: cancelled by the operator.*$", "off: cancelled"),
    (r"^waiting for the link report and the heartbeat$", "waiting…"),
    (r"^BAD — return in (\d+) s$", r"BAD · return in \1 s"),
    (r"^armed — after (\S+) s BAD$", r"armed · \1 s BAD"),
    # Router row
    (r"^router login refused.*$", "login refused"),
    (r"^router unreachable.*$", "unreachable"),
    (r"^router not polled.*$", "not polled"),
    (r"^router reading (\d+) s old$", r"reading \1 s old"),
    (r"^no router reading yet$", "no reading yet"),
    (r"^no signal strength in the router's report$", "no signal value"),
    (r"^guardian companion not reporting$", "no guardian.py"),
    (r"^older guardian companion: no link report$", "old guardian.py"),
    (r"^router: boat not on the Base Station WiFi$", "boat not on WiFi"),
    (r"^router: waiting for the first reading$", "waiting…"),
    (r"^router: ([^:(]+?)\s*[:(].*$", r"\1"),     # first phrase of an unexpected error
    (r"^router: (.*)$", r"\1"),
    (r"^(\d+) stations on the Base Station WiFi: set the boat's MAC$", r"\1 stations: set boat_mac"),
    (r"^read · (\d+ stations?) on the WiFi$", r"ok · \1"),
)]


def short_text(text: str) -> str:
    """What the box shows for ``text`` (its tooltip keeps ``text``)."""
    for pattern, repl in _SHORT:
        if pattern.match(text):
            return pattern.sub(repl, text, count=1)
    return text


class SignalBar(QWidget):
    """0-100 % bar: a faint red-to-green track, filled in the level's colour."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setFixedHeight(18)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.value: int | None = None        # None = no data (grey, empty)
        self.colour = QColor(theme.TEXT_DIM)
        self.ticks: list[int] = []            # % of the level edges

    def set_state(self, value: int | None, colour: str, ticks: list[int]) -> None:
        colour_q = QColor(colour)
        if (value, colour_q.name(), ticks) != (self.value, self.colour.name(), self.ticks):
            self.value, self.colour, self.ticks = value, colour_q, list(ticks)
            self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        track = QLinearGradient(r.topLeft(), r.topRight())
        dim_red, dim_green = QColor(theme.ERR), QColor(theme.OK)
        dim_red.setAlpha(50)
        dim_green.setAlpha(50)
        track.setColorAt(0.0, dim_red)
        track.setColorAt(1.0, dim_green)
        p.setPen(QPen(QColor(theme.BORDER), 1.0))
        p.setBrush(track)
        p.drawRoundedRect(r, 4, 4)
        if self.value is not None and self.value > 0:
            fill = QRectF(r.left(), r.top(), r.width() * min(100, self.value) / 100.0,
                          r.height())
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(self.colour)
            p.drawRoundedRect(fill, 4, 4)
        p.setPen(QPen(QColor(theme.TEXT_DIM), 1.0))
        for t in self.ticks:
            x = r.left() + r.width() * t / 100.0
            p.drawLine(int(x), int(r.top()), int(x), int(r.top() + 4))
            p.drawLine(int(x), int(r.bottom() - 4), int(x), int(r.bottom()))
        p.end()


class FloatingLinkBox(QWidget):
    """Floating widget showing the WiFi link and the weak-link return."""

    motors_on_clicked = Signal()
    take_back_clicked = Signal()
    help_clicked = Signal()

    _ROWS = ("Heartbeat", "Auto-return", "Router")

    def __init__(self, cfg, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._cfg = cfg
        self.setObjectName("floatingLinkBox")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setStyleSheet(theme.floating_box_style("floatingLinkBox"))
        self.setFixedWidth(_BOX_W)     # (2026-12-03) re-set to the widest text: _fit_width

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        sec = CollapsibleSection("SIGNAL STRENGTH")

        self.bar = SignalBar()
        sec.add_widget(self.bar)
        self.level_label = QLabel("NO DATA")
        self.level_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.level_label.setObjectName("valueLabel")
        self.help_btn = QToolButton()
        self.help_btn.setText("?")
        self.help_btn.setFixedSize(22, 22)
        self.help_btn.setToolTip("What the boat does when the link weakens or breaks "
                                 "(all its behaviours), and the link settings")
        self.help_btn.clicked.connect(self.help_clicked.emit)
        level_row = QWidget()
        lr = QHBoxLayout(level_row)
        lr.setContentsMargins(0, 0, 0, 0)
        lr.addSpacing(22)                    # keeps the level text centred
        lr.addWidget(self.level_label, 1)
        lr.addWidget(self.help_btn)
        sec.add_widget(level_row)

        grid_host = QWidget()
        grid = QGridLayout(grid_host)
        grid.setContentsMargins(2, 2, 2, 2)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(4)
        self._values: dict[str, QLabel] = {}
        self._keys_w = 0                     # widest row name (fixed), for _fit_width
        for row, key in enumerate(self._ROWS):
            k = QLabel(key)
            self._keys_w = max(self._keys_w, k.sizeHint().width())
            k.setStyleSheet(f"color: {theme.TEXT_DIM};")
            v = QLabel("—")
            v.setObjectName("valueLabel")
            v.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            grid.addWidget(k, row, 0)
            grid.addWidget(v, row, 1)
            self._values[key] = v
        sec.add_widget(grid_host)

        self.motors_btn = QPushButton("Motors back ON")
        self.motors_btn.setToolTip(
            "Re-open the motor gate the weak-link return closed ('enable'). The boat "
            "then keeps station on its Manual Target.")
        self.motors_btn.clicked.connect(self.motors_on_clicked.emit)
        self.motors_btn.hide()
        sec.add_widget(self.motors_btn)

        self.take_back_btn = QPushButton("Take back control")
        self.take_back_btn.setToolTip(
            "One press: the guardian gives the boat back (MANUAL); it holds where it is, "
            "the run stays paused, the motors come back on. The guardian never does it "
            "by itself.")
        self.take_back_btn.clicked.connect(self.take_back_clicked.emit)
        self.take_back_btn.hide()
        sec.add_widget(self.take_back_btn)

        layout.addWidget(sec)
        self.setVisible(False)

    # ---------------------------------------------------------------- helpers
    def _set(self, key: str, text: str, level: str = "info") -> None:
        label = self._values[key]
        shown = short_text(text)
        if label.text() != shown:
            label.setText(shown)
        if label.toolTip() != text:
            label.setToolTip(text)
        style = f"color: {_LEVEL_COLOUR.get(level, theme.TEXT)};"
        if label.styleSheet() != style:
            label.setStyleSheet(style)

    def text_of(self, key: str) -> str:
        """Full text of a row (the smoke test reads it)."""
        return self._values[key].toolTip()

    # ---------------------------------------------------------------- refresh
    def update_view(self, s: LinkSample, auto_return: tuple[str, str],
                    motors_button: tuple[bool, bool, str],
                    take_back: tuple[bool, bool] = (False, False)) -> None:
        """``auto_return`` = (text, level); ``motors_button`` = (visible, enabled,
        tooltip when disabled); ``take_back`` = (visible, offered: the link is fine)."""
        visible, offered = take_back
        self.take_back_btn.setVisible(visible)
        style = (f"background: {theme.OK}; color: black; font-weight: bold;"
                 if offered else "")
        if self.take_back_btn.styleSheet() != style:
            self.take_back_btn.setStyleSheet(style)
        cfg = self._cfg
        level = s.colour_level()
        colour = _LEVEL_COLOUR[level]
        ticks = sorted({pct(cfg.bad_dbm), pct(cfg.fair_dbm), pct(cfg.good_dbm)})
        self.bar.set_state(s.pct, colour, ticks)
        full = s.text()
        text = short_text(full)
        style = f"color: {colour}; font-weight: bold; font-size: 15px;"
        if self.level_label.text() != text:
            self.level_label.setText(text)
        if self.level_label.toolTip() != full:
            self.level_label.setToolTip(full)
        if self.level_label.styleSheet() != style:
            self.level_label.setStyleSheet(style)

        self._set("Heartbeat", s.heartbeat_text(),
                  "err" if s.hb_silent else ("off" if s.hb_age is None else "ok"))
        self._set("Auto-return", *auto_return)
        if s.detail:
            self._set("Router", s.detail, "warn")
        elif s.warning:
            self._set("Router", s.warning, "warn")
        elif s.router:
            n = s.clients
            self._set("Router", f"read · {n} station{'s' if n != 1 else ''} on the WiFi", "ok")
        else:
            self._set("Router", "—", "off")

        visible, enabled, why = motors_button
        self.motors_btn.setVisible(visible)
        self.motors_btn.setEnabled(enabled)
        tip = ("Re-open the motor gate the weak-link return closed ('enable')."
               if enabled else why)
        if self.motors_btn.toolTip() != tip:
            self.motors_btn.setToolTip(tip)
        self._fit_width()
        self.adjustSize()

    def _fit_width(self) -> None:
        """(2026-12-03, owner order) The box as wide as its widest line, at least
        ``_BOX_W``: every text is shown whole, and the box narrows again after.
        Measured from the labels' own size hints (Qt's layouts cache theirs)."""
        pad = 6 + 6 + 4 + 12          # section margins, grid margins, slack
        keys = self._keys_w
        values = max(v.sizeHint().width() for v in self._values.values())
        level = 22 + self.level_label.sizeHint().width() + self.help_btn.width() + 12
        buttons = max(self.motors_btn.sizeHint().width(), self.take_back_btn.sizeHint().width())
        w = max(_BOX_W, pad + max(keys + 10 + values, level, buttons))
        if self.width() != w or self.minimumWidth() != w:
            self.setFixedWidth(w)
