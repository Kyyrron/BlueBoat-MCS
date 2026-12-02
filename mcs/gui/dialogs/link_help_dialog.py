"""The "?" window of the SIGNAL STRENGTH box (owner order, 2026-12-02).

Two tabs, non-modal (the map stays usable):

* **What the boat does** — every behaviour of the boat, the guardian and the weak-link
  return in a few lines: when, what, how control comes back (``core.link.
  behaviour_summary``, filled with the live settings and the autopilot's own timers as
  the guardian's Check read them).
* **Settings (laptop)** — the weak-link thresholds and timers (``core.link.SETTINGS``).
  They live on this laptop only (``config.json`` ``"link"``): nothing on the boat
  changes. **Apply and save** acts at once and keeps them for the next start
  (``settings.save_section``, every other key of the file kept). Below them, the boat's
  own two delays (the guardian script's LGRD_NEUTRAL / LGRD_TIMEOUT): **Apply guardian
  settings** asks for confirmation, has the companion write them on the autopilot and
  read them back (``guardian_params``), and says what came back; written, they are saved
  in ``config.json`` ``"guardian"`` and become what Check compares with and Apply settings
  writes.
"""

from __future__ import annotations

import html
import logging
from pathlib import Path

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QTabWidget,
    QTextBrowser,
    QVBoxLayout,
    QWidget,
)

from mcs.config.settings import GuardianConfig, LinkConfig, save_section
from mcs.core import link as lk
from mcs.gui import theme

_LOG = logging.getLogger(__name__)

#: The boat's delays the window edits (the companion checks the same ranges).
NEUTRAL_RANGE_S = (0.0, 60.0)
TIMEOUT_RANGE_S = (5.0, 120.0)


def guardian_delay_problem(neutral_s: float, timeout_s: float) -> str:
    """Why (neutral, takeover) cannot be written, or ''."""
    if not NEUTRAL_RANGE_S[0] <= neutral_s <= NEUTRAL_RANGE_S[1]:
        return f"neutral between {NEUTRAL_RANGE_S[0]:g} and {NEUTRAL_RANGE_S[1]:g} s"
    if not TIMEOUT_RANGE_S[0] <= timeout_s <= TIMEOUT_RANGE_S[1]:
        return f"takeover between {TIMEOUT_RANGE_S[0]:g} and {TIMEOUT_RANGE_S[1]:g} s"
    if neutral_s != 0 and neutral_s >= timeout_s:
        return "the neutral delay must be shorter than the takeover (or 0 = off)"
    return ""


class LinkHelpDialog(QDialog):
    """Summary of the boat's behaviours + the laptop-side weak-link settings."""

    settings_applied = Signal(list)       # the LinkConfig field names that changed
    guardian_apply_requested = Signal(float, float)   # neutral s, takeover s

    def __init__(self, cfg: LinkConfig, config_path: Path | None = None,
                 parent: QWidget | None = None,
                 guardian_cfg: GuardianConfig | None = None) -> None:
        super().__init__(parent)
        self._cfg = cfg
        self._gcfg = guardian_cfg if guardian_cfg is not None else GuardianConfig()
        self._pending: tuple[float, float] | None = None
        self.config_path = config_path    # None: applied for this session only
        self._boat: tuple[float | None, float | None] = (None, None)
        self.setWindowTitle("What the boat does — and the link settings")
        self.setModal(False)
        self.setMinimumSize(780, 560)

        layout = QVBoxLayout(self)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)

        # ---- tab 1: the summary
        self.summary = QTextBrowser()
        self.summary.setOpenLinks(False)
        self.tabs.addTab(self.summary, "What the boat does")

        # ---- tab 2: the laptop-side settings
        page = QWidget()
        pv = QVBoxLayout(page)
        hint = QLabel(
            "These live on this laptop only (config.json, \"link\"): nothing on the boat "
            "changes. <b>Apply and save</b> acts at once and keeps them for the next start.")
        hint.setWordWrap(True)
        hint.setStyleSheet(f"color: {theme.TEXT_DIM};")
        pv.addWidget(hint)
        form = QFormLayout()
        self.fields: dict[str, QDoubleSpinBox | QCheckBox] = {}
        for name, label, unit, lo, hi, step, decimals in lk.SETTINGS:
            if not unit:
                w = QCheckBox("on")
            else:
                w = QDoubleSpinBox()
                w.setRange(lo, hi)
                w.setSingleStep(step)
                w.setDecimals(decimals)
                w.setSuffix(f" {unit}")
                w.setKeyboardTracking(False)
            self.fields[name] = w
            form.addRow(label, w)
        pv.addLayout(form)
        self.status = QLabel("")
        self.status.setWordWrap(True)
        pv.addWidget(self.status)
        row = QHBoxLayout()
        self.defaults_btn = QPushButton("Defaults")
        self.defaults_btn.setToolTip("Put the default values in the form (not applied yet).")
        self.defaults_btn.clicked.connect(self.load_defaults)
        self.revert_btn = QPushButton("Revert")
        self.revert_btn.setToolTip("Put the values in use back in the form.")
        self.revert_btn.clicked.connect(self.load_current)
        self.apply_btn = QPushButton("Apply and save")
        self.apply_btn.clicked.connect(self.apply_and_save)
        row.addWidget(self.defaults_btn)
        row.addWidget(self.revert_btn)
        row.addStretch(1)
        row.addWidget(self.apply_btn)
        pv.addLayout(row)

        # The boat's own delays: written on the autopilot by the guardian companion.
        box = QGroupBox("On the boat — the guardian script (written on the autopilot)")
        bv = QVBoxLayout(box)
        bform = QFormLayout()
        self.neutral_spin = QDoubleSpinBox()
        self.neutral_spin.setRange(*NEUTRAL_RANGE_S)
        self.neutral_spin.setDecimals(0)
        self.neutral_spin.setSuffix(" s")
        self.neutral_spin.setKeyboardTracking(False)
        self.neutral_spin.setToolTip("LGRD_NEUTRAL: laptop silent this long -> thrusters "
                                     "neutral (0 = never)")
        self.timeout_spin = QDoubleSpinBox()
        self.timeout_spin.setRange(*TIMEOUT_RANGE_S)
        self.timeout_spin.setDecimals(0)
        self.timeout_spin.setSuffix(" s")
        self.timeout_spin.setKeyboardTracking(False)
        self.timeout_spin.setToolTip("LGRD_TIMEOUT: laptop silent this long -> the guardian "
                                     "takes over and drives home")
        bform.addRow("Thrusters neutral after (no laptop)", self.neutral_spin)
        bform.addRow("Guardian takes over after (no laptop)", self.timeout_spin)
        bv.addLayout(bform)
        self.boat_label = QLabel()
        self.boat_label.setWordWrap(True)
        self.boat_label.setStyleSheet(f"color: {theme.TEXT_DIM};")
        bv.addWidget(self.boat_label)
        self.guardian_status = QLabel("")
        self.guardian_status.setWordWrap(True)
        bv.addWidget(self.guardian_status)
        grow = QHBoxLayout()
        grow.addStretch(1)
        self.guardian_btn = QPushButton("Apply guardian settings")
        self.guardian_btn.setToolTip(
            "Write both delays on the autopilot (asks first), read them back, and keep them "
            "on this laptop as the reference of Check and Apply settings. Not during a run "
            "or while the guardian drives.")
        self.guardian_btn.clicked.connect(self.apply_guardian)
        grow.addWidget(self.guardian_btn)
        bv.addLayout(grow)
        pv.addWidget(box)
        pv.addStretch(1)
        self.tabs.addTab(page, "Settings (laptop)")

        close = QPushButton("Close")
        close.clicked.connect(self.close)
        bottom = QHBoxLayout()
        bottom.addStretch(1)
        bottom.addWidget(close)
        layout.addLayout(bottom)

        self.load_current()
        self.refresh()

    # ---------------------------------------------------------------- form
    def _put(self, values: dict) -> None:
        for name, w in self.fields.items():
            if isinstance(w, QCheckBox):
                w.setChecked(bool(values[name]))
            else:
                w.setValue(float(values[name]))

    def form_values(self) -> dict:
        return {name: (w.isChecked() if isinstance(w, QCheckBox) else w.value())
                for name, w in self.fields.items()}

    def load_current(self) -> None:
        self._put(lk.settings_of(self._cfg))
        self._say("")
        if self._pending is None:
            self.neutral_spin.setValue(float(self._gcfg.neutral_s))
            self.timeout_spin.setValue(float(self._gcfg.timeout_s))

    def load_defaults(self) -> None:
        self._put(lk.settings_of(LinkConfig()))
        self._say("Defaults in the form: Apply and save to use them.", "warn")
        if self._pending is None:
            d = GuardianConfig()
            self.neutral_spin.setValue(d.neutral_s)
            self.timeout_spin.setValue(d.timeout_s)
            self._say_guardian("Default boat delays in the form: Apply guardian settings "
                               "to write them.", "warn")

    def _say(self, text: str, level: str = "ok") -> None:
        colour = {"ok": theme.OK, "warn": theme.WARN, "err": theme.ERR}[level]
        self.status.setStyleSheet(f"color: {colour};")
        self.status.setText(text)

    def apply_and_save(self) -> bool:
        values = self.form_values()
        problems = lk.validate_settings(values)
        if problems:
            self._say("Not applied: " + "; ".join(problems) + ".", "err")
            return False
        changed = lk.apply_settings(self._cfg, values)
        saved = ""
        if self.config_path is not None:
            try:
                save_section("link", {n: getattr(self._cfg, n) for n in lk.SETTING_NAMES},
                             Path(self.config_path))
                saved = f" and saved in {self.config_path}"
            except (OSError, ValueError) as exc:
                _LOG.warning("link settings not saved: %s", exc)
                self._say(f"Applied for this session, NOT saved: {exc}", "err")
                self.refresh()
                self.settings_applied.emit(changed)
                return True
        else:
            saved = " for this session (no config file)"
        self._say(("Applied" if changed else "Nothing changed; kept") + saved + ".", "ok")
        self.refresh()
        self.settings_applied.emit(changed)
        return True

    # ---------------------------------------------------------------- the boat's delays
    def _say_guardian(self, text: str, level: str = "ok") -> None:
        colour = {"ok": theme.OK, "warn": theme.WARN, "err": theme.ERR,
                  "info": theme.TEXT}[level]
        self.guardian_status.setStyleSheet(f"color: {colour};")
        self.guardian_status.setText(text)

    def _confirm_guardian(self, neutral_s: float, timeout_s: float) -> bool:
        """The confirmation (the smoke test replaces it)."""
        neutral = "never" if neutral_s == 0 else f"after {neutral_s:g} s"
        answer = QMessageBox.question(
            self, "Apply guardian settings",
            f"Write on the autopilot:\n\n  thrusters neutral {neutral} without the laptop "
            f"(LGRD_NEUTRAL = {neutral_s:g})\n  the guardian takes over after "
            f"{timeout_s:g} s (LGRD_TIMEOUT = {timeout_s:g})\n\nArduPilot's own failsafe "
            "(FS_GCS_TIMEOUT) is raised if it would fire first. They act at once.\n\n"
            "Write them now?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        return answer == QMessageBox.StandardButton.Yes

    def apply_guardian(self) -> bool:
        """Apply guardian settings: check, ask, then ask the main window to send them.
        True when the order went out (the result comes in ``show_guardian_result``)."""
        n, t = self.neutral_spin.value(), self.timeout_spin.value()
        problem = guardian_delay_problem(n, t)
        if problem:
            self._say_guardian(f"Not written: {problem}.", "err")
            return False
        if not self._confirm_guardian(n, t):
            self._say_guardian("Not written (cancelled).", "warn")
            return False
        self._pending = (n, t)
        self.guardian_btn.setEnabled(False)
        self._say_guardian("Writing to the autopilot…", "info")
        self.guardian_apply_requested.emit(n, t)
        return True

    def show_guardian_result(self, ok: bool, detail: str) -> None:
        """The companion's answer (or why it was not sent). Written: kept on this
        laptop (``config.json`` ``"guardian"``) and shown."""
        pending, self._pending = self._pending, None
        self.guardian_btn.setEnabled(True)
        if not ok or pending is None:
            self._say_guardian(f"NOT written: {detail}", "err")
            return
        self._gcfg.neutral_s, self._gcfg.timeout_s = pending
        saved = ""
        if self.config_path is not None:
            try:
                save_section("guardian", {"neutral_s": pending[0], "timeout_s": pending[1]},
                             Path(self.config_path))
                saved = f"; kept in {self.config_path}"
            except (OSError, ValueError) as exc:
                _LOG.warning("guardian delays not saved: %s", exc)
                saved = f"; NOT saved on this laptop ({exc})"
        self._say_guardian(f"Written on the autopilot — {detail}{saved}.",
                           "warn" if "NOT saved" in saved else "ok")
        self.set_boat(*pending)

    # ---------------------------------------------------------------- summary
    def set_boat(self, neutral_s: float | None, timeout_s: float | None) -> None:
        """The autopilot's LGRD_NEUTRAL / LGRD_TIMEOUT as the guardian's last Check read
        them (None: not read)."""
        self._boat = (neutral_s, timeout_s)
        self.refresh()

    def refresh(self) -> None:
        """Re-draw the summary with the settings in use and the boat's timers."""
        n, t = self._boat
        g = self._gcfg
        self.summary.setHtml(self.summary_html(n, t))
        chosen = (f"Chosen on this laptop: neutral {g.neutral_s:g} s, takeover "
                  f"{g.timeout_s:g} s (what Check compares with).")
        if n is None and t is None:
            self.boat_label.setText(f"{chosen} On the autopilot: not read yet (the "
                                    "GUARDIAN box's Check reads them).")
        else:
            same = (n is not None and t is not None and float(n) == g.neutral_s
                    and float(t) == g.timeout_s)
            self.boat_label.setText(
                f"{chosen} On the autopilot: neutral {_num(n)} s, takeover {_num(t)} s"
                + ("." if same else " — DIFFERENT: Apply guardian settings."))

    def summary_html(self, neutral_s=None, timeout_s=None) -> str:
        parts = [f"<div style='color:{theme.TEXT};'>"]
        fallback = (float(self._gcfg.neutral_s), float(self._gcfg.timeout_s))
        for title, rows in lk.behaviour_summary(self._cfg, neutral_s, timeout_s, fallback):
            parts.append(f"<p style='margin:10px 0 4px 0;'><b>{html.escape(title)}</b></p>")
            parts.append("<table width='100%' cellspacing='0' cellpadding='4' "
                         f"style='border-collapse:collapse; border:1px solid {theme.BORDER};'>")
            parts.append(f"<tr style='color:{theme.TEXT_DIM};'><td width='30%'>When</td>"
                         "<td width='42%'>What the boat does</td><td>Control back</td></tr>")
            for when, what, back in rows:
                parts.append(
                    f"<tr><td style='border-top:1px solid {theme.BORDER};'><b>"
                    f"{html.escape(when)}</b></td>"
                    f"<td style='border-top:1px solid {theme.BORDER};'>{html.escape(what)}</td>"
                    f"<td style='border-top:1px solid {theme.BORDER};'>{html.escape(back)}"
                    "</td></tr>")
            parts.append("</table>")
        if neutral_s is None or timeout_s is None:
            parts.append(f"<p style='color:{theme.TEXT_DIM};'>* the value chosen on this "
                         "laptop; the boat's own value is shown once the GUARDIAN box's "
                         "Check has read it.</p>")
        parts.append("</div>")
        return "".join(parts)

    def summary_text(self) -> str:
        """Plain text of the summary (the smoke test reads it)."""
        return self.summary.toPlainText()


def _num(v) -> str:
    return "?" if v is None else f"{float(v):g}"

