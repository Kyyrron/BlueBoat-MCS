"""Battery read-out estimated from the pack voltage (owner order, 2026-12-03). No Qt, no rclpy.

**Why not the autopilot's percentage.** ``/mavros/battery``'s ``percentage`` is
ArduPilot's ``battery_remaining``. For the BlueBoat's analog power sense (voltage and
current) ArduPilot computes it by coulomb counting: ``100 % x (1 - mAh consumed since the
autopilot booted / BATT_CAPACITY)``. It never measures the charge the pack had at boot,
so a part-discharged pack reads about 100 % after every autopilot boot and then counts
down from there. It is wrong in the dangerous direction (an operator saw 98 % on a pack
at 13 %). The recorded bags agree: on 2026-10-28 it read 57 % while the pack rested near
14.0 V (3.5 V per cell, a nearly empty 4S Li-ion), and its 1 % steps follow the
integrated current (about 16 Ah per 100 %), not the voltage.

**What the station shows instead.** One number, ``45 ± 10 %``, estimated from the voltage
per cell through a typical Li-ion (NMC) resting-voltage curve (``CURVE``), rounded to
5 % and coloured by level. Being a voltage reading, it is right after any boot. It is
taken from the **highest voltage of the last** ``BatteryConfig.peak_window_s`` seconds:
thrust sags the pack by up to about 1 V (14.0 V resting, 12.85 V at 16 A in the same
bag), and the highest recent value is the closest the stream comes to the resting
voltage. It can only read low, never high, so it errs on the safe side. The curve is a
generic one, not measured on the boat's pack, so the row carries its own ± (``uncertainty``):
``BatteryConfig.cell_v_uncertainty`` (±0.05 V/cell: curve, pack age, temperature, sag not
fully recovered) pushed through the curve at the current point, rounded up to 5 %. That is
±10 % in the flat middle of the curve and ±5 % near its ends. The voltage itself is in the
row's tooltip.
"""

from __future__ import annotations

import math
from collections import deque
from itertools import pairwise

LEVEL_OK = "ok"
LEVEL_LOW = "low"
LEVEL_CRITICAL = "critical"

#: Resting voltage per cell -> state of charge (%), a typical Li-ion NMC curve.
CURVE: tuple[tuple[float, float], ...] = (
    (3.30, 0.0), (3.45, 5.0), (3.55, 10.0), (3.65, 20.0), (3.72, 30.0),
    (3.78, 40.0), (3.83, 50.0), (3.88, 60.0), (3.94, 70.0), (4.01, 80.0),
    (4.08, 90.0), (4.20, 100.0),
)


class PeakWindow:
    """Highest pack voltage received over the last ``window_s`` seconds
    (station-clock reception times)."""

    def __init__(self, window_s: float) -> None:
        self.window_s = float(window_s)
        self._samples: deque[tuple[float, float]] = deque()

    def add(self, t: float, volts: float) -> float:
        """Record one reading and return the peak over the window ending at *t*."""
        self._samples.append((t, volts))
        while self._samples and t - self._samples[0][0] > self.window_s:
            self._samples.popleft()
        return max(v for _, v in self._samples)

    def clear(self) -> None:
        self._samples.clear()


def percent(volts: float | None, cfg) -> float | None:
    """State of charge (0..100) of a pack at *volts*, from ``CURVE``; None = unknown.

    *cfg* is a ``BatteryConfig`` (``cells``)."""
    if volts is None or cfg.cells <= 0:
        return None
    v = volts / cfg.cells
    if v <= CURVE[0][0]:
        return 0.0
    for (v0, p0), (v1, p1) in pairwise(CURVE):
        if v <= v1:
            return p0 + (p1 - p0) * (v - v0) / (v1 - v0)
    return 100.0


def level(pct: float | None, cfg) -> str | None:
    """``LEVEL_*`` of a pack at *pct* % (``BatteryConfig.low_pct`` / ``critical_pct``)."""
    if pct is None:
        return None
    if pct < cfg.critical_pct:
        return LEVEL_CRITICAL
    if pct < cfg.low_pct:
        return LEVEL_LOW
    return LEVEL_OK


def uncertainty(volts: float | None, cfg) -> int | None:
    """The estimate's ± in % at *volts*: ``cfg.cell_v_uncertainty`` (V per cell) pushed
    through ``CURVE`` on both sides, the larger change, rounded up to 5 % (at least 5)."""
    pct = percent(volts, cfg)
    if pct is None:
        return None
    dv = cfg.cell_v_uncertainty * cfg.cells
    spread = max(abs(percent(volts + dv, cfg) - pct), abs(pct - percent(volts - dv, cfg)))
    return max(5, 5 * math.ceil(spread / 5 - 1e-9))


def text(pct: float, lvl: str | None, unc: int | None = None) -> str:
    """``"45 ± 10 %"`` (5 % steps); ``"10 ± 5 % RETURN"`` at the critical level."""
    shown = f"{5 * round(pct / 5):d} ± {unc:d} %" if unc else f"≈ {5 * round(pct / 5):d} %"
    return f"{shown} RETURN" if lvl == LEVEL_CRITICAL else shown


def tooltip(cfg, volts: float | None = None, volts_peak: float | None = None) -> str:
    """The Battery row's explanation, with the voltage now when there is one."""
    lines = []
    if volts is not None and cfg.cells > 0:
        lines.append(f"Pack {volts:.2f} V now ({volts / cfg.cells:.2f} V/cell, {cfg.cells}S).")
        if volts_peak is not None:
            lines.append(f"Highest of the last {cfg.peak_window_s:.0f} s: {volts_peak:.2f} V "
                         f"({volts_peak / cfg.cells:.2f} V/cell).")
        lines.append("")
    lines += [
        (f"Charge estimated from the voltage (typical Li-ion curve); the ± is "
         f"±{cfg.cell_v_uncertainty:.2f} V/cell through that curve,"),
        (f"taken from the highest voltage of the last {cfg.peak_window_s:.0f} s: "
         "thrust sags the pack, so it reads low under load, never high."),
        (f"Amber below {cfg.low_pct:.0f} %: plan the return. "
         f"Red below {cfg.critical_pct:.0f} %: come back now."),
        "Not the autopilot's %: that one counts the charge used since IT booted",
        "and starts near 100 % whatever the pack holds.",
    ]
    return "\n".join(lines)
