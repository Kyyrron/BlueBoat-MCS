"""Dark professional theme (QGroundControl-inspired).

Central palette + application stylesheet.  Map/plot colors are exposed as
constants so graphics items and painters share the exact same language.
"""

from __future__ import annotations

from PySide6.QtGui import QColor

# ------------------------------------------------------------------ palette
BG_DARK = "#14181d"
BG_PANEL = "#1c2128"
BG_RAISED = "#242b33"
BORDER = "#333c46"
TEXT = "#d7dde3"
TEXT_DIM = "#8a949e"
ACCENT = "#2f81f7"
ACCENT_DIM = "#1c4e8f"
OK = "#3fb950"
WARN = "#d29922"
ERR = "#f85149"
ESTOP = "#c93030"

# Map entity colors
C_ROBOT = QColor("#2f81f7")
C_ROBOT_TRACK = QColor("#2f81f7")
C_MISSION_PATH = QColor("#3fb950")
# The pinger (2026-11-24): the LEGACY algorithm keeps the orange family it
# always had; the FILTERED estimate is purple; raw fixes are coloured by the
# filter's decision (pinger_filter.DECISIONS).
C_PINGER = QColor("#f0883e")              # legacy pinger marker
C_PINGER_TRACK = QColor("#f0883e")        # legacy pinger trail
C_PINGER_FILTERED = QColor("#a371f7")     # filtered estimate marker
C_PINGER_FILTERED_TRACK = QColor("#a371f7")
C_PINGER_ELLIPSE = QColor("#a371f7")      # its 95 % uncertainty ellipse
C_FIX_ACCEPTED = QColor(OK)
C_FIX_DOWNWEIGHTED = QColor(WARN)
C_FIX_SET_ASIDE = QColor(ERR)
C_FIX_OTHER = QColor(TEXT_DIM)           # invalid, duplicate, initialising, reinit
# The run's safety way back (designer and station map; 2026-11-25).
C_SAFETY = QColor("#f0883e")
# The link guardian's Guardian Home (station map; 2026-11-26).
C_GUARDIAN_HOME = QColor("#3fb950")
# Where the WiFi link was low (station map; 2026-12-02): translucent red, darker
# where it was BAD.
C_LINK_WEAK = QColor(248, 81, 73, 60)
C_LINK_BAD = QColor(248, 81, 73, 120)
C_TARGET_LINE = QColor("#e3b341")
C_PREDICTED = QColor("#bc8cff")
C_MANUAL_TARGET = QColor("#ff6b9d")
C_GRID = QColor(255, 255, 255, 22)
C_GRID_MAJOR = QColor(255, 255, 255, 45)
C_MEASURE = QColor("#56d4dd")



def fix_color(code: int) -> QColor:
    """Colour of a raw fix by its decision code (pinger_filter.decision_code:
    0 accepted, 1 downweighted, 2 set_aside, anything else grey)."""
    return {0: C_FIX_ACCEPTED, 1: C_FIX_DOWNWEIGHTED,
            2: C_FIX_SET_ASIDE}.get(int(code), C_FIX_OTHER)


def floating_box_style(object_name: str, border: str = "1px solid #555") -> str:
    """Stylesheet of a translucent box floating over the map view."""
    return (f"QWidget#{object_name} {{ background-color: rgba(45, 45, 45, 230);"
            f" border: {border}; border-radius: 6px; }}")


STYLESHEET = f"""
QWidget {{
    background-color: {BG_DARK};
    color: {TEXT};
    font-family: "DejaVu Sans", "Segoe UI", sans-serif;
    font-size: 12px;
}}
QMainWindow::separator {{ background: {BORDER}; width: 2px; height: 2px; }}
QFrame#panel {{
    background-color: {BG_PANEL};
    border: 1px solid {BORDER};
    border-radius: 4px;
}}
QLabel#sectionTitle {{
    color: {TEXT_DIM};
    font-weight: bold;
    font-size: 11px;
    letter-spacing: 1px;
    padding: 4px 0px;
}}
QLabel#valueLabel {{ font-family: "DejaVu Sans Mono", monospace; }}
QLabel#hint {{ color: {TEXT_DIM}; font-size: 11px; }}
QGroupBox {{
    border: 1px solid {BORDER};
    border-radius: 4px;
    margin-top: 10px;
    background-color: {BG_PANEL};
    font-weight: bold;
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 8px; padding: 0 4px;
    color: {TEXT_DIM};
}}
QPushButton {{
    background-color: {BG_RAISED};
    border: 1px solid {BORDER};
    border-radius: 3px;
    padding: 6px 12px;
}}
QPushButton:hover {{ border-color: {ACCENT}; }}
QPushButton:pressed {{ background-color: {ACCENT_DIM}; }}
QPushButton:checked {{ background-color: {ACCENT_DIM}; border-color: {ACCENT}; }}
QPushButton:disabled {{ color: {TEXT_DIM}; background-color: {BG_PANEL}; }}
QPushButton#estopButton {{
    background-color: {ESTOP};
    color: white; font-weight: bold; font-size: 14px;
    border: 2px solid #7a1f1f; border-radius: 4px; padding: 8px 20px;
}}
QPushButton#estopButton:hover {{ background-color: #e04040; }}
QPushButton#launchButton {{ font-weight: bold; }}
QPushButton#runStartButton {{
    background-color: #1f6f34; color: white; font-weight: bold; font-size: 15px;
    border: 2px solid {OK}; border-radius: 5px; padding: 10px 12px;
}}
QPushButton#runStartButton:hover {{ background-color: #268a41; }}
QPushButton#runStartButton:disabled {{
    background-color: {BG_PANEL}; color: {TEXT_DIM}; border: 2px solid {BORDER};
}}
QPushButton#runStopButton {{
    background-color: #8a5a00; color: white; font-weight: bold; font-size: 15px;
    border: 2px solid {WARN}; border-radius: 5px; padding: 10px 12px;
}}
QPushButton#runStopButton:hover {{ background-color: #a86d00; }}
QPushButton#releaseEstopButton {{
    background-color: #5c4300; color: white; font-weight: bold;
    border: 2px solid {WARN}; border-radius: 4px; padding: 8px 14px;
}}
QPushButton#releaseEstopButton:hover {{ background-color: #7a5900; }}
QCheckBox {{ spacing: 6px; }}
QCheckBox::indicator {{ width: 14px; height: 14px; }}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit {{
    background-color: {BG_RAISED};
    border: 1px solid {BORDER};
    border-radius: 3px;
    padding: 4px;
    selection-background-color: {ACCENT_DIM};
}}
QComboBox::drop-down {{ border: none; width: 18px; }}
QScrollArea {{ border: none; }}
QScrollBar:vertical {{ background: {BG_PANEL}; width: 10px; }}
QScrollBar::handle:vertical {{ background: {BORDER}; border-radius: 4px; min-height: 24px; }}
QScrollBar:horizontal {{ background: {BG_PANEL}; height: 10px; }}
QScrollBar::handle:horizontal {{ background: {BORDER}; border-radius: 4px; min-width: 24px; }}
QToolTip {{ background-color: {BG_RAISED}; color: {TEXT}; border: 1px solid {BORDER}; }}
QStatusBar {{ background: {BG_PANEL}; border-top: 1px solid {BORDER}; }}
QSplitter::handle {{ background: {BORDER}; }}
QTabWidget::pane {{ border: 1px solid {BORDER}; }}
QTabBar::tab {{
    background: {BG_PANEL}; padding: 5px 12px; border: 1px solid {BORDER};
    border-bottom: none; border-top-left-radius: 3px; border-top-right-radius: 3px;
}}
QTabBar::tab:selected {{ background: {BG_RAISED}; }}
"""
