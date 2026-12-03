"""Ground-station look for the HTFP UI: design tokens (defined once, from the
GS design_system.css / dashboard theme), the Qt stylesheet built from them and
the pyqtgraph theme.

Widgets opt into styles with dynamic properties:
  QFrame[card="true"]            section card (16 px radius, panel background)
  QFrame[card="alt"]             inner panel (14 px radius, alt background)
  QLabel[role="title"|"heading"|"metricLabel"|"metricValue"|"muted"|"mono"]
  QLabel[badge="ok"|"warn"|"danger"|"info"|"muted"|"accent"]
  QLabel[notice="info"|"warn"|"danger"|"ok"]
  QPushButton[variant="success"|"warning"|"error"|"info"|"accent"]  (neutral by default)
  QPushButton[chip="true"]       small pill used for the steps strip / toggles
"""
from __future__ import annotations

from PyQt6 import QtCore, QtGui, QtWidgets

# --- colour tokens (GS default dark theme) ------------------------------------
APP_BACKGROUND = "#030712"
PANEL_BACKGROUND = "#0b1628"
PANEL_BACKGROUND_ALT = "#142033"
BORDER = "#314156"
BORDER_SOFT = "#1a2638"
TEXT_PRIMARY = "#edf3ff"
TEXT_SECONDARY = "#d3def1"
TEXT_MUTED = "#9fb0c7"
BUTTON_BACKGROUND = "#162235"
BUTTON_BORDER = "#42536d"
BUTTON_TEXT = "#f3f7ff"
FIELD_BACKGROUND = "#101c2b"
INFO_ACCENT = "#7cc6ff"
INFO_BACKGROUND = "#11233a"
INFO_TEXT = "#d8eeff"
SUCCESS_TEXT = "#6ee7b7"
SUCCESS_BACKGROUND = "#0f2f26"
WARNING_BORDER = "#f4b860"
WARNING_BACKGROUND = "#3a2a0f"
WARNING_TEXT = "#fde7b0"
ERROR_BORDER = "#f07c96"
ERROR_BACKGROUND = "#3a1620"
ERROR_TEXT = "#ffd1db"
NOTIFICATION_BORDER = "#4b8bff"
CALIBRATION_ACCENT = "#40d4c4"

# plot series
PLOT_KG1000 = "#22d3ee"
PLOT_CH0 = "#f59e0b"
PLOT_IADC = "#a78bfa"

# --- scale ----------------------------------------------------------------------
SPACE = (4, 8, 12, 16, 24, 32)
RADIUS_SM, RADIUS, RADIUS_LG, RADIUS_SECTION = 8, 10, 14, 16
TEXT_XS, TEXT_SM, TEXT_MD, TEXT_LG, TEXT_XL = 12, 13, 15, 18, 22
CONTROL_HEIGHT = 44

UI_FONTS = ["SF Pro Text", ".AppleSystemUIFont", "Segoe UI", "Roboto", "Noto Sans", "Ubuntu", "Cantarell",
            "Helvetica Neue", "Arial"]
MONO_FONTS = ["SF Mono", "Menlo", "Monaco", "Consolas", "DejaVu Sans Mono", "Liberation Mono"]


def _first_available(families: list[str], fallback: QtGui.QFont) -> str:
    have = set(QtGui.QFontDatabase.families())
    for f in families:
        if f in have:
            return f
    return fallback.family()


def mono_family() -> str:
    return _first_available(MONO_FONTS, QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))


def ui_family() -> str:
    return _first_available(UI_FONTS, QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.GeneralFont))


def _variant(name: str, border: str, text: str, bg: str) -> str:
    return f"""
QPushButton[variant="{name}"] {{ border-color: {border}; color: {text}; background: {bg}; }}
QPushButton[variant="{name}"]:checked {{ background: {border}; color: {APP_BACKGROUND}; }}
"""


def stylesheet() -> str:
    mono = mono_family()
    ui = ui_family()
    return f"""
* {{ font-family: "{ui}"; }}
QWidget {{ color: {TEXT_PRIMARY}; font-size: {TEXT_MD - 1}px; }}
QMainWindow, QDialog, QWidget#appRoot {{ background: {APP_BACKGROUND}; }}
QScrollArea, QScrollArea > QWidget > QWidget {{ background: transparent; border: none; }}
QToolTip {{ background: {PANEL_BACKGROUND_ALT}; color: {TEXT_PRIMARY}; border: 1px solid {BORDER};
            padding: 6px 8px; border-radius: {RADIUS_SM}px; }}

QFrame[card="true"] {{ background: {PANEL_BACKGROUND}; border: 1px solid {BORDER}; border-radius: {RADIUS_SECTION}px; }}
QFrame[card="alt"] {{ background: {PANEL_BACKGROUND_ALT}; border: 1px solid {BORDER_SOFT}; border-radius: {RADIUS_LG}px; }}
QFrame[card="metric"] {{ background: {PANEL_BACKGROUND_ALT}; border: 1px solid {BORDER_SOFT}; border-radius: {RADIUS}px; }}
QFrame[card] QLabel {{ background: transparent; border: none; }}
QFrame[divider="true"] {{ background: {BORDER_SOFT}; border: none; max-height: 1px; min-height: 1px; }}

QLabel[role="title"] {{ font-size: {TEXT_XL}px; font-weight: 700; color: {TEXT_PRIMARY}; }}
QLabel[role="heading"] {{ font-size: {TEXT_MD}px; font-weight: 700; color: {TEXT_PRIMARY}; }}
QLabel[role="section"] {{ font-size: {TEXT_XS}px; font-weight: 700; color: {TEXT_MUTED}; letter-spacing: 1px; }}
QLabel[role="metricLabel"] {{ font-size: 11px; font-weight: 700; color: {TEXT_MUTED}; letter-spacing: 1px; }}
QLabel[role="metricValue"] {{ font-family: "{mono}"; font-size: 14px; font-weight: 700; color: {TEXT_PRIMARY}; }}
QLabel[role="bigValue"] {{ font-family: "{mono}"; font-size: {TEXT_XL}px; font-weight: 600; color: {TEXT_PRIMARY}; }}
QLabel[role="muted"] {{ font-size: {TEXT_SM}px; color: {TEXT_MUTED}; }}
QLabel[role="secondary"] {{ font-size: {TEXT_SM}px; color: {TEXT_SECONDARY}; }}
QLabel[role="mono"] {{ font-family: "{mono}"; font-size: {TEXT_SM}px; color: {TEXT_SECONDARY}; }}

QLabel[badge], QFrame[card] QLabel[badge] {{ border-radius: 11px; padding: 2px 10px; font-size: 11px; font-weight: 700; letter-spacing: 1px;
                 min-height: 18px; border: 1px solid {BORDER}; background: {PANEL_BACKGROUND_ALT}; color: {TEXT_MUTED}; }}
QLabel[badge="ok"], QFrame[card] QLabel[badge="ok"] {{ color: {SUCCESS_TEXT}; border-color: {SUCCESS_TEXT}; background: {SUCCESS_BACKGROUND}; }}
QLabel[badge="info"], QFrame[card] QLabel[badge="info"] {{ color: {INFO_TEXT}; border-color: {INFO_ACCENT}; background: {INFO_BACKGROUND}; }}
QLabel[badge="warn"], QFrame[card] QLabel[badge="warn"] {{ color: {WARNING_TEXT}; border-color: {WARNING_BORDER}; background: {WARNING_BACKGROUND}; }}
QLabel[badge="danger"], QFrame[card] QLabel[badge="danger"] {{ color: {ERROR_TEXT}; border-color: {ERROR_BORDER}; background: {ERROR_BACKGROUND}; }}
QLabel[badge="accent"], QFrame[card] QLabel[badge="accent"] {{ color: {CALIBRATION_ACCENT}; border-color: {CALIBRATION_ACCENT}; background: #0d2b2b; }}
QLabel[badge="on"], QFrame[card] QLabel[badge="on"] {{ color: {APP_BACKGROUND}; border-color: {WARNING_BORDER}; background: {WARNING_BORDER}; }}

QLabel[notice], QFrame[card] QLabel[notice] {{ border-radius: {RADIUS}px; padding: 8px 12px; font-size: {TEXT_SM}px; border: 1px solid {BORDER};
                  background: {PANEL_BACKGROUND_ALT}; color: {TEXT_PRIMARY}; }}
QLabel[notice="info"], QFrame[card] QLabel[notice="info"] {{ border-color: {NOTIFICATION_BORDER}; background: {INFO_BACKGROUND}; color: {INFO_TEXT}; }}
QLabel[notice="ok"], QFrame[card] QLabel[notice="ok"] {{ border-color: {SUCCESS_TEXT}; background: {SUCCESS_BACKGROUND}; color: {SUCCESS_TEXT}; }}
QLabel[notice="warn"], QFrame[card] QLabel[notice="warn"] {{ border-color: {WARNING_BORDER}; background: {WARNING_BACKGROUND}; color: {WARNING_TEXT}; }}
QLabel[notice="danger"], QFrame[card] QLabel[notice="danger"] {{ border-color: {ERROR_BORDER}; background: {ERROR_BACKGROUND}; color: {ERROR_TEXT}; }}

QPushButton {{ background: {BUTTON_BACKGROUND}; color: {BUTTON_TEXT}; border: 1px solid {BUTTON_BORDER};
               border-radius: 22px; padding: 6px 16px; min-height: 30px; font-size: 14px; font-weight: 600; }}
QPushButton:hover {{ border-color: {INFO_ACCENT}; }}
QPushButton:pressed {{ background: {PANEL_BACKGROUND_ALT}; }}
QPushButton:checked {{ background: {INFO_BACKGROUND}; border-color: {INFO_ACCENT}; color: {INFO_TEXT}; }}
QPushButton:disabled {{ color: #5d6b80; border-color: #273445; background: #0f1928; }}
QPushButton:focus {{ outline: none; border-color: {INFO_ACCENT}; }}
{_variant("success", SUCCESS_TEXT, SUCCESS_TEXT, BUTTON_BACKGROUND)}
{_variant("warning", WARNING_BORDER, WARNING_TEXT, BUTTON_BACKGROUND)}
{_variant("error", ERROR_BORDER, ERROR_TEXT, BUTTON_BACKGROUND)}
{_variant("info", INFO_ACCENT, INFO_TEXT, BUTTON_BACKGROUND)}
{_variant("accent", CALIBRATION_ACCENT, CALIBRATION_ACCENT, BUTTON_BACKGROUND)}
QPushButton[variant]:disabled {{ color: #5d6b80; border-color: #273445; background: #0f1928; }}
QPushButton[variant="danger-solid"] {{ background: {ERROR_BACKGROUND}; border-color: {ERROR_BORDER}; color: {ERROR_TEXT}; }}
QPushButton[chip="true"] {{ min-height: 20px; padding: 4px 10px; border-radius: 15px; font-size: {TEXT_XS}px;
                            border-color: {BORDER_SOFT}; color: {TEXT_SECONDARY}; background: transparent; }}
QPushButton[chip="true"]:checked {{ border-color: {CALIBRATION_ACCENT}; color: {CALIBRATION_ACCENT}; background: #0d2b2b; }}
QPushButton[direction="true"] {{ text-align: left; padding: 10px 14px; border-radius: {RADIUS_LG}px; min-height: 52px;
                                 background: transparent; color: {TEXT_SECONDARY}; border-color: {BORDER}; }}
QPushButton[direction="true"]:checked {{ border: 2px solid {CALIBRATION_ACCENT}; background: #0d2b2b; color: {TEXT_PRIMARY}; }}
QPushButton[segment="true"] {{ border-radius: {RADIUS}px; padding: 6px 14px; }}
QPushButton[segment="true"]:checked {{ border-color: {CALIBRATION_ACCENT}; color: {CALIBRATION_ACCENT}; background: #0d2b2b; }}

QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {{
    background: {FIELD_BACKGROUND}; color: {TEXT_PRIMARY}; border: 1px solid {BUTTON_BORDER};
    border-radius: {RADIUS}px; padding: 0 10px; min-height: 42px; font-size: 14px;
    selection-background-color: {NOTIFICATION_BORDER}; }}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{ border-color: {INFO_ACCENT}; }}
QLineEdit:disabled, QSpinBox:disabled, QComboBox:disabled {{ color: #5d6b80; border-color: #273445; }}
QLineEdit[mono="true"] {{ font-family: "{mono}"; }}
QSpinBox::up-button, QSpinBox::down-button, QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {{ width: 0; border: none; }}
QComboBox::drop-down {{ border: none; width: 24px; }}
QComboBox QAbstractItemView {{ background: {PANEL_BACKGROUND_ALT}; color: {TEXT_PRIMARY}; border: 1px solid {BORDER};
                               selection-background-color: {INFO_BACKGROUND}; }}
QCheckBox {{ color: {TEXT_SECONDARY}; spacing: 8px; font-size: {TEXT_SM + 1}px; }}
QCheckBox::indicator {{ width: 18px; height: 18px; border-radius: 5px; border: 1px solid {BUTTON_BORDER}; background: {FIELD_BACKGROUND}; }}
QCheckBox::indicator:checked {{ background: {INFO_ACCENT}; border-color: {INFO_ACCENT}; }}
QSlider::groove:horizontal {{ height: 4px; background: {BORDER}; border-radius: 2px; }}
QSlider::handle:horizontal {{ background: {INFO_ACCENT}; width: 16px; height: 16px; margin: -6px 0; border-radius: 8px; }}
QSlider::sub-page:horizontal {{ background: {INFO_ACCENT}; border-radius: 2px; }}

QTableWidget {{ background: {PANEL_BACKGROUND}; alternate-background-color: {PANEL_BACKGROUND_ALT}; color: {TEXT_PRIMARY};
                border: 1px solid {BORDER_SOFT}; border-radius: {RADIUS}px; gridline-color: {BORDER_SOFT};
                font-family: "{mono}"; font-size: {TEXT_SM}px; selection-background-color: {INFO_BACKGROUND}; }}
QHeaderView::section {{ background: {PANEL_BACKGROUND_ALT}; color: {TEXT_MUTED}; border: none; border-bottom: 1px solid {BORDER};
                        padding: 6px 8px; font-size: 11px; font-weight: 700; }}
QTableCornerButton::section {{ background: {PANEL_BACKGROUND_ALT}; border: none; }}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 2px; }}
QScrollBar::handle:vertical {{ background: {BORDER}; border-radius: 4px; min-height: 24px; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 2px; }}
QScrollBar::handle:horizontal {{ background: {BORDER}; border-radius: 4px; min-width: 24px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; }}
QMessageBox, QInputDialog {{ background: {PANEL_BACKGROUND}; }}
QMessageBox QLabel {{ color: {TEXT_PRIMARY}; }}
"""


def apply(app: QtWidgets.QApplication) -> None:
    """Apply the stylesheet, palette, fonts and pyqtgraph defaults."""
    font = QtGui.QFont(ui_family())
    font.setPixelSize(TEXT_MD - 1)
    app.setFont(font)
    pal = app.palette()
    for role, colour in ((QtGui.QPalette.ColorRole.Window, APP_BACKGROUND),
                         (QtGui.QPalette.ColorRole.Base, FIELD_BACKGROUND),
                         (QtGui.QPalette.ColorRole.AlternateBase, PANEL_BACKGROUND_ALT),
                         (QtGui.QPalette.ColorRole.Text, TEXT_PRIMARY),
                         (QtGui.QPalette.ColorRole.WindowText, TEXT_PRIMARY),
                         (QtGui.QPalette.ColorRole.Button, BUTTON_BACKGROUND),
                         (QtGui.QPalette.ColorRole.ButtonText, BUTTON_TEXT),
                         (QtGui.QPalette.ColorRole.Highlight, NOTIFICATION_BORDER),
                         (QtGui.QPalette.ColorRole.ToolTipBase, PANEL_BACKGROUND_ALT),
                         (QtGui.QPalette.ColorRole.ToolTipText, TEXT_PRIMARY)):
        pal.setColor(role, QtGui.QColor(colour))
    app.setPalette(pal)
    app.setStyleSheet(stylesheet())
    try:
        import pyqtgraph as pg
        pg.setConfigOptions(antialias=True, background=PANEL_BACKGROUND, foreground=TEXT_MUTED)
    except Exception:
        pass


def style_plot(plot_item, *, title: str = "", left: str = "", bottom: str = "") -> None:
    """GS look for a pyqtgraph PlotItem: soft grid, muted axes, mono tick text."""
    import pyqtgraph as pg
    mono = QtGui.QFont(mono_family())
    mono.setPixelSize(TEXT_XS)
    for name in ("left", "bottom"):
        ax = plot_item.getAxis(name)
        ax.setPen(pg.mkPen(BORDER))
        ax.setTextPen(pg.mkPen(TEXT_MUTED))
        ax.setTickFont(mono)
        # Plain numbers: enableAutoSIPrefix(False) still computes one last prefix
        # from the current range, so switch it off directly.
        ax.autoSIPrefix = False
        ax.autoSIPrefixScale = 1.0
        ax.labelUnitPrefix = ""
    plot_item.showGrid(x=True, y=True, alpha=0.18)
    if title:
        plot_item.setTitle(f"<span style='color:{TEXT_PRIMARY};font-size:{TEXT_MD}px;font-weight:700'>{title}</span>")
    if left:
        plot_item.setLabel("left", f"<span style='color:{TEXT_MUTED};font-size:{TEXT_XS}px'>{left}</span>")
    if bottom:
        plot_item.setLabel("bottom", f"<span style='color:{TEXT_MUTED};font-size:{TEXT_XS}px'>{bottom}</span>")


def repolish(w: QtWidgets.QWidget) -> None:
    """Re-apply the stylesheet after changing a dynamic property."""
    st = w.style()
    st.unpolish(w)
    st.polish(w)
    w.update()


def set_prop(w: QtWidgets.QWidget, name: str, value) -> None:
    if w.property(name) != value:
        w.setProperty(name, value)
        repolish(w)


# --- small widget helpers shared by both windows ---------------------------------

def card(kind: str = "true") -> QtWidgets.QFrame:
    f = QtWidgets.QFrame()
    f.setProperty("card", kind)
    return f


def label(text: str = "", role: str | None = None, *, badge: str | None = None,
          notice: str | None = None) -> QtWidgets.QLabel:
    lab = QtWidgets.QLabel(text)
    if role:
        lab.setProperty("role", role)
    if badge:
        lab.setProperty("badge", badge)
    if notice:
        lab.setProperty("notice", notice)
        lab.setWordWrap(True)
    return lab


def button(text: str, variant: str | None = None, *, checkable: bool = False, **props) -> QtWidgets.QPushButton:
    b = QtWidgets.QPushButton(text)
    if variant:
        b.setProperty("variant", variant)
    for k, v in props.items():
        b.setProperty(k, v)
    b.setCheckable(checkable)
    b.setCursor(QtGui.QCursor(QtCore.Qt.CursorShape.PointingHandCursor))
    b.setMinimumHeight(CONTROL_HEIGHT if not props.get("chip") else 30)
    return b


class Metric(QtWidgets.QFrame):
    """Metric card: 11 px uppercase muted label over a 14 px bold mono value."""

    def __init__(self, title: str, value: str = "—", *, tooltip: str = "", parent=None) -> None:
        super().__init__(parent)
        self.setProperty("card", "metric")
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(SPACE[2], SPACE[1], SPACE[2], SPACE[1])
        lay.setSpacing(2)
        self.title = label(title.upper(), "metricLabel")
        self.value = label(value, "metricValue")
        self.value.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.title)
        lay.addWidget(self.value)
        if tooltip:
            self.setToolTip(tooltip)

    def set(self, text: str, tone: str | None = None) -> None:
        self.value.setText(text)
        colour = {"ok": SUCCESS_TEXT, "warn": WARNING_BORDER, "danger": ERROR_BORDER, "info": INFO_ACCENT,
                  "accent": CALIBRATION_ACCENT, "muted": TEXT_MUTED}.get(tone or "", "")
        self.value.setStyleSheet(f"color: {colour};" if colour else "")
