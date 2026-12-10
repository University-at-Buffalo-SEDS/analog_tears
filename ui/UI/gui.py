"""HTFP main window: board/link status strip, live plots, commands, recording,
launch files and calibration access. Styled with theme.py (ground-station look)."""
from __future__ import annotations

import hashlib
import hmac
import json
import math
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, Optional

import numpy as np
import pyqtgraph as pg
from PyQt6 import QtCore, QtWidgets

import control
import control_panel
import htfp_protocol as P
import gs_panel
import plot_overlay as PO
import theme as T
import ui_settings
from calibration import AD_RAIL_V, PT_V_PER_COUNT
from theme import Metric, button, card, label, set_prop

IGNITER_AUTH_FILE = Path(__file__).with_name("igniter_auth.json")

STATE_TONES = {0: "muted", 1: "warn", 2: "danger", 3: "warn", 4: "info"}
RADIO_TONES = {"ok": "ok", "fixed": "ok", "no_modem": "danger", "not_sik": "danger", "mismatch": "danger",
               "skipped": "muted", "pending": "muted", "running": "info", "no_profile": "warn"}
BOARD_RADIO_KEYS = {0: "pending", 1: "ok", 2: "fixed", 3: "no_modem", 4: "not_sik", 5: "mismatch"}
OUTPUT_NAMES = {"I": "Igniter", "P": "Pilot", "T": "Tanks", "S": "Spare"}


def _fmt_bytes(n: float) -> str:
    n = float(n)
    for unit in ("B", "kB", "MB", "GB"):
        if abs(n) < 1000 or unit == "GB":
            return f"{n:.0f} {unit}" if unit == "B" else f"{n:.1f} {unit}"
        n /= 1000.0
    return f"{n:.1f} GB"


def _fmt_age(s: Optional[float]) -> str:
    if s is None:
        return "—"
    if s < 1:
        return f"{s * 1000:.0f} ms"
    if s < 120:
        return f"{s:.1f} s"
    return f"{s / 60:.0f} min"


def _f(v: Optional[float], fmt: str, unit: str = "") -> str:
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "—"
    return format(v, fmt) + (f" {unit}" if unit else "")


# Width of every live (streaming) curve pen. Keep it at 1; see _build_plots.
LIVE_PEN_WIDTH = 1

class Series:
    """Fixed-capacity ring of float samples with a parallel time axis."""

    def __init__(self, capacity: int) -> None:
        self.cap = int(capacity)
        self.t = np.zeros(self.cap)
        self.y = np.zeros(self.cap)
        self.n = 0
        self.i = 0

    def clear(self) -> None:
        self.n = 0
        self.i = 0

    def extend(self, t: np.ndarray, y: np.ndarray) -> None:
        m = len(t)
        if m == 0:
            return
        if m >= self.cap:
            t, y, m = t[-self.cap:], y[-self.cap:], self.cap
        end = self.i + m
        if end <= self.cap:
            self.t[self.i:end] = t
            self.y[self.i:end] = y
        else:
            k = self.cap - self.i
            self.t[self.i:] = t[:k]
            self.y[self.i:] = y[:k]
            self.t[: m - k] = t[k:]
            self.y[: m - k] = y[k:]
        self.i = end % self.cap
        self.n = min(self.cap, self.n + m)

    def arrays(self) -> tuple[np.ndarray, np.ndarray]:
        if self.n < self.cap:
            return self.t[: self.n], self.y[: self.n]
        return np.concatenate((self.t[self.i:], self.t[: self.i])), np.concatenate((self.y[self.i:], self.y[: self.i]))

    def last(self) -> Optional[tuple[float, float]]:
        """(t, y) of the newest sample, None when empty."""
        if not self.n:
            return None
        k = (self.i - 1) % self.cap
        return float(self.t[k]), float(self.y[k])

    def window(self, seconds: float) -> tuple[np.ndarray, np.ndarray]:
        """The last `seconds` of samples. Copies only that window, never the
        whole ring (a full 10 min ring is 720k samples per series)."""
        if self.n < self.cap:
            t, y = self.t[: self.n], self.y[: self.n]
            if not len(t):
                return t, y
            i0 = int(np.searchsorted(t, t[-1] - seconds))
            return t[i0:], y[i0:]
        old_t, new_t = self.t[self.i:], self.t[: self.i]   # chronological: old then new
        last = new_t[-1] if self.i else old_t[-1]
        cut = last - seconds
        if self.i and new_t[0] <= cut:
            i0 = int(np.searchsorted(new_t, cut))
            return new_t[i0:], self.y[i0: self.i]
        k = int(np.searchsorted(old_t, cut))
        return (np.concatenate((old_t[k:], new_t)),
                np.concatenate((self.y[self.i + k:], self.y[: self.i])))


def ema(y: np.ndarray, alpha: float, state: Optional[float]) -> tuple[np.ndarray, Optional[float]]:
    out = np.empty_like(y)
    s = state
    for k, v in enumerate(y):
        if not math.isfinite(v):
            out[k] = v
            continue
        s = v if s is None else (1 - alpha) * s + alpha * v
        out[k] = s
    return out, s


class MainWindow(QtWidgets.QMainWindow):
    start_saving = QtCore.pyqtSignal(str)
    stop_saving = QtCore.pyqtSignal()
    pause_saving = QtCore.pyqtSignal(bool)
    save_last_10s = QtCore.pyqtSignal(str)
    calibration_saved = QtCore.pyqtSignal()
    calibration_path_changed = QtCore.pyqtSignal(str)
    ui_state_changed = QtCore.pyqtSignal(str)

    HISTORY_SECONDS = 600

    def __init__(self, *, worker=None, send_command: Optional[Callable[[str, bool], object]] = None,
                 port_label: str = "", history: int = 720_000, initial_window_seconds: float = 10.0, parent=None):
        super().__init__(parent)
        self.worker = worker
        self._send_command = send_command or (worker.send_command if worker is not None else None)
        name = f"HTFP {control.APP_VERSION}"
        self.setWindowTitle(f"{name} — {port_label}" if port_label else name)
        self._control = control.ControlView()
        self._close_ok = False           # closing was confirmed
        self._asking = False             # the "Keep running" question is open
        self._cal_path_used = ""
        self._cal_reload_held = False    # the file changed while the station uses this HTFP
        self._power = control_panel.Power()
        self._port_label = port_label
        self._paused = False
        self._saving_active = False
        self._saving_paused = False
        self._link_connected = False
        self._window_seconds = float(initial_window_seconds)
        self._default_window_seconds = float(initial_window_seconds)
        self._filter_enabled = False
        self._default_ema_alpha = 0.35
        self._ema_alpha = self._default_ema_alpha
        self._ema_state: dict[str, Optional[float]] = {}
        self._show_raw = False
        self._t0: Optional[float] = None
        self._dirty = False
        self._data_x: Optional[float] = None     # newest sample time shown
        self._data_mono = 0.0                    # when it arrived (monotonic)
        self._shown_xmax: Optional[float] = None
        self._status: Optional[P.Status] = None
        self._hello: Optional[P.Hello] = None
        self._last_status_mono: Optional[float] = None
        self._cal_window = None
        # No calibrated 50 kg cell: the GS stream says kg50_absent and the 50 kg
        # plot shows "not calibrated". From the worker's calibration_channels.
        self._kg50_absent = False
        self._cal_valid: Optional[dict] = None
        # Per-channel fault state from the worker (sensor_fault.SensorHealth.snapshot()).
        self._faults: dict = {}
        # Load cell signal breaks (SensorHealth.breaks) and how many of them the
        # operator has cleared by clicking the badge.
        self._breaks: dict = {}
        self._breaks_seen: dict = {}
        self._pt_needs_zero = False
        self._msgs: dict = {}
        cap = int(history)
        self._series = {k: Series(cap) for k in ("load", "load_raw", "ch0", "ch0_raw", "psi", "pt_v")}
        self._flt = {k: Series(cap) for k in self._series}

        root = QtWidgets.QWidget()
        root.setObjectName("appRoot")
        self.setCentralWidget(root)
        outer = QtWidgets.QVBoxLayout(root)
        outer.setContentsMargins(16, 16, 16, 12)
        outer.setSpacing(12)
        self.control_banner = control_panel.ControlBanner(self._sync_clock_again)
        outer.addWidget(self.control_banner)
        outer.addWidget(self._build_header())
        outer.addWidget(self._build_strip())

        body = QtWidgets.QHBoxLayout()
        body.setSpacing(12)
        outer.addLayout(body, 1)
        body.addWidget(self._build_plots(), 1)
        side = QtWidgets.QScrollArea()
        side.setWidgetResizable(True)
        side.setFixedWidth(420)
        side.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        side_w = QtWidgets.QWidget()
        side_l = QtWidgets.QVBoxLayout(side_w)
        side_l.setContentsMargins(0, 0, 6, 0)
        side_l.setSpacing(12)
        side_l.addWidget(self._build_commands())
        side_l.addWidget(self._build_recording())
        side_l.addWidget(self._build_launch())
        side_l.addWidget(self._build_calibration())
        self.gs_section = gs_panel.GsSection(worker, lambda t, x: self._confirm(t, x), self._may)
        side_l.addWidget(self.gs_section.frame)
        side_l.addWidget(self._build_config())
        side_l.addStretch(1)
        side.setWidget(side_w)
        body.addWidget(side)

        self.footer = label("Starting…", "muted")
        outer.addWidget(self.footer)

        self._calib_file_watcher = QtCore.QFileSystemWatcher(self)
        self._calib_file_watcher.fileChanged.connect(self._on_calibration_file_changed)

        self._frame_timer = QtCore.QTimer(self)
        # Every display frame (~120 Hz cap): the time axis scrolls smoothly
        # between the ~50 sample blocks/s the board sends.
        self._frame_timer.setInterval(8)
        self._frame_timer.setTimerType(QtCore.Qt.TimerType.PreciseTimer)
        self._frame_timer.timeout.connect(self._redraw_if_dirty)
        self._frame_timer.start()
        self._age_timer = QtCore.QTimer(self)
        self._age_timer.setInterval(500)
        self._age_timer.timeout.connect(self._refresh_ages)
        self._age_timer.start()
        self._control_timer = QtCore.QTimer(self)
        self._control_timer.setInterval(250)
        self._control_timer.timeout.connect(self.refresh_control)
        self._control_timer.start()

        if worker is not None:
            self.connect_worker(worker)
        self._sync_saving_ui()
        self._update_controls_enabled()

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------
    def _build_header(self) -> QtWidgets.QFrame:
        f = card()
        lay = QtWidgets.QHBoxLayout(f)
        lay.setContentsMargins(16, 12, 16, 12)
        lay.setSpacing(16)
        titles = QtWidgets.QVBoxLayout()
        titles.setSpacing(2)
        titles.addWidget(label("HTFP Test Fire", "title"))
        self.subtitle = label(f"Load cell + tank pressure DAQ · {self._port_label or 'no port'}", "muted")
        titles.addWidget(self.subtitle)
        lay.addLayout(titles)
        lay.addStretch(1)

        state_box = QtWidgets.QVBoxLayout()
        state_box.setSpacing(4)
        state_box.addWidget(label("BOARD STATE", "metricLabel"))
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        self.state_badge = label("NO DATA", badge="muted")
        self.state_badge.setMinimumHeight(28)
        row.addWidget(self.state_badge)
        self.fire_timer_lbl = label("", "mono")
        row.addWidget(self.fire_timer_lbl)
        state_box.addLayout(row)
        lay.addLayout(state_box)

        out_box = QtWidgets.QVBoxLayout()
        out_box.setSpacing(4)
        out_box.addWidget(label("OUTPUTS (READ BACK)", "metricLabel"))
        pills = QtWidgets.QHBoxLayout()
        pills.setSpacing(6)
        self.output_pills: dict[str, QtWidgets.QLabel] = {}
        for c in "IPTS":
            p = label(f"{c} · {OUTPUT_NAMES[c]}", badge="muted")
            p.setToolTip(f"{OUTPUT_NAMES[c]} output pin as read back by the board")
            self.output_pills[c] = p
            pills.addWidget(p)
        out_box.addLayout(pills)
        lay.addLayout(out_box)

        link_box = QtWidgets.QVBoxLayout()
        link_box.setSpacing(4)
        link_box.addWidget(label("LINK", "metricLabel"))
        self.link_badge = label("DOWN", badge="danger")
        link_box.addWidget(self.link_badge)
        lay.addLayout(link_box)
        return f

    def _build_strip(self) -> QtWidgets.QFrame:
        f = card()
        grid = QtWidgets.QGridLayout(f)
        grid.setContentsMargins(12, 12, 12, 12)
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(8)
        m = self.metrics = {}
        spec = [
            ("rate", "Link rate", "Bytes/s and DATA_BLOCKs/s received"),
            ("conv", "Samples/s", "AD7193 conversions per second"),
            ("loss", "Data loss", "Blocks missing from the sequence (and board TX drops)"),
            ("age", "Last frame", "Time since the last valid frame"),
            ("sync", "Time sync", "Board UTC offset from the one-way TIME_SYNC"),
            ("sync_age", "Sync age", "Time since the board last heard a TIME_SYNC"),
            ("radio_ui", "UI radio", "Local RFD900 check against config/rfd-profile.json"),
            ("radio_board", "Board radio", "The board's own radio check (STATUS/HELLO)"),
            ("batt", "Battery", ""),
            ("mcu_t", "STM32 temp", ""),
            ("adc_t", "AD7193 temp", ""),
            ("vdda", "VDDA", "STM32 analog supply from VREFINT"),
            ("fs", "AD7193 FS", "Filter word: lower is faster and noisier"),
            ("fw", "Firmware", "From HELLO"),
            ("gs", "Ground station", "GS link: live data, launch clock (its launch opens the launch file) "
                                     "and network time; set up under Ground station"),
        ]
        cols = 7
        for i, (key, title, tip) in enumerate(spec):
            w = Metric(title, tooltip=tip)
            m[key] = w
            grid.addWidget(w, i // cols, i % cols)
        for c in range(cols):
            grid.setColumnStretch(c, 1)
        return f

    def _build_plots(self) -> QtWidgets.QFrame:
        f = card()
        lay = QtWidgets.QVBoxLayout(f)
        lay.setContentsMargins(16, 12, 16, 12)
        lay.setSpacing(10)

        # One readout group per plot: a heading with a health badge over
        # now / max / min of what that plot shows.
        readouts = QtWidgets.QHBoxLayout()
        readouts.setSpacing(12)
        self.readout_groups: dict[str, dict] = {}
        for key, name, colour in (("kg50", "50 kg load cell", T.PLOT_CH0), ("kg1000", "1000 kg load cell", T.PLOT_KG1000),
                                  ("psi", self._pt_name(), T.PLOT_IADC)):
            g = QtWidgets.QVBoxLayout()
            g.setSpacing(4)
            head = QtWidgets.QHBoxLayout()
            head.setSpacing(6)
            name_lbl = label(name.upper(), "metricLabel")
            name_lbl.setStyleSheet(f"color: {colour};")
            badge = label("—", badge="muted")
            badge.mousePressEvent = lambda _ev, k=key: self.clear_breaks(k)
            head.addWidget(name_lbl)
            head.addStretch(1)
            head.addWidget(badge)
            g.addLayout(head)
            row = QtWidgets.QHBoxLayout()
            row.setSpacing(6)
            cur, hi, lo = Metric("Now"), Metric("Max"), Metric("Min")
            # "Now" carries the unit ("NOW (RAW)"), so it gets a little more room.
            for w, stretch in ((cur, 4), (hi, 3), (lo, 3)):
                w.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
                row.addWidget(w, stretch)
            g.addLayout(row)
            readouts.addLayout(g, 1)
            self.readout_groups[key] = {"name": name_lbl, "badge": badge, "cur": cur, "max": hi, "min": lo}
        rg = self.readout_groups
        self.kg50_cur, self.kg50_max, self.kg50_min = rg["kg50"]["cur"], rg["kg50"]["max"], rg["kg50"]["min"]
        self.load_cur, self.load_max, self.load_min = rg["kg1000"]["cur"], rg["kg1000"]["max"], rg["kg1000"]["min"]
        self.psi_cur, self.psi_max, self.psi_min = rg["psi"]["cur"], rg["psi"]["max"], rg["psi"]["min"]
        self.kg50_badge, self.load_badge, self.psi_badge = rg["kg50"]["badge"], rg["kg1000"]["badge"], rg["psi"]["badge"]
        lay.addLayout(readouts)

        # Three plots on one time axis: 50 kg cell, 1000 kg cell, PT. Each
        # scales its own y; panning or zooming one moves all three in time.
        self.plot_widget = pg.GraphicsLayoutWidget()
        self.plot_widget.setBackground(T.PANEL_BACKGROUND)
        self.plot_widget.ci.layout.setVerticalSpacing(4)
        self.p_kg50 = self.plot_widget.addPlot(row=0, col=0)
        self.p_load = self.plot_widget.addPlot(row=1, col=0)
        self.p_psi = self.plot_widget.addPlot(row=2, col=0)
        self.p_kg50.setXLink(self.p_psi)
        self.p_load.setXLink(self.p_psi)
        self.plots = (self.p_kg50, self.p_load, self.p_psi)
        for p in self.plots:
            p.getAxis("left").setWidth(72)   # same width: the three time axes line up
        for p in (self.p_kg50, self.p_load):
            p.hideAxis("bottom")             # the PT plot carries the shared time axis
        self._style_load_plots()
        self._apply_pt_role_labels("")
        # Live curves stay at width 1: Qt draws wider antialiased pens about 100x
        # slower (~80 ms per curve at 1200 Hz), which pegged the GUI thread at ~1 fps.
        self.c_ch0 = self.p_kg50.plot([], [], pen=pg.mkPen(T.PLOT_CH0, width=LIVE_PEN_WIDTH))
        self.c_load = self.p_load.plot([], [], pen=pg.mkPen(T.PLOT_KG1000, width=LIVE_PEN_WIDTH))
        self.c_psi = self.p_psi.plot([], [], pen=pg.mkPen(T.PLOT_IADC, width=LIVE_PEN_WIDTH))
        for c in (self.c_ch0, self.c_load, self.c_psi):
            c.setDownsampling(auto=True, method="peak")
            c.setClipToView(True)
        self.p_kg50.addLine(y=0, pen=pg.mkPen(T.BORDER, width=1))
        self.p_load.addLine(y=0, pen=pg.mkPen(T.BORDER, width=1))
        # "No sensor / fault" or "not calibrated" over a plot
        # whose calibrated values are hidden (plot_overlay.py).
        self.overlays = {"kg50": PO.PlotOverlay(self.p_kg50), "kg1000": PO.PlotOverlay(self.p_load),
                         "psi": PO.PlotOverlay(self.p_psi)}
        self.kg50_overlay = self.overlays["kg50"]
        self.kg50_overlay_text = self.kg50_overlay.text
        lay.addWidget(self.plot_widget, 1)

        controls = QtWidgets.QHBoxLayout()
        controls.setSpacing(8)
        self.pause_btn = button("Pause", checkable=True)
        self.pause_btn.toggled.connect(self._on_pause_toggled)
        self.clear_btn = button("Clear")
        self.clear_btn.clicked.connect(self._clear)
        controls.addWidget(self.pause_btn)
        controls.addWidget(self.clear_btn)
        controls.addSpacing(8)
        controls.addWidget(label("Window", "muted"))
        self.window_slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.window_slider.setRange(5, 600)
        self.window_slider.setValue(int(self._window_seconds))
        self.window_slider.setFixedWidth(120)
        self.window_slider.valueChanged.connect(self._on_window_changed)
        controls.addWidget(self.window_slider)
        self.window_value_lbl = label(f"{int(self._window_seconds)} s", "mono")
        self.window_value_lbl.setMinimumWidth(44)
        controls.addWidget(self.window_value_lbl)
        controls.addSpacing(8)
        self.filter_chk = QtWidgets.QCheckBox("EMA filter")
        self.filter_chk.toggled.connect(self._on_filter_toggled)
        controls.addWidget(self.filter_chk)
        self.filter_slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.filter_slider.setRange(1, 100)
        self.filter_slider.setValue(int(self._ema_alpha * 100))
        self.filter_slider.setFixedWidth(90)
        self.filter_slider.valueChanged.connect(self._on_filter_changed)
        controls.addWidget(self.filter_slider)
        self.filter_value_lbl = label(f"α {self._ema_alpha:.2f}", "mono")
        controls.addWidget(self.filter_value_lbl)
        controls.addStretch(1)
        self.reset_view_btn = button("Reset view")
        self.reset_view_btn.clicked.connect(self._on_reset_view)
        controls.addWidget(self.reset_view_btn)
        self.raw_values_btn = button("Show raw", checkable=True)
        self.raw_values_btn.toggled.connect(self._on_raw_values_toggled)
        # Same width in both modes, so the toggle never widens the window.
        self.raw_values_btn.setText("Show calibrated")
        self.raw_values_btn.setFixedWidth(self.raw_values_btn.sizeHint().width())
        self.raw_values_btn.setText("Show raw")
        controls.addWidget(self.raw_values_btn)
        lay.addLayout(controls)
        return f

    def _section(self, title: str, badge: Optional[QtWidgets.QLabel] = None) -> tuple[QtWidgets.QFrame, QtWidgets.QVBoxLayout]:
        f = card()
        lay = QtWidgets.QVBoxLayout(f)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)
        head = QtWidgets.QHBoxLayout()
        head.addWidget(label(title, "heading"))
        head.addStretch(1)
        if badge is not None:
            head.addWidget(badge)
        lay.addLayout(head)
        return f, lay

    def _build_commands(self) -> QtWidgets.QFrame:
        self.cmd_pending_badge = label("", badge="muted")
        self.cmd_pending_badge.hide()
        f, lay = self._section("Commands", self.cmd_pending_badge)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(8)
        self.cmd_buttons: dict[str, tuple[QtWidgets.QPushButton, QtWidgets.QPushButton]] = {}
        for r, c in enumerate("IPTS"):
            name = label(f"{OUTPUT_NAMES[c]} ({c})", "secondary")
            on = button("ON", "warning" if c == "I" else "success")
            off = button("OFF", "error" if c == "I" else None)
            on.clicked.connect(lambda _=False, cc=c: self._do_send_command(cc, True))
            off.clicked.connect(lambda _=False, cc=c: self._do_send_command(cc, False))
            grid.addWidget(name, r, 0)
            grid.addWidget(on, r, 1)
            grid.addWidget(off, r, 2)
            self.cmd_buttons[c] = (on, off)
        grid.setColumnStretch(0, 1)
        lay.addLayout(grid)
        self.cmd_status_lbl = label("ACK: —", notice="info")
        lay.addWidget(self.cmd_status_lbl)
        return f

    def _build_config(self) -> QtWidgets.QFrame:
        f, lay = self._section("AD7193 rate")
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(label("FS", "secondary"))
        self.fs_spin = QtWidgets.QSpinBox()
        self.fs_spin.setRange(1, 1023)
        self.fs_spin.setValue(2)
        self.fs_spin.setFixedWidth(110)
        self.fs_spin.setToolTip("AD7193 filter word, 1..1023 (default 2 ≈ 600 conversions/s). Lower is faster and noisier.")
        row.addWidget(self.fs_spin)
        self.fs_apply_btn = button("Apply", "info")
        self.fs_apply_btn.clicked.connect(self._on_apply_fs)
        row.addWidget(self.fs_apply_btn)
        row.addStretch(1)
        lay.addLayout(row)
        self.fs_hint = label("Only while the board is Idle.", "muted")
        lay.addWidget(self.fs_hint)
        # What the HTFP's PT measures. Off when the HTFP only logs the load cells
        # (no PT plugged in; the valve board has the tank PT).
        row = QtWidgets.QHBoxLayout()
        row.addWidget(label("HTFP PT", "muted"))
        self.pt_role_combo = QtWidgets.QComboBox()
        for role in ui_settings.PT_ROLES:
            self.pt_role_combo.addItem(ui_settings.PT_ROLE_LABELS[role], role)
        cur = self.worker.pt_role if self.worker is not None else "ox_tank"
        self.pt_role_combo.setCurrentIndex(max(0, self.pt_role_combo.findData(cur)))
        self.pt_role_combo.setToolTip(
            "Ox tank: the GS may use it as the ox tank PT (when the valve board PT is faulted).\n"
            "Chamber: the GS uses it as the combustion chamber PT (when no healthy DAQ chamber PT).\n"
            "Off: no PT is plugged into the HTFP; the board stops its PT stream.\n"
            "Display and record only on the GS, never safety. Remembered across restarts; "
            "the stream change is applied while the board is Idle.")
        self.pt_role_combo.currentIndexChanged.connect(self._on_pt_role)
        row.addWidget(self.pt_role_combo, 1)
        lay.addLayout(row)
        return f

    def _build_recording(self) -> QtWidgets.QFrame:
        self.save_indicator_lbl = label("OFF", badge="muted")
        f, lay = self._section("Session recording", self.save_indicator_lbl)
        self.filename_edit = QtWidgets.QLineEdit()
        self.filename_edit.setPlaceholderText("Data/HTF_Data.csv")
        lay.addWidget(self.filename_edit)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        self.start_save_btn = button("Start saving", "success")
        self.start_save_btn.clicked.connect(self._on_start_saving)
        self.pause_save_btn = button("Pause saving", checkable=True)
        self.pause_save_btn.toggled.connect(self._on_pause_saving_toggled)
        self.stop_save_btn = button("Stop saving", "error")
        self.stop_save_btn.clicked.connect(self._on_stop_saving)
        for b in (self.start_save_btn, self.pause_save_btn, self.stop_save_btn):
            row.addWidget(b)
        lay.addLayout(row)
        self.save_last10_btn = button("Save last 10s")
        self.save_last10_btn.clicked.connect(self._on_save_last_10s)
        lay.addWidget(self.save_last10_btn)
        grid = QtWidgets.QGridLayout()
        grid.setSpacing(8)
        self.rec_metrics = {k: Metric(t, tooltip=tip) for k, t, tip in (
            ("rows", "Rows", "Rows written to the CSV"), ("bytes", "Bytes", "Bytes written to the CSV"),
            ("last", "Last write", "Time since the CSV was last appended"),
            ("errors", "Errors", "Write errors (hover for the last one)"))}
        for i, w in enumerate(self.rec_metrics.values()):
            grid.addWidget(w, 0, i)
        lay.addLayout(grid)
        self.save_status_lbl = label("Saving: OFF", "muted")
        self.save_status_lbl.setWordWrap(True)
        lay.addWidget(self.save_status_lbl)
        return f

    def _build_launch(self) -> QtWidgets.QFrame:
        self.launch_badge = label("ARMED", badge="muted")
        f, lay = self._section("Launch file", self.launch_badge)
        self.launch_lbl = label("Launch file armed", "secondary")
        self.launch_lbl.setWordWrap(True)
        lay.addWidget(self.launch_lbl)
        grid = QtWidgets.QGridLayout()
        grid.setSpacing(8)
        self.launch_metrics = {k: Metric(t) for k, t in (("rows", "Rows"), ("pre", "Pre-roll ring"))}
        grid.addWidget(self.launch_metrics["rows"], 0, 0)
        grid.addWidget(self.launch_metrics["pre"], 0, 1)
        lay.addLayout(grid)
        lay.addWidget(label("Opens when the station launches, on igniter ACK or leaving Idle, with the 15 s before. Closes 20 s after T0 or Idle. A station launch also starts session saving.", "muted"))
        lay.itemAt(lay.count() - 1).widget().setWordWrap(True)
        return f

    def _build_calibration(self) -> QtWidgets.QFrame:
        self.calib_badge = label("—", badge="muted")
        f, lay = self._section("Calibration", self.calib_badge)
        self.calib_filename_edit = QtWidgets.QLineEdit()
        self.calib_filename_edit.setPlaceholderText("loadcell_calibration.json")
        self.calib_filename_edit.editingFinished.connect(self._on_calibration_filename_edited)
        lay.addWidget(self.calib_filename_edit)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        self.open_cal_btn = button("Open calibration", "accent")
        self.open_cal_btn.clicked.connect(self.open_calibration_window)
        self.reload_cal_btn = button("Reload")
        self.reload_cal_btn.clicked.connect(self._on_reload_calibration)
        row.addWidget(self.open_cal_btn, 1)
        row.addWidget(self.reload_cal_btn)
        lay.addLayout(row)
        self.calib_status_lbl = label("Calib: —", "muted")
        self.calib_status_lbl.setWordWrap(True)
        lay.addWidget(self.calib_status_lbl)
        self.calib_channels_lbl = label("1000 kg: — · 50 kg: — · PT: —", "muted")
        self.calib_channels_lbl.setWordWrap(True)
        self.calib_channels_lbl.setToolTip("Channels the loaded calibration file covers; each load cell is "
                                           "calibrated and tared on its own in the calibration window")
        lay.addWidget(self.calib_channels_lbl)
        # One row per load cell that needs a choice (calibration.sync_state).
        self.sync_rows = {}
        for key, name in (("ch1", "1000 kg"), ("ch0", "50 kg")):
            box = QtWidgets.QWidget()
            bl = QtWidgets.QVBoxLayout(box)
            bl.setContentsMargins(0, 0, 0, 0)
            text = label("", notice="warn")
            text.setWordWrap(True)
            bl.addWidget(text)
            br = QtWidgets.QHBoxLayout()
            mine = button("Use this app's", "accent")
            theirs = button("Use the station's")
            mine.clicked.connect(lambda _=False, k=key: self._choose_calibration(k, "htfp"))
            theirs.clicked.connect(lambda _=False, k=key: self._choose_calibration(k, "station"))
            br.addWidget(mine)
            br.addWidget(theirs)
            bl.addLayout(br)
            box.hide()
            lay.addWidget(box)
            self.sync_rows[key] = (box, text, mine, theirs, name)
        self.pt_zero_warn_lbl = label("", notice="warn")
        self.pt_zero_warn_lbl.setText(
            "PT needs a zero at ambient: its calibration reads 0 psi at 0 V, but a 0.5-4.5 V PT reads "
            "~380 counts at 0 psig. Vent the PT to ambient, then Open calibration › Tank pressure › "
            "Capture ambient zero.")
        self.pt_zero_warn_lbl.hide()
        lay.addWidget(self.pt_zero_warn_lbl)
        return f

    # ------------------------------------------------------------------
    # Worker wiring
    # ------------------------------------------------------------------
    def connect_worker(self, w) -> None:
        q = QtCore.Qt.ConnectionType.QueuedConnection
        w.samples.connect(self.on_samples, q)
        w.link_stats.connect(self.on_link_stats, q)
        w.board_status.connect(self.on_board_status, q)
        if hasattr(w, "gs_status"):
            w.gs_status.connect(self.on_gs_status, q)
        if hasattr(w, "calibration_channels"):
            w.calibration_channels.connect(self.on_calibration_channels, q)
        if hasattr(w, "gs_launch"):
            w.gs_launch.connect(self.on_gs_launch, q)
        w.hello.connect(self.on_hello, q)
        w.ack.connect(self.on_ack, q)
        w.radio_check.connect(self.on_radio_check, q)
        w.recording.connect(self.on_recording, q)
        w.status.connect(self.on_worker_status, q)
        w.link_state.connect(self.set_link_connected, q)
        w.calibration_status.connect(self.on_calibration_reload_status, q)
        self.start_saving.connect(w.start_logging)
        self.stop_saving.connect(w.stop_logging)
        self.pause_saving.connect(w.set_logging_paused)
        self.save_last_10s.connect(w.save_last_10s)
        self.calibration_saved.connect(w.reload_calibration)
        self.calibration_path_changed.connect(w.set_calibration_path)
        self.ui_state_changed.connect(w.update_ui_state)

    # ------------------------------------------------------------------
    # Public helpers
    # ------------------------------------------------------------------
    def set_filename(self, filename: str) -> None:
        self.filename_edit.setText(filename)

    def set_calibration_filename(self, filename: str) -> None:
        self.calib_filename_edit.setText(filename)
        self._cal_path_used = filename
        self._refresh_calibration_watch()

    def _get_filename(self) -> str:
        name = self.filename_edit.text().strip()
        return name if name else "Data/HTF_Data.csv"

    def _get_calibration_filename(self) -> str:
        name = self.calib_filename_edit.text().strip()
        return name if name else str(Path(__file__).with_name("loadcell_calibration.json"))

    @staticmethod
    def _next_non_overwriting_filename(filename: str) -> str:
        path = Path(filename).expanduser()
        if not path.exists():
            return str(path)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        candidate = path.with_name(f"{path.stem or 'data'}_{ts}{path.suffix}")
        idx = 2
        while candidate.exists():
            candidate = path.with_name(f"{path.stem or 'data'}_{ts}_{idx}{path.suffix}")
            idx += 1
        return str(candidate)

    # ------------------------------------------------------------------
    # Worker -> GUI
    # ------------------------------------------------------------------
    @QtCore.pyqtSlot(object)
    def on_samples(self, b: dict) -> None:
        if self._cal_window is not None:
            self._cal_window.on_samples(b)
        if self._paused or not b["t"]:
            return
        t = np.asarray(b["t"], dtype=float)
        if self._t0 is None:
            self._t0 = float(t[0])
        x = t - self._t0
        ch = np.asarray(b["channel"])
        m1 = ch == 1
        m0 = ch == 0
        # The 1000 kg reading includes the KG50 unloading, so it moves with either channel.
        self._append("load", x, np.asarray(b["load_kg"], dtype=float))
        self._append("load_raw", x[m1], np.asarray(b["volts"], dtype=float)[m1])
        self._append("ch0", x[m0], np.asarray(b["ch0_kg"], dtype=float)[m0])
        self._append("ch0_raw", x[m0], np.asarray(b["volts"], dtype=float)[m0])
        self._append("psi", x, np.asarray(b["psi"], dtype=float))
        # Raw PT in volts at the transducer connector (counts undo the divider).
        self._append("pt_v", x, np.asarray(b["iadc"], dtype=float) * PT_V_PER_COUNT)
        if "faults" in b:
            self._faults = b["faults"]
        if "breaks" in b:
            self._breaks = b["breaks"]
        self._dirty = True

    def _append(self, key: str, x: np.ndarray, y: np.ndarray) -> None:
        if not len(x):
            return
        self._series[key].extend(x, y)
        fy, self._ema_state[key] = ema(y, self._ema_alpha, self._ema_state.get(key))
        self._flt[key].extend(x, fy)

    @QtCore.pyqtSlot(object)
    def on_link_stats(self, s: dict) -> None:
        m = self.metrics
        m["rate"].set(f"{_fmt_bytes(s['bytes_per_s'])}/s · {s['blocks_per_s']:.0f} blk/s")
        m["conv"].set(f"{s['conv_per_s']:.0f} /s")
        loss = s["loss_pct"]
        extra = f" · drop {s['dropped_flags']}" if s["dropped_flags"] else ""
        m["loss"].set(f"{loss:.2f} % ({s['blocks_lost']}){extra}", "ok" if loss == 0 and not s["dropped_flags"] else
                      ("warn" if loss < 1 else "danger"))
        age = s["frame_age_s"]
        self._last_frame_age = age
        m["age"].set(_fmt_age(age), "ok" if age is not None and age < 1 else ("warn" if age is not None and age < 5 else "danger"))
        sync = s["sync"]
        tc = s.get("time_check")
        if tc and tc["state"] == "good":
            med = tc.get("late_ms_median")
            m["sync"].set("good" + (f" · {med:.0f} ms" if med is not None else ""), "ok")
            m["sync"].setToolTip(f"Board time agrees with the station: samples stream as network time.\n"
                                 f"Delay median {med:.0f} ms, max {tc.get('late_ms_max') or 0:.0f} ms (last 50 blocks)."
                                 if med is not None else "Board time agrees with the station.")
        elif tc and tc["state"] == "settling":
            m["sync"].set("settling", "warn")
            m["sync"].setToolTip("The board's time does not agree with the station's yet (within -250 ms .. +1 s "
                                 "for 5 blocks): the station gets heartbeats only.")
        elif sync["synced"]:
            m["sync"].set("synced", "ok")
            m["sync"].setToolTip(f"offset {sync['offset_us']} µs (utc = board_us + offset)")
        else:
            m["sync"].set("unsynced", "warn")
        m["sync_age"].set("—" if sync["age_ms"] is None else _fmt_age(sync["age_ms"] / 1000.0),
                          "ok" if sync["age_ms"] is not None and sync["age_ms"] < 3000 else "warn")
        if self._link_connected:
            if age is None or age > 5:
                self._set_badge(self.link_badge, "NO DATA", "danger")
            elif age > 1.5:
                self._set_badge(self.link_badge, "STALE", "warn")
            else:
                self._set_badge(self.link_badge, "LIVE", "ok")
        self.cmd_pending_badge.setVisible(bool(s.get("ack_pending")))
        if s.get("ack_pending"):
            self._set_badge(self.cmd_pending_badge, "WAITING FOR ACK", "info")

    @QtCore.pyqtSlot(object)
    def on_gs_status(self, st: dict) -> None:
        label = st.get("label", "")
        rel = st.get("t_rel_s")
        if st.get("ok") and st.get("kind") != "idle" and rel is not None:
            label = f"T{'+' if rel >= 0 else '-'}{abs(rel):.0f} s · {label}"
        self.metrics["gs"].set(label, "ok" if st.get("ok") else "danger")
        self.gs_section.on_status(st)
        src = st.get("tank_source") or {}
        if src:
            tip = f"Fire tank pressure: {src.get('source')} ({src.get('reason')})"
            if src.get("tank_pt_suspect"):
                tip += "\nValve Board PT suspect"
            if src.get("htfp") and src.get("htfp") != "healthy":
                tip += f"\nHTFP PT: {src.get('htfp')}"
            self.metrics["gs"].setToolTip(tip)

    def on_board_status(self, st: P.Status) -> None:
        prev_state = self._status.state if self._status else None
        self._status = st
        self._last_status_mono = time.monotonic()
        self._set_badge(self.state_badge, st.state_name.upper(), STATE_TONES.get(st.state, "muted"))
        self.fire_timer_lbl.setText(f"T+{st.fire_ms / 1000:.1f} s" if st.fire_ms else "")
        for c, pill in self.output_pills.items():
            self._set_badge(pill, f"{c} · {OUTPUT_NAMES[c]}", "on" if st.output_on(c) else "muted")
        m = self.metrics
        h = self._hello
        volts = P.battery_volts(st.battery_v, (h.fw_major, h.fw_minor) if h is not None else None)
        m["batt"].set(f"{volts:.2f} V", "ok" if volts >= 11.0 else "warn")
        m["mcu_t"].set(_f(st.mcu_temp_c, ".1f", "°C"))
        m["adc_t"].set(_f(st.adc_temp_c, ".1f", "°C"))
        m["vdda"].set(f"{st.vdda_v:.3f} V")
        m["fs"].set(f"{st.ad_fs}" + (f" · {st.ad_errors} err" if st.ad_errors else ""),
                    "warn" if st.ad_errors else None)
        self._set_board_radio(st.radio_result)
        if prev_state != st.state:
            self._update_controls_enabled()

    @QtCore.pyqtSlot(object)
    def on_hello(self, h: P.Hello) -> None:
        self._hello = h
        self.metrics["fw"].set(f"v{h.fw_major}.{h.fw_minor} · p{h.version}")
        self.metrics["fw"].setToolTip(f"protocol {h.version}, radio profile {h.profile!r}, {h.baud} baud")
        self._set_board_radio(h.radio_result)

    def _set_board_radio(self, code: int) -> None:
        key = BOARD_RADIO_KEYS.get(code, "pending")
        self.metrics["radio_board"].set(P.RADIO_RESULTS.get(code, str(code)), RADIO_TONES.get(key, "muted"))

    @QtCore.pyqtSlot(object)
    def on_radio_check(self, r: dict) -> None:
        self.metrics["radio_ui"].set(r.get("label", "?"), RADIO_TONES.get(r.get("result"), "muted"))
        self.metrics["radio_ui"].setToolTip(r.get("summary", "") or "")

    @QtCore.pyqtSlot(object)
    def on_ack(self, a: dict) -> None:
        cmd = a.get("cmd", "?")
        if a.get("timeout"):
            what = "not sent (link down)" if a.get("not_sent") else "ACK timeout"
            req = a.get("requested_on")
            self.cmd_status_lbl.setText(f"{what}: {cmd} {'ON' if req else 'OFF'}")
            set_prop(self.cmd_status_lbl, "notice", "danger")
            return
        on = "ON" if a.get("pin_on") else "OFF"
        state = P.STATE_NAMES.get(a.get("state"), str(a.get("state")))
        if not a.get("solicited"):
            self.cmd_status_lbl.setText(f"Sequence: {OUTPUT_NAMES.get(cmd, cmd)} {on} · {state}")
            set_prop(self.cmd_status_lbl, "notice", "info")
        else:
            result = {0: "done", 1: "unknown command", 2: "bad value"}.get(a.get("result"), str(a.get("result")))
            late = " (late)" if a.get("late") else ""
            self.cmd_status_lbl.setText(f"ACK{late}: {cmd} {on} · {result} · {state}")
            set_prop(self.cmd_status_lbl, "notice", "ok" if a.get("result") == 0 else "warn")
        if self._status is not None and cmd in self.output_pills:
            self._set_badge(self.output_pills[cmd], f"{cmd} · {OUTPUT_NAMES[cmd]}", "on" if a.get("pin_on") else "muted")

    @QtCore.pyqtSlot(object)
    def on_recording(self, r: dict) -> None:
        s = r["session"]
        rm = self.rec_metrics
        rm["rows"].set(f"{s['rows']:,}")
        rm["bytes"].set(_fmt_bytes(s["bytes"]))
        rm["last"].set(_fmt_age(s["last_write_age_s"]),
                       "warn" if s["state"] == "Writing" and (s["last_write_age_s"] or 0) > 2 else None)
        rm["errors"].set(str(s["errors"]), "danger" if s["errors"] else None)
        if s["errors"]:
            rm["errors"].setToolTip(s.get("last_error", ""))
        tone = {"Writing": "ok", "Paused": "warn", "Off": "muted"}[s["state"]]
        self._set_badge(self.save_indicator_lbl, s["state"].upper(), tone)
        if s["path"]:
            self.save_status_lbl.setText(f"{s['state']} → {Path(s['path']).name}")
        l = r["launch"]
        phase_badge = {"armed": ("ARMED", "muted"), "open": ("OPEN", "danger"), "draining": ("DRAINING", "warn"),
                       "closed": ("CLOSED", "info")}[l["phase"]]
        self._set_badge(self.launch_badge, *phase_badge)
        self.launch_lbl.setText(l["label"] + (f"\n{Path(l['path']).name}" if l["phase"] in ("open", "draining") and l["path"] else ""))
        self.launch_metrics["rows"].set(f"{l['rows']:,}" if l["phase"] in ("open", "draining", "closed") or l["last_closed"] else "—")
        self.launch_metrics["pre"].set(f"{l['pre_roll_rows']:,} rows")

    @QtCore.pyqtSlot(str)
    def on_worker_status(self, s: str) -> None:
        if s.startswith("Saving: ON") or s.startswith("Saving:"):
            self.save_status_lbl.setText(s)
        self.footer.setText(f"{time.strftime('%H:%M:%S')}  {s}")

    @QtCore.pyqtSlot(bool)
    def set_link_connected(self, connected: bool) -> None:
        self._link_connected = bool(connected)
        if not connected:
            self._set_badge(self.link_badge, "DOWN", "danger")
        self._update_controls_enabled()
        self._emit_ui_state()

    @QtCore.pyqtSlot(bool, str)
    def on_calibration_reload_status(self, loaded: bool, path: str = "") -> None:
        if loaded:
            self.calib_status_lbl.setText(f"Loaded {Path(path).name}" if path else "Calibration loaded")
            self._set_badge(self.calib_badge, "LOADED", "ok")
        else:
            self.calib_status_lbl.setText("Not loaded: calibrated values hidden (raw still recorded)")
            self._set_badge(self.calib_badge, "NONE", "warn")

    # ------------------------------------------------------------------
    # Drawing
    # ------------------------------------------------------------------
    def _src(self, key: str) -> Series:
        return (self._flt if self._filter_enabled else self._series)[key]

    # The view trails the newest sample by this much and advances on the
    # wall clock in between blocks, so scrolling is smooth at the frame rate.
    SCROLL_LAG_S = 0.04

    def _redraw_if_dirty(self) -> None:
        if self._paused:
            return
        if self._dirty:
            self._dirty = False
            self._redraw()
        elif self._data_x is not None:
            self._scroll_x()

    def _view_xmax(self) -> Optional[float]:
        if self._data_x is None:
            return None
        ahead = time.monotonic() - self._data_mono
        return self._data_x - self.SCROLL_LAG_S + min(max(ahead, 0.0), self.SCROLL_LAG_S)

    def _scroll_x(self) -> None:
        xmax = self._view_xmax()
        if xmax is not None and xmax != self._shown_xmax:
            self._shown_xmax = xmax
            self.p_psi.setXRange(xmax - self._window_seconds, xmax, padding=0)  # the others are x-linked

    # Plot keys per mode: (series, unit, readout format, display scale). Raw
    # load-cell volts are shown in mV (recorded in V): 0.1 uV resolution fits.
    _PLOT_KEYS = {
        False: {"kg50": ("ch0", "kg", ".2f", 1.0), "kg1000": ("load", "kg", ".2f", 1.0),
                "psi": ("psi", "psi", ".1f", 1.0)},
        True: {"kg50": ("ch0_raw", "mV", ".4f", 1e3), "kg1000": ("load_raw", "mV", ".4f", 1e3),
               "psi": ("pt_v", "V", ".3f", 1.0)},
    }
    STALE_S = 2.0

    def _redraw(self) -> None:
        w = self._window_seconds
        keys = self._PLOT_KEYS[self._show_raw]
        data = {}
        for k, (series, _unit, _fmt, scale) in keys.items():
            x, y = self._src(series).window(w)
            data[k] = (x, y * scale if scale != 1.0 else y)
        xs = [a[-1] for a, _ in data.values() if len(a)]   # before hiding: the view keeps scrolling
        self._msgs = msgs = self._plot_messages()
        curves = {"kg50": self.c_ch0, "kg1000": self.c_load, "psi": self.c_psi}
        for k, curve in curves.items():
            hide = msgs[k] is not None and not self._show_raw
            if hide:
                data[k] = (np.empty(0), np.empty(0))
            self.overlays[k].show(msgs[k] if hide else None)
            curve.setVisible(not hide)
            curve.setData(*data[k], connect="finite")
        self._scale_y(self.p_kg50, data["kg50"][1])
        self._scale_y(self.p_load, data["kg1000"][1])
        if xs:
            if self._data_x is None or max(xs) != self._data_x:
                self._data_x, self._data_mono = max(xs), time.monotonic()
            self._shown_xmax = None
            self._scroll_x()
        self._update_readouts(data)
        self._update_health()

    def _scale_y(self, plot, y: np.ndarray) -> None:
        """Own y range per load plot: calibrated kg symmetric about zero (the
        zero line and the KG50 unloading stay in view), raw volts min..max."""
        finite = y[np.isfinite(y)] if len(y) else y
        if not len(finite):
            return
        if self._show_raw:
            lo, hi = float(finite.min()), float(finite.max())
            pad = max((hi - lo) * 0.1, 1e-3)   # mV
            plot.setYRange(lo - pad, hi + pad, padding=0)
        else:
            span = max(float(np.max(np.abs(finite))), 0.1)
            plot.setYRange(-span, span, padding=0.05)

    def _update_readouts(self, data: dict) -> None:
        def stats(y):
            y = y[np.isfinite(y)] if len(y) else y
            if not len(y):
                return None, None, None
            return float(y[-1]), float(y.max()), float(y.min())
        for key, (_, unit, fmt, _scale) in self._PLOT_KEYS[self._show_raw].items():
            g = self.readout_groups[key]
            cur, hi, lo = stats(data[key][1])
            g["cur"].title.setText(f"NOW ({unit.upper()})")
            g["cur"].set(_f(cur, fmt), "accent" if cur is not None else "muted")
            g["max"].set(_f(hi, fmt))
            g["min"].set(_f(lo, fmt))

    def _plot_messages(self) -> dict:
        pt_off = self.pt_role_combo.currentData() == "off" if hasattr(self, "pt_role_combo") else False
        return {k: PO.plot_message(k, faults=self._faults, cal_valid=self._cal_valid, kg50_absent=self._kg50_absent,
                                   pt_name=self._pt_name(), pt_off=pt_off) for k in self.overlays}

    def _update_health(self) -> None:
        """Per-sensor badge: OK, NO DATA (nothing for STALE_S while other
        channels arrive), FAULT / RAILED (sensor_fault.py: no sensor), RAILED
        (this reading clipped), BREAK xN (a load cell's signal broke off
        and came back; stays until the badge is clicked), NOT CALIBRATED /
        INVALID, NEEDS ZERO (PT never zeroed) or OFF (PT role off)."""
        lasts = [s.last() for s in self._series.values()]
        newest = max((x[0] for x in lasts if x is not None), default=None)
        cal = self._cal_valid or {}
        pt_off = self.pt_role_combo.currentData() == "off" if hasattr(self, "pt_role_combo") else False
        spec = (("kg50", "ch0_raw", "ch0", "ch0", True), ("kg1000", "load_raw", "load", "ch1", True),
                ("psi", "pt_v", "psi", "iadc", False))
        for key, raw_key, cal_key, ch, is_ad in spec:
            badge = self.readout_groups[key]["badge"]
            raw, val = self._series[raw_key].last(), self._series[cal_key].last()
            if key == "psi" and pt_off:
                text, tone, tip = "OFF", "muted", "HTFP PT role is Off"
            elif newest is None:
                text, tone, tip = "—", "muted", "No samples yet"
            elif raw is None or newest - raw[0] > self.STALE_S:
                text, tone, tip = "NO DATA", "danger", f"No sample on this channel for {self.STALE_S:.0f} s"
            elif (msg := self._msgs.get(key)) is not None and msg.kind == "fault":
                railed = (self._faults.get(PO.PLOT_CHANNELS[key][0]) or {}).get("reason") == "railed"
                text, tone, tip = "RAILED" if railed else "FAULT", "danger", msg.title + ": " + msg.detail
            elif is_ad and abs(raw[1]) >= AD_RAIL_V:
                text, tone, tip = "RAILED", "danger", "AD7193 input at its limit: cell unplugged or overloaded"
            elif (broke := self._new_breaks(key)) > 0:
                text, tone = f"BREAK ×{broke}", "danger"
                tip = "The signal broke off and came back: check the lead and connector. Click to clear."
            elif msg is not None:
                text, tone = msg.badge
                tip = msg.title + (" (GS stream: kg50_absent)" if key == "kg50" else "")
            elif self._cal_valid is not None and not cal.get(ch):
                text, tone, tip = "NOT CALIBRATED", "warn", f"No {ch} calibration loaded"
            elif key == "psi" and self._pt_needs_zero:
                text, tone, tip = "NEEDS ZERO", "warn", "PT calibration reads 0 psi at 0 V: zero it at ambient"
            elif val is None or not math.isfinite(val[1]):
                text, tone, tip = "INVALID", "warn", "No calibrated value (for the 1000 kg load: 50 kg cell stale)"
            else:
                text, tone, tip = "OK", "ok", "Receiving, in range, calibrated"
            if badge.text() != text:
                self._set_badge(badge, text, tone)
            badge.setToolTip(tip)

    def _new_breaks(self, key: str) -> int:
        ch = PO.PLOT_CHANNELS[key][0]
        return self._breaks.get(ch, 0) - self._breaks_seen.get(ch, 0)

    def clear_breaks(self, key: str) -> None:
        ch = PO.PLOT_CHANNELS[key][0]
        self._breaks_seen[ch] = self._breaks.get(ch, 0)
        self._update_health()

    def set_kg50_absent(self, absent: bool) -> None:
        if bool(absent) == self._kg50_absent:
            return
        self._kg50_absent = bool(absent)
        self._style_load_plots()
        self._redraw()

    @QtCore.pyqtSlot(object)
    def on_calibration_channels(self, valid: dict) -> None:
        """Which channels the loaded calibration covers (worker, on each reload)."""
        self._cal_valid = dict(valid)
        if self._cal_window is not None:
            self._cal_window.set_station(valid.get("station"))
        names = (("ch1", "1000 kg"), ("ch0", "50 kg"), ("iadc", "PT"))
        sources = valid.get("sources") or {}
        sync = valid.get("sync") or {}
        rev = valid.get("station_revision")

        def state(k: str) -> str:
            if not valid.get(k):
                return "none"
            if sync.get(k) == "send":
                return "refused by the station" if valid.get("refused") else "saved here, goes to the station"
            st_rev = (valid.get("station") or {}).get("revision")
            return f"station r{rev or st_rev}" if sources.get(k) == "station" else "calibrated"

        self.calib_channels_lbl.setText(" · ".join(f"{n}: {state(k)}" for k, n in names))
        self.calib_channels_lbl.setToolTip(
            "station rN: the same calibration as the ground station, revision N. A load cell calibrated "
            "here is sent to the station, one calibrated there comes here, both without a restart.")
        for k, (box, text, mine, theirs, name) in self.sync_rows.items():
            conflict, offer = sync.get(k) == "conflict", k in (valid.get("offer") or ())
            refused = valid.get("refused") if sync.get(k) == "send" else None
            box.setVisible(bool(conflict or offer or refused))
            theirs.setVisible(conflict)
            mine.setText("Use this app's" if conflict else "Send again" if refused else "Send to the station")
            text.setText(f"{name}: calibrated here and at the station since they last matched. "
                         "The station's is used until you choose." if conflict else
                         f"{name}: the station did not take this calibration: {refused}" if refused else
                         f"{name}: the station has no calibration for it. This app has one.")
        self._pt_needs_zero = bool(valid.get("pt_needs_zero"))
        self.pt_zero_warn_lbl.setVisible(self._pt_needs_zero)
        self.set_kg50_absent(not valid.get("ch0"))
        self._redraw()

    def _choose_calibration(self, key: str, use: str) -> None:
        self.refresh_control()
        if self._control.in_use:
            self.calib_status_lbl.setText("The station is using this HTFP: choose when it is done")
            return
        if self.worker is not None:
            self.worker.resolve_calibration(key, use)

    def _refresh_ages(self) -> None:
        if self._status is not None and self._last_status_mono is not None:
            if time.monotonic() - self._last_status_mono > 3.0:
                self._set_badge(self.state_badge, f"{self._status.state_name.upper()} (STALE)", "warn")

    # ------------------------------------------------------------------
    # View controls
    # ------------------------------------------------------------------
    def _on_pause_toggled(self, checked: bool) -> None:
        self._paused = checked
        self.pause_btn.setText("Resume" if checked else "Pause")
        self._emit_ui_state()

    def _on_window_changed(self, value: int) -> None:
        self._window_seconds = float(value)
        self.window_value_lbl.setText(f"{value} s")
        self._redraw()

    def _on_filter_toggled(self, checked: bool) -> None:
        self._filter_enabled = bool(checked)
        self._redraw()

    def _on_filter_changed(self, value: int) -> None:
        self._ema_alpha = max(0.01, value / 100.0)
        self.filter_value_lbl.setText(f"α {self._ema_alpha:.2f}")
        self._ema_state.clear()
        for s in self._flt.values():
            s.clear()

    def _on_reset_view(self) -> None:
        self.window_slider.setValue(int(self._default_window_seconds))
        self.filter_chk.setChecked(False)
        self.filter_slider.setValue(int(self._default_ema_alpha * 100))
        self._redraw()

    def _on_raw_values_toggled(self, checked: bool) -> None:
        self._show_raw = bool(checked)
        self.raw_values_btn.setText("Show calibrated" if checked else "Show raw")
        self._style_load_plots()
        self._apply_pt_role_labels("")
        self._redraw()
        self._emit_ui_state()

    def _style_load_plots(self) -> None:
        raw = self._show_raw
        t50 = "50kg Load Cell: raw ch0" + (" (not calibrated)" if self._kg50_absent else "") if raw else "50kg Load Cell"
        T.style_plot(self.p_kg50, title=t50, left="mV" if raw else "kg")
        T.style_plot(self.p_load, title="1000kg Load Cell: raw ch1" if raw else "1000kg Load Cell: Weight / Thrust",
                     left="mV" if raw else "kg")

    def _clear(self) -> None:
        for d in (self._series, self._flt):
            for s in d.values():
                s.clear()
        self._ema_state.clear()
        self._t0 = None
        self._data_x = None
        self._redraw()

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------
    def _update_controls_enabled(self) -> None:
        live = self._link_connected
        for on, off in self.cmd_buttons.values():
            on.setEnabled(live)
            off.setEnabled(live)
        idle = self._status is not None and self._status.state == 0
        self.fs_apply_btn.setEnabled(live and idle)
        self.fs_spin.setEnabled(live and idle)
        self.fs_hint.setText("Board is Idle: the new FS applies immediately." if live and idle else
                             "Only while the board is Idle.")

    # ------------------------------------------------------------------
    # The HTFP in place of the DAQ (control.py)
    # ------------------------------------------------------------------
    def refresh_control(self) -> None:
        if self.worker is None or not hasattr(self.worker, "control_view"):
            return
        v = self._control = self.worker.control_view()
        self._power.update(v.shown)
        notes = self._power.notes()
        cal = self._cal_valid or {}
        pt_off = self.pt_role_combo.currentData() == "off"
        notes += tuple(f"{name}: no calibration" for key, name in (("ch1", "KG1000"), ("ch0", "KG50"), ("iadc", "PT"))
                       if cal.get(key) is False and not (key == "iadc" and pt_off))
        self.control_banner.show_view(v, notes)
        if self._cal_window is not None:
            self._cal_window.set_control(v, notes)
        if self._cal_reload_held and not v.in_use:
            self._cal_reload_held = False
            self._reload_calibration_from_file()

    def _sync_clock_again(self) -> None:
        if self.worker is not None:
            self.worker.sync_clock_again()

    def _may(self, action: str) -> bool:
        """Ask before `action` while the station uses this HTFP."""
        self.refresh_control()
        if not self._control.in_use:
            return True
        if self._asking:
            return False
        self._asking = True
        try:
            return control_panel.ask_keep_running(self, self._control, action)
        finally:
            self._asking = False

    def _confirm(self, title: str, text: str) -> bool:
        resp = QtWidgets.QMessageBox.question(self, title, text,
                                              QtWidgets.QMessageBox.StandardButton.Yes | QtWidgets.QMessageBox.StandardButton.No,
                                              QtWidgets.QMessageBox.StandardButton.No)
        return resp == QtWidgets.QMessageBox.StandardButton.Yes

    def _prompt_igniter_password(self) -> bool:
        pw, ok = QtWidgets.QInputDialog.getText(self, "Igniter arming", "Enter igniter password:",
                                                QtWidgets.QLineEdit.EchoMode.Password)
        if not ok:
            self.cmd_status_lbl.setText("Igniter: cancelled")
            return False
        if not self._verify_igniter_password(pw.strip()):
            self.cmd_status_lbl.setText("Igniter: wrong password")
            set_prop(self.cmd_status_lbl, "notice", "danger")
            return False
        return True

    def _verify_igniter_password(self, password: str) -> bool:
        if not IGNITER_AUTH_FILE.exists():
            self.cmd_status_lbl.setText("Igniter: auth file missing")
            return False
        try:
            data = json.loads(IGNITER_AUTH_FILE.read_text())
            salt_hex, hash_hex = data.get("salt_hex", ""), data.get("hash_hex", "")
            if not salt_hex or not hash_hex:
                return False
            candidate = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), bytes.fromhex(salt_hex),
                                            int(data.get("iterations", 120000)))
            return hmac.compare_digest(candidate, bytes.fromhex(hash_hex))
        except Exception:
            return False

    def _do_send_command(self, cmd: str, on: bool) -> None:
        if self._send_command is None:
            self.cmd_status_lbl.setText("ACK: no radio hooked up")
            return
        if cmd.upper() == "I" and on:
            if not self._prompt_igniter_password():
                return
            if not self._confirm("IGNITER ON", "You are about to turn the IGNITER ON.\n\nAre you absolutely sure?"):
                self.cmd_status_lbl.setText("Igniter: aborted")
                return
            # Keep telemetry capture running for ignition sequence starts.
            self._ensure_saving_active_for_ignition()
        self._send_command(cmd, on)
        self.cmd_status_lbl.setText(f"Sent: {cmd} {'ON' if on else 'OFF'} (waiting…)")
        set_prop(self.cmd_status_lbl, "notice", "info")

    def _on_pt_role(self, _index: int) -> None:
        role = self.pt_role_combo.currentData()
        if self.worker is not None:
            if role != self.worker.pt_role and not self._may("Change the PT role"):
                self.pt_role_combo.blockSignals(True)
                self.pt_role_combo.setCurrentIndex(self.pt_role_combo.findData(self.worker.pt_role))
                self.pt_role_combo.blockSignals(False)
                return
            self.worker.set_pt_role(role)
        self._apply_pt_role_labels(role)

    def _pt_name(self) -> str:
        role = self.pt_role_combo.currentData() if hasattr(self, "pt_role_combo") else (
            self.worker.pt_role if self.worker is not None else "ox_tank")
        return {"chamber": "Chamber Pressure", "off": "Pressure (PT off)"}.get(role, "Tank Pressure")

    def _apply_pt_role_labels(self, _role: str) -> None:
        raw = getattr(self, "_show_raw", False)
        T.style_plot(self.p_psi, title=f"{self._pt_name()}: raw" if raw else self._pt_name(),
                     left="counts" if raw else "psi", bottom="time (s)")
        if hasattr(self, "readout_groups"):
            self.readout_groups["psi"]["name"].setText(self._pt_name().upper())

    def _on_apply_fs(self) -> None:
        fs = int(self.fs_spin.value())
        if self.worker is not None and self._may("Change the ADC filter"):
            self.worker.send_config(fs)

    # ------------------------------------------------------------------
    # Session recording
    # ------------------------------------------------------------------
    def on_gs_launch(self) -> None:
        """The station launched: session saving runs, as for a local ignition."""
        self._ensure_saving_active_for_ignition()
        self.footer.setText("The station launched: saving")

    def _ensure_saving_active_for_ignition(self) -> None:
        if self._saving_active:
            if self._saving_paused:
                self._saving_paused = False
                self.pause_save_btn.blockSignals(True)
                self.pause_save_btn.setChecked(False)
                self.pause_save_btn.blockSignals(False)
                self.pause_saving.emit(False)
                self._sync_saving_ui()
            return
        requested = self._get_filename()
        chosen = self._next_non_overwriting_filename(requested)
        if chosen != requested:
            self.filename_edit.setText(chosen)
        self._saving_active = True
        self._saving_paused = False
        self.start_saving.emit(chosen)
        self.pause_saving.emit(False)
        self._sync_saving_ui()

    def _on_start_saving(self) -> None:
        if self._saving_active:
            return
        fn = self._next_non_overwriting_filename(self._get_filename())
        self.filename_edit.setText(fn)
        self._saving_active = True
        self._saving_paused = False
        self.start_saving.emit(fn)
        self.pause_saving.emit(False)
        self._sync_saving_ui()

    def _on_stop_saving(self) -> None:
        if not self._saving_active:
            return
        if not self._confirm("Stop saving?", "This will stop writing data to the CSV file.\n\nStop saving now?"):
            return
        self._saving_active = False
        self._saving_paused = False
        self.stop_saving.emit()
        self._sync_saving_ui()

    def _on_pause_saving_toggled(self, checked: bool) -> None:
        if not self._saving_active:
            self.pause_save_btn.setChecked(False)
            return
        self._saving_paused = bool(checked)
        self.pause_saving.emit(self._saving_paused)
        self._sync_saving_ui()

    def _on_save_last_10s(self) -> None:
        """While paused: write the last 10 s to the session file, then resume."""
        if not self._saving_active or not self._saving_paused:
            return
        fn = self._get_filename()
        self.save_last_10s.emit(fn)
        self._saving_paused = False
        self.pause_save_btn.blockSignals(True)
        self.pause_save_btn.setChecked(False)
        self.pause_save_btn.blockSignals(False)
        self.pause_saving.emit(False)
        self._sync_saving_ui()
        self.save_status_lbl.setText(f"Saved 10s, resumed → {Path(fn).name}")

    def _sync_saving_ui(self) -> None:
        self.start_save_btn.setVisible(not self._saving_active)
        self.pause_save_btn.setVisible(self._saving_active)
        self.stop_save_btn.setVisible(self._saving_active)
        self.filename_edit.setEnabled(not self._saving_active)
        if not self._saving_active:
            self.pause_save_btn.setChecked(False)
            self.pause_save_btn.setText("Pause saving")
            self.save_last10_btn.setEnabled(False)
            self.save_last10_btn.setText("Save last 10s")
            self.save_status_lbl.setText("Saving: OFF")
        elif self._saving_paused:
            self.save_status_lbl.setText(f"Paused → {Path(self._get_filename()).name}")
            self.save_last10_btn.setEnabled(True)
            self.save_last10_btn.setText("Save + Resume (10s)")
            self.pause_save_btn.setText("Resume saving")
        else:
            self.save_status_lbl.setText(f"Writing → {Path(self._get_filename()).name}")
            self.save_last10_btn.setEnabled(False)
            self.save_last10_btn.setText("Save last 10s")
            self.pause_save_btn.setText("Pause saving")
        self._emit_ui_state()

    def _emit_ui_state(self) -> None:
        state = {"saving_active": self._saving_active, "saving_paused": self._saving_paused,
                 "display_paused": self._paused, "filename": self._get_filename(),
                 "link_connected": self._link_connected, "show_raw_values": self._show_raw,
                 "window_seconds": self._window_seconds}
        try:
            self.ui_state_changed.emit(json.dumps(state, separators=(",", ":")))
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Calibration
    # ------------------------------------------------------------------
    def _refresh_calibration_watch(self) -> None:
        try:
            watched = list(self._calib_file_watcher.files())
            if watched:
                self._calib_file_watcher.removePaths(watched)
            path = Path(self._get_calibration_filename()).expanduser().resolve()
            if path.exists():
                self._calib_file_watcher.addPath(str(path))
        except Exception:
            pass

    def _on_calibration_filename_edited(self) -> None:
        # editingFinished also comes when the field only loses the focus.
        if self._get_calibration_filename() != self._cal_path_used and not self._may("Load the calibration file"):
            self.calib_filename_edit.setText(self._cal_path_used)
            return
        self._cal_path_used = self._get_calibration_filename()
        self._refresh_calibration_watch()
        self.calibration_path_changed.emit(self._get_calibration_filename())
        self.calib_status_lbl.setText("Calibration path updated, reload requested")

    def _on_calibration_file_changed(self, _path: str) -> None:
        self.refresh_control()
        if self._control.in_use:
            self._cal_reload_held = True
            self.calib_status_lbl.setText("Calibration file changed: loaded when the station no longer uses this HTFP")
            QtCore.QTimer.singleShot(150, self._refresh_calibration_watch)
            return
        self.calibration_saved.emit()
        self.calib_status_lbl.setText("Calibration file changed: reloaded")
        QtCore.QTimer.singleShot(150, self._refresh_calibration_watch)

    def _on_reload_calibration(self) -> None:
        if self._may("Load the calibration file"):
            self._reload_calibration_from_file()

    def _reload_calibration_from_file(self) -> None:
        self.calibration_saved.emit()
        self._refresh_calibration_watch()
        self.calib_status_lbl.setText("Reload requested")

    def open_calibration_window(self) -> None:
        from calibration_gui import CalibrationWindow
        if self._cal_window is not None:
            self._cal_window.show()
            self._cal_window.raise_()
            self._cal_window.activateWindow()
            return
        self._cal_window = CalibrationWindow(self._get_calibration_filename())
        self._cal_window.set_station((self._cal_valid or {}).get("station"))
        self._cal_window.saved.connect(self._on_calibration_window_saved)
        self._cal_window.closed.connect(self._on_calibration_window_closed)
        self._cal_window.sync_clock.connect(self._sync_clock_again)
        self.refresh_control()
        self._cal_window.resize(1280, 900)
        self._cal_window.show()

    def _on_calibration_window_saved(self) -> None:
        self.calibration_saved.emit()
        self.calib_status_lbl.setText("Calibration saved; reloaded")

    def _on_calibration_window_closed(self) -> None:
        w = self._cal_window
        self._cal_window = None
        if w is not None:
            w.deleteLater()

    @staticmethod
    def _set_badge(lbl: QtWidgets.QLabel, text: str, tone: str) -> None:
        lbl.setText(text)
        set_prop(lbl, "badge", tone)

    def closeEvent(self, event) -> None:  # noqa: N802
        if not self._close_ok and not self._may("Close the app"):
            event.ignore()
            return
        self._close_ok = True
        if self._cal_window is not None:
            if not self._cal_window.close():
                self._close_ok = False
                event.ignore()
                return
        self._control_timer.stop()
        self._power.update(False)
        super().closeEvent(event)
