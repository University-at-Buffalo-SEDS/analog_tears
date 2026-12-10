"""Calibration window (ground-station calibration tab, without thermal).

Runs in-process: the main window forwards the radio worker's sample batches
to `on_samples`, so captures use the same decoded conversions as the plots.
Edits are a local draft (autosaved next to the JSON) until Save writes the
selected sensor's channel; see calibration.py for the model and checks.
"""
from __future__ import annotations

import copy
import math
from collections import deque
from pathlib import Path
from typing import Callable, Optional

import pyqtgraph as pg
from PyQt6 import QtCore, QtWidgets

import calibration as C
import control
import control_panel
import sensor_fault
import theme as T
from theme import Metric, button, card, label, set_prop

INCREASING = "increasing"
DECREASING = "decreasing"
IN_USE_TEXT = "The station is using this HTFP: no zero, calibration or save here until it is done."


class ReadingUnit:
    """AD7193 volts are shown and entered in mV (the inputs are +/-25.8 mV);
    the file always stores volts. The pressure channel is raw counts."""

    def __init__(self, sensor: C.Sensor) -> None:
        self.volts = sensor.unit == "V"
        self.label = "mV" if self.volts else "raw"

    def fmt(self, v: Optional[float], with_unit: bool = True) -> str:
        if v is None or not math.isfinite(v):
            return "—"
        if self.volts:
            return f"{v * 1e3:.5f}" + (" mV" if with_unit else "")
        return f"{v:.2f}"

    def entry(self, v: float) -> str:
        return f"{v * 1e3:.6f}" if self.volts else f"{v:.3f}"

    def parse(self, text: str) -> Optional[float]:
        try:
            v = float(text.strip())
        except ValueError:
            return None
        if not math.isfinite(v):
            return None
        return v / 1e3 if self.volts else v


def _num_edit(placeholder: str, width: int = 150) -> QtWidgets.QLineEdit:
    e = QtWidgets.QLineEdit()
    e.setPlaceholderText(placeholder)
    e.setProperty("mono", True)
    e.setFixedWidth(width)
    return e


class SequenceDialog(QtWidgets.QDialog):
    """Guided capture: New sequence / Continue existing / Finish at zero."""

    def __init__(self, win: "CalibrationWindow", *, mode: str, replace_existing: bool, weight: str, status: str):
        super().__init__(win)
        self.win = win
        self.mode = mode
        self.replace_existing = replace_existing
        self.setWindowTitle(f"Guided calibration · {win.sensor.label}")
        self.setModal(False)
        self.setMinimumWidth(560)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(20, 18, 20, 18)
        lay.setSpacing(12)
        lay.addWidget(label(f"{win.sensor.label} · "
                            f"{'High to low' if win.direction == DECREASING else 'Low to high'}", "heading"))
        self.confirm_box = card("alt")
        cb = QtWidgets.QVBoxLayout(self.confirm_box)
        cb.setContentsMargins(12, 10, 12, 10)
        cb.addWidget(label("The first capture in this sequence replaces the current channel points and fit.",
                           "secondary"))
        self.confirm_chk = QtWidgets.QCheckBox("I understand this will replace the existing sequence data.")
        self.confirm_chk.toggled.connect(self._sync)
        cb.addWidget(self.confirm_chk)
        lay.addWidget(self.confirm_box)

        row = QtWidgets.QHBoxLayout()
        row.setSpacing(10)
        col = QtWidgets.QVBoxLayout()
        self.mass_lbl = label("", "metricLabel")
        col.addWidget(self.mass_lbl)
        self.mass_edit = _num_edit(f"mass ({win.sensor.expected_unit})", 160)
        self.mass_edit.setText(weight)
        col.addWidget(self.mass_edit)
        row.addLayout(col)
        col = QtWidgets.QVBoxLayout()
        col.addWidget(label("CAPTURED READING", "metricLabel"))
        self.captured = _num_edit("appears after capture", 200)
        self.captured.setReadOnly(True)
        col.addWidget(self.captured)
        row.addLayout(col)
        row.addStretch(1)
        lay.addLayout(row)

        btns = QtWidgets.QHBoxLayout()
        self.capture_btn = button("", "success")
        self.capture_btn.clicked.connect(self._capture)
        btns.addWidget(self.capture_btn)
        self.finish_zero_btn = button("Finish at zero…")
        self.finish_zero_btn.clicked.connect(self._finish_at_zero)
        btns.addWidget(self.finish_zero_btn)
        btns.addStretch(1)
        lay.addLayout(btns)

        self.status = label(status, notice="info")
        lay.addWidget(self.status)
        pts = card("alt")
        pl = QtWidgets.QVBoxLayout(pts)
        pl.setContentsMargins(12, 10, 12, 10)
        pl.addWidget(label("CURRENT POINTS", "metricLabel"))
        self.points_lbl = label("", "mono")
        self.points_lbl.setWordWrap(True)
        pl.addWidget(self.points_lbl)
        lay.addWidget(pts)

        actions = QtWidgets.QHBoxLayout()
        actions.addStretch(1)
        self.cancel_btn = button("Cancel")
        self.cancel_btn.clicked.connect(self._cancel)
        self.done_btn = button("Done", "success")
        self.done_btn.clicked.connect(self.accept)
        actions.addWidget(self.cancel_btn)
        actions.addWidget(self.done_btn)
        lay.addLayout(actions)
        self._sync()

    def _sync(self) -> None:
        zero = self.mode == C.SEQUENCE_ZERO
        busy = self.win.capture_busy
        self.confirm_box.setVisible(self.replace_existing)
        self.mass_lbl.setText("ZERO MASS" if zero else "KNOWN MASS")
        if zero:
            self.mass_edit.setText("0")
        self.mass_edit.setEnabled(not zero and not busy)
        self.capture_btn.setText("Capture zero" if zero else "Capture averaged sample")
        self.capture_btn.setEnabled(not busy and (not self.replace_existing or self.confirm_chk.isChecked()))
        has_points = bool(C.get_channel(self.win.cfg, self.win.key) and C.get_channel(self.win.cfg, self.win.key)["points"])
        self.finish_zero_btn.setVisible(self.win.direction == DECREASING and not zero and not self.replace_existing
                                        and has_points)
        self.finish_zero_btn.setEnabled(not busy)
        self.done_btn.setEnabled(not busy)
        self.points_lbl.setText(self.win.points_summary())

    def set_status(self, text: str, tone: str = "info") -> None:
        self.status.setText(text)
        set_prop(self.status, "notice", tone)

    def _finish_at_zero(self) -> None:
        self.mode = C.SEQUENCE_ZERO
        self.set_status("Remove all load and let the reading settle. Capture zero to finish; all weighted points "
                        "are kept.")
        self._sync()

    def _cancel(self) -> None:
        self.win.abort_capture("Capture cancelled.")
        self.reject()

    def _capture(self) -> None:
        mode = self.mode
        if mode == C.SEQUENCE_ZERO:
            weight = 0.0
        else:
            try:
                weight = float(self.mass_edit.text().strip())
            except ValueError:
                weight = math.nan
            if not math.isfinite(weight) or abs(weight) <= C.ZERO_TOL:
                self.set_status("Enter a finite non-zero point mass.", "warn")
                return
        replace = self.replace_existing
        if replace and not self.confirm_chk.isChecked():
            return

        def done(summary: Optional[C.CaptureSummary], error: Optional[str]) -> None:
            if error:
                self.set_status(error, "danger")
                self._sync()
                return
            unit = self.win.unit
            raw = summary.mean
            try:
                self.win.apply_sequence(mode, weight, raw, replace)
            except ValueError as e:
                self.set_status(str(e), "danger")
                self._sync()
                return
            self.captured.setText(unit.fmt(raw))
            stats = summary.stats_text(self.win.guard())
            if mode == C.SEQUENCE_ZERO:
                if self.win.direction == DECREASING and not replace:
                    self.set_status(f"Final zero captured as {unit.fmt(raw)} from {summary.used} samples ({stats}). "
                                    f"Review the fit, then save.", "ok")
                    self.replace_existing = False
                    self._sync()
                    self.accept()
                    return
                self.mode = C.SEQUENCE_POINT
                self.mass_edit.setText(self.win.known_mass.text())
                self.set_status(f"Zero captured as {unit.fmt(raw)} from {summary.used} samples ({stats}). Add the "
                                f"next known mass and capture again.", "ok")
            else:
                self.set_status(f"Added/updated {weight:g} {self.win.sensor.expected_unit} as {unit.fmt(raw)} from "
                                f"{summary.used} samples ({stats}). Enter the next mass and capture again.", "ok")
            self.replace_existing = False  # only the first capture replaces
            self.confirm_chk.setChecked(False)
            self._sync()

        def progress(n: int, target: int) -> None:
            self.set_status(f"Capturing {self.win.sensor.label}: {n}/{target} samples…", "info")

        if self.win.start_capture(progress, done):
            self.set_status(f"Capturing {self.win.capture_target()} live samples…", "info")
        self._sync()

    def closeEvent(self, e) -> None:  # noqa: N802
        self.win.abort_capture("Capture cancelled.")
        super().closeEvent(e)


class CalibrationWindow(QtWidgets.QWidget):
    saved = QtCore.pyqtSignal()
    closed = QtCore.pyqtSignal()
    sync_clock = QtCore.pyqtSignal()

    def __init__(self, path: str | Path, parent=None):
        super().__init__(parent)
        self.setWindowTitle("HTFP Calibration")
        self.setObjectName("appRoot")
        self.path = Path(path).expanduser()
        self.sensor = C.SENSORS[0]
        self.unit = ReadingUnit(self.sensor)
        self.direction = INCREASING
        self.fit_mode = "best"
        self.preserve = False
        self.dirty_channels: set[str] = set()
        self.capture_busy = False
        self._capture: Optional[C.CaptureSession] = None
        self._capture_cb: Optional[tuple[Callable, Callable]] = None
        self._live: dict[str, deque] = {k: deque(maxlen=400) for k in ("ch1", "ch0", "iadc")}
        self._dialog: Optional[SequenceDialog] = None
        self.cfg: dict = C.default_calibration()
        self.base_revision = 0
        # The ground station's HTFP calibration (it owns a channel it has one
        # for): such a channel is shown read-only, zeroed and calibrated at
        # the station, never here (no local tare on top of the station's).
        self.station: Optional[dict] = None
        # The station calibration each load cell's shown values started from.
        self.station_base: dict[str, Optional[dict]] = {}
        # The last re-zero of each cell: (the channel before, the zero set).
        self._rezeroed: dict[str, tuple[dict, float]] = {}
        self.in_use = False              # the station depends on this HTFP now: all read-only
        self._build()
        self._load(initial=True)
        self._stall_timer = QtCore.QTimer(self)
        self._stall_timer.setInterval(200)
        self._stall_timer.timeout.connect(self._check_capture)
        self._stall_timer.start()
        self._live_timer = QtCore.QTimer(self)
        self._live_timer.setInterval(250)
        self._live_timer.timeout.connect(self._refresh_live)
        self._live_timer.start()

    # ------------------------------------------------------------------
    @property
    def key(self) -> str:
        return self.sensor.channel

    def station_channel(self, key: Optional[str] = None) -> Optional[dict]:
        return C.station_channel(self.station, key or self.key)

    @property
    def station_owned(self) -> bool:
        """Calibrated only at the station. A load cell can be calibrated on both
        sides (calibration.SYNCED)."""
        return self.key not in C.SYNCED and self.station_channel() is not None

    def _take_station(self) -> None:
        """Show the station's load cell channels, except one being edited here or
        saved here and still on its way there."""
        states = C.sync_state(self.cfg, self.station)
        for key in C.SYNCED:
            if key in self.dirty_channels or (self.capture_busy and self._capture_key == key):
                continue
            self.station_base[key] = self.station
            there = C.station_channel(self.station, key)
            if states.get(key) != C.SEND:
                (self.cfg.get(C.SYNC_KEY) or {}).pop(key, None)
            if there is not None and states.get(key) != C.SEND:
                self.cfg.setdefault("extra_channels", {})[key] = there

    def set_station(self, station: Optional[dict]) -> None:
        """The station calibration changed (or went away): show it, and
        abort a capture on a channel only the station calibrates."""
        if station is None and self.station is not None and not self.dirty:
            self.station = None
            self._load()
            return
        self.station = station
        if self.capture_busy and self.station_owned:
            self.abort_capture("the ground station now owns this channel's calibration")
        self._refresh()

    def set_control(self, view: control.ControlView, notes: tuple = ()) -> None:
        self.banner.show_view(view, notes)
        if view.in_use != self.in_use:
            self.in_use = view.in_use
            if self.in_use and self.capture_busy:
                self.abort_capture(IN_USE_TEXT)
            if self.in_use and self._dialog is not None:
                self._dialog.close()
            self._refresh()

    @property
    def dirty(self) -> bool:
        return bool(self.dirty_channels)

    def guard(self) -> C.CaptureGuard:
        settle = None
        txt = self.max_settle_edit.text().strip()
        if txt:
            v = self.unit.parse(txt) if self.unit.volts else _float(txt)
            if v is not None and v > 0:
                settle = v
        return C.capture_guard(self.key, max_settle=settle)

    def capture_target(self) -> int:
        return int(self.samples_spin.value())

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------
    def _build(self) -> None:
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        self.banner = control_panel.ControlBanner(self.sync_clock.emit)
        outer.addWidget(self.banner)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        outer.addWidget(scroll)
        body = QtWidgets.QWidget()
        body.setObjectName("appRoot")
        scroll.setWidget(body)
        lay = QtWidgets.QVBoxLayout(body)
        lay.setContentsMargins(16, 16, 16, 16)
        lay.setSpacing(12)

        # header
        head = card()
        hl = QtWidgets.QHBoxLayout(head)
        hl.setContentsMargins(16, 12, 16, 12)
        hl.setSpacing(12)
        tl = QtWidgets.QVBoxLayout()
        tl.setSpacing(2)
        tl.addWidget(label("Calibration", "title"))
        self.file_lbl = label("", "muted")
        tl.addWidget(self.file_lbl)
        hl.addLayout(tl)
        hl.addStretch(1)
        self.rev_badge = label("REV 0", badge="muted")
        self.dirty_badge = label("SAVED", badge="ok")
        hl.addWidget(self.rev_badge)
        hl.addWidget(self.dirty_badge)
        self.discard_btn = button("Discard changes")
        self.discard_btn.setToolTip("Discard unsaved changes: drop the local draft and reload the file")
        self.discard_btn.clicked.connect(self._discard)
        self.reload_btn = button("Reload")
        self.reload_btn.clicked.connect(self._reload)
        self.save_btn = button("Save", "success")
        self.save_btn.clicked.connect(self._save)
        for b in (self.discard_btn, self.reload_btn, self.save_btn):
            hl.addWidget(b)
        lay.addWidget(head)

        # sensor + steps
        sel = card()
        sl = QtWidgets.QVBoxLayout(sel)
        sl.setContentsMargins(16, 12, 16, 12)
        sl.setSpacing(10)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(label("SENSOR", "metricLabel"))
        self.sensor_group = QtWidgets.QButtonGroup(self)
        self.sensor_btns = {}
        for s in C.SENSORS:
            b = button(s.label, checkable=True, segment=True)
            b.setProperty("segment", True)
            b.clicked.connect(lambda _=False, ss=s: self._select_sensor(ss))
            self.sensor_group.addButton(b)
            self.sensor_btns[s.channel] = b
            row.addWidget(b)
        self.sensor_btns["ch1"].setChecked(True)
        row.addStretch(1)
        sl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        self.steps = []
        for i, txt in enumerate(("1  Select sensor", "2  Stabilize load", "3  Capture point", "4  Review && save")):
            chip = button(txt, checkable=True, chip=True)
            chip.setEnabled(True)
            chip.setFocusPolicy(QtCore.Qt.FocusPolicy.NoFocus)
            chip.setAttribute(QtCore.Qt.WidgetAttribute.WA_TransparentForMouseEvents)
            self.steps.append(chip)
            row.addWidget(chip)
        row.addStretch(1)
        sl.addLayout(row)
        metrics = QtWidgets.QHBoxLayout()
        metrics.setSpacing(8)
        self.m_live = Metric("Live reading")
        self.m_cal = Metric("Calibrated")
        self.m_fit = Metric("Active fit")
        self.m_zero = Metric("Zero (tare)")
        self.m_pts = Metric("Points")
        for w in (self.m_live, self.m_cal, self.m_fit, self.m_zero, self.m_pts):
            metrics.addWidget(w, 1)
        sl.addLayout(metrics)
        # A PT calibration that reads 0 psi at 0 V was never zeroed at ambient
        # (sensor_fault.pt_needs_zero): offer the ambient zero right here.
        zrow = QtWidgets.QHBoxLayout()
        zrow.setSpacing(8)
        self.pt_zero_lbl = label("PT needs a zero at ambient: this calibration reads 0 psi at 0 V, but a 0.5-4.5 V "
                                 "PT reads ~380 counts at 0 psig. Vent the PT to ambient (0 psig), let it settle, "
                                 "then Capture ambient zero: the slope is kept, only the zero moves.", notice="warn")
        self.pt_zero_btn = button("Capture ambient zero", "warning")
        self.pt_zero_btn.clicked.connect(self._capture_ambient_zero)
        zrow.addWidget(self.pt_zero_lbl, 1)
        zrow.addWidget(self.pt_zero_btn)
        sl.addLayout(zrow)
        self.station_lbl = label("", notice="info")
        self.station_lbl.setWordWrap(True)
        self.station_lbl.hide()
        sl.addWidget(self.station_lbl)
        lay.addWidget(sel)

        cols = QtWidgets.QHBoxLayout()
        cols.setSpacing(12)
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(12)
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(12)
        cols.addLayout(left, 5)
        cols.addLayout(right, 6)
        lay.addLayout(cols)

        # guided
        g = card()
        gl = QtWidgets.QVBoxLayout(g)
        gl.setContentsMargins(16, 14, 16, 14)
        gl.setSpacing(10)
        gl.addWidget(label("Guided calibration", "heading"))
        gl.addWidget(label("Choose the direction that matches the setup, then capture at least two known loads.",
                           "muted"))
        drow = QtWidgets.QHBoxLayout()
        drow.setSpacing(10)
        self.dir_group = QtWidgets.QButtonGroup(self)
        self.dir_inc = button("Low to high\nStart unloaded at zero, then add known weights.", checkable=True,
                              direction=True)
        self.dir_dec = button("High to low\nStart with the heaviest weight, remove weight, finish at zero.",
                              checkable=True, direction=True)
        for b, d in ((self.dir_inc, INCREASING), (self.dir_dec, DECREASING)):
            b.setMinimumHeight(64)
            b.clicked.connect(lambda _=False, dd=d: self._set_direction(dd))
            self.dir_group.addButton(b)
            drow.addWidget(b, 1)
        self.dir_inc.setChecked(True)
        gl.addLayout(drow)
        mrow = QtWidgets.QHBoxLayout()
        mrow.setSpacing(8)
        self.known_mass_lbl = label("NEXT KNOWN MASS", "metricLabel")
        mcol = QtWidgets.QVBoxLayout()
        mcol.addWidget(self.known_mass_lbl)
        self.known_mass = _num_edit("kg", 140)
        self.known_mass.setText("1.0")
        mcol.addWidget(self.known_mass)
        mrow.addLayout(mcol)
        self.unit_lbl = label("kg", "muted")
        mrow.addWidget(self.unit_lbl, 0, QtCore.Qt.AlignmentFlag.AlignBottom)
        mrow.addStretch(1)
        gl.addLayout(mrow)
        brow = QtWidgets.QHBoxLayout()
        brow.setSpacing(8)
        self.new_seq_btn = button("New sequence…", "warning")
        self.new_seq_btn.clicked.connect(self._new_sequence)
        self.cont_seq_btn = button("Continue existing…")
        self.cont_seq_btn.clicked.connect(self._continue_sequence)
        self.finish_zero_btn = button("Finish at zero…", "success")
        self.finish_zero_btn.clicked.connect(self._finish_at_zero)
        for b in (self.new_seq_btn, self.cont_seq_btn, self.finish_zero_btn):
            brow.addWidget(b)
        brow.addStretch(1)
        gl.addLayout(brow)
        # Re-zero, as in the station's Calibration tab: only the zero moves.
        zr = QtWidgets.QHBoxLayout()
        zr.setSpacing(8)
        self.rezero_btn = button("Re-zero…", "accent")
        self.rezero_btn.setToolTip("Nothing on the cell: the reading now becomes 0. The whole curve moves, "
                                   "so the slope stays.")
        self.rezero_btn.clicked.connect(self._rezero)
        self.undo_zero_btn = button("Undo re-zero")
        self.undo_zero_btn.clicked.connect(self._undo_rezero)
        self.rezero_lbl = label("", "muted")
        self.rezero_lbl.setWordWrap(True)
        zr.addWidget(self.rezero_btn)
        zr.addWidget(self.undo_zero_btn)
        zr.addWidget(self.rezero_lbl, 1)
        gl.addLayout(zr)
        left.addWidget(g)

        # points table
        pc = card()
        pl = QtWidgets.QVBoxLayout(pc)
        pl.setContentsMargins(16, 14, 16, 14)
        pl.setSpacing(10)
        pl.addWidget(label("Points and residuals", "heading"))
        self.table = QtWidgets.QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["MASS", "READING", "FIT", "RESIDUAL"])
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setAlternatingRowColors(True)
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.table.setMinimumHeight(220)
        self.table.itemSelectionChanged.connect(self._on_row_selected)
        pl.addWidget(self.table)
        self.warn_lbl = label("", notice="warn")
        self.warn_lbl.hide()
        pl.addWidget(self.warn_lbl)
        left.addWidget(pc)
        left.addStretch(1)

        # plot
        plc = card()
        pll = QtWidgets.QVBoxLayout(plc)
        pll.setContentsMargins(16, 14, 16, 14)
        pll.setSpacing(8)
        pll.addWidget(label("Fit", "heading"))
        self.plot = pg.PlotWidget()
        self.plot.setBackground(T.PANEL_BACKGROUND)
        self.plot.setMinimumHeight(330)
        T.style_plot(self.plot.getPlotItem())
        self.fit_curve = self.plot.plot([], [], pen=pg.mkPen(T.PLOT_KG1000, width=2))
        self.scatter = pg.ScatterPlotItem(size=11, pen=pg.mkPen(T.APP_BACKGROUND, width=1.5),
                                          brush=pg.mkBrush(T.CALIBRATION_ACCENT))
        self.zero_scatter = pg.ScatterPlotItem(size=13, pen=pg.mkPen(T.TEXT_PRIMARY, width=2),
                                               brush=pg.mkBrush(T.APP_BACKGROUND), symbol="d")
        self.live_line = pg.InfiniteLine(angle=90, pen=pg.mkPen(T.WARNING_BORDER, width=1, style=QtCore.Qt.PenStyle.DashLine))
        self.plot.addItem(self.scatter)
        self.plot.addItem(self.zero_scatter)
        self.plot.addItem(self.live_line)
        pll.addWidget(self.plot, 1)
        self.eq_lbl = label("", "mono")
        self.eq_lbl.setWordWrap(True)
        pll.addWidget(self.eq_lbl)
        right.addWidget(plc)

        # advanced
        adv = card()
        al = QtWidgets.QVBoxLayout(adv)
        al.setContentsMargins(16, 12, 16, 12)
        al.setSpacing(10)
        self.adv_toggle = button("Advanced fit and manual point tools  ▸", checkable=True)
        self.adv_toggle.toggled.connect(self._toggle_advanced)
        al.addWidget(self.adv_toggle)
        self.adv_body = QtWidgets.QWidget()
        ab = QtWidgets.QVBoxLayout(self.adv_body)
        ab.setContentsMargins(0, 0, 0, 0)
        ab.setSpacing(10)
        r1 = QtWidgets.QHBoxLayout()
        r1.setSpacing(8)
        r1.addWidget(label("Regression", "secondary"))
        self.mode_combo = QtWidgets.QComboBox()
        self.mode_combo.addItems(C.FIT_MODES)
        self.mode_combo.currentTextChanged.connect(self._on_mode_changed)
        r1.addWidget(self.mode_combo)
        self.refit_btn = button("Refit", "info")
        self.refit_btn.clicked.connect(self._refit)
        r1.addWidget(self.refit_btn)
        r1.addStretch(1)
        ab.addLayout(r1)
        self.preserve_chk = QtWidgets.QCheckBox("Preserve regression when changing zero point")
        self.preserve_chk.toggled.connect(self._on_preserve)
        ab.addWidget(self.preserve_chk)
        r2 = QtWidgets.QHBoxLayout()
        r2.setSpacing(8)
        r2.addWidget(label("Capture samples", "secondary"))
        self.samples_spin = QtWidgets.QSpinBox()
        self.samples_spin.setRange(1, 5000)
        self.samples_spin.setValue(C.DEFAULT_CAPTURE_SAMPLES)
        self.samples_spin.setFixedWidth(100)
        r2.addWidget(self.samples_spin)
        self.settle_lbl = label("Max settle", "secondary")
        r2.addWidget(self.settle_lbl)
        self.max_settle_edit = _num_edit("", 110)
        r2.addWidget(self.max_settle_edit)
        self.settle_unit = label("mV", "muted")
        r2.addWidget(self.settle_unit)
        r2.addStretch(1)
        ab.addLayout(r2)
        ab.addWidget(_divider())
        ab.addWidget(label("MANUAL POINT", "metricLabel"))
        r3 = QtWidgets.QHBoxLayout()
        r3.setSpacing(8)
        self.man_mass = _num_edit("mass", 110)
        self.man_raw = _num_edit("reading", 150)
        self.use_live_btn = button("Use live")
        self.use_live_btn.clicked.connect(self._use_live)
        self.add_point_btn = button("Add / update", "success")
        self.add_point_btn.clicked.connect(self._add_manual_point)
        self.remove_point_btn = button("Remove selected", "error")
        self.remove_point_btn.clicked.connect(self._remove_selected)
        for w in (self.man_mass, self.man_raw, self.use_live_btn):
            r3.addWidget(w)
        r3.addStretch(1)
        ab.addLayout(r3)
        r3b = QtWidgets.QHBoxLayout()
        r3b.setSpacing(8)
        r3b.addWidget(self.add_point_btn)
        r3b.addWidget(self.remove_point_btn)
        r3b.addStretch(1)
        ab.addLayout(r3b)
        r4 = QtWidgets.QHBoxLayout()
        r4.setSpacing(8)
        self.capture_zero_btn = button("Capture zero for the fit")
        self.capture_zero_btn.setToolTip("A new zero point: the fit is calculated again, so the slope can change. "
                                         "To set only the zero use Re-zero.")
        self.capture_zero_btn.clicked.connect(self._capture_tare)
        self.remove_zero_btn = button("Remove zero")
        self.remove_zero_btn.clicked.connect(self._remove_zero)
        self.reset_btn = button("Reset channel", "error")
        self.reset_btn.clicked.connect(self._reset_channel)
        for w in (self.capture_zero_btn, self.remove_zero_btn, self.reset_btn):
            r4.addWidget(w)
        r4.addStretch(1)
        ab.addLayout(r4)
        ab.addWidget(_divider())
        ab.addWidget(label("MANUAL LINEAR (y = m·x + b, x in volts or counts)", "metricLabel"))
        r5 = QtWidgets.QHBoxLayout()
        r5.setSpacing(8)
        self.man_m = _num_edit("m", 160)
        self.man_b = _num_edit("b", 120)
        self.apply_linear_btn = button("Apply linear", "info")
        self.apply_linear_btn.clicked.connect(self._apply_manual_linear)
        for w in (self.man_m, self.man_b, self.apply_linear_btn):
            r5.addWidget(w)
        r5.addStretch(1)
        ab.addLayout(r5)
        self.adv_body.hide()
        al.addWidget(self.adv_body)
        right.addWidget(adv)
        right.addStretch(1)

        self.status = label("", notice="info")
        lay.addWidget(self.status)

    # ------------------------------------------------------------------
    # File / draft
    # ------------------------------------------------------------------
    def _load(self, *, initial: bool = False) -> None:
        try:
            current = C.load_file(self.path)
        except Exception as e:
            current = C.default_calibration()
            self.set_status(f"Could not read {self.path.name}: {e}. Starting empty; Save will refuse to overwrite "
                            f"until the file is fixed.", "danger")
        self.cfg = current
        self.base_revision = int(current.get("revision", 0))
        self.dirty_channels = set()
        self.station_base = {}
        draft = C.load_draft(self.path) if initial else None
        if draft is not None:
            self.cfg = draft["calibration"]
            self.dirty_channels = set(draft.get("dirty_channels") or [draft.get("channel", "ch1")])
            self.fit_mode = draft.get("fit_mode", "best")
            self.preserve = bool(draft.get("preserve", False))
            self.base_revision = int(draft.get("base_revision", self.base_revision))
            self.station_base = dict(draft.get("station_base") or {})
            self.set_status(f"Restored an unsaved draft from {draft.get('saved_at', 'earlier')}. Save or Discard it.",
                            "warn")
        elif not initial or not self.status.text():
            self.set_status(f"Loaded {self.path.name} (revision {self.base_revision}).", "info")
        self.mode_combo.blockSignals(True)
        self.mode_combo.setCurrentText(self.fit_mode)
        self.mode_combo.blockSignals(False)
        self.preserve_chk.blockSignals(True)
        self.preserve_chk.setChecked(self.preserve)
        self.preserve_chk.blockSignals(False)
        self._refresh()

    def _mark_dirty(self) -> None:
        self.dirty_channels.add(self.key)
        try:
            C.save_draft(self.path, {"calibration": self.cfg, "channel": self.key, "fit_mode": self.fit_mode,
                                     "preserve": self.preserve, "base_revision": self.base_revision,
                                     "dirty_channels": sorted(self.dirty_channels),
                                     "station_base": {k: self.station_base.get(k) for k in self.dirty_channels
                                                      if k in C.SYNCED}})
        except Exception as e:
            self.set_status(f"Draft autosave failed: {e}", "warn")
        self._refresh()

    def _save(self) -> None:
        if self.in_use:
            self.set_status(IN_USE_TEXT, "warn")
            return
        key = self.key
        try:
            saved = C.save_channel(self.path, self.cfg, key, self.base_revision, self.station_base.get(key))
        except C.StaleCalibration as e:
            self.set_status(str(e), "danger")
            return
        except Exception as e:
            self.set_status(f"Save failed: {e}", "danger")
            return
        others = {k: copy.deepcopy(self.cfg["extra_channels"][k]) for k in self.dirty_channels
                  if k != key and k in self.cfg.get("extra_channels", {})}
        self.cfg = copy.deepcopy(saved)
        self.cfg["extra_channels"].update(others)
        C.sync_legacy(self.cfg)
        self.base_revision = int(saved["revision"])
        self.dirty_channels.discard(key)
        if self.dirty_channels:
            self._mark_dirty_keep()
        else:
            C.clear_draft(self.path)
        self.set_status(f"Saved {self.sensor.label} to {self.path.name} (revision {self.base_revision}); backup in "
                        f"calibration_backups/." + (" It is sent to the ground station when connected."
                                                     if key in C.SYNCED else ""), "ok")
        self._refresh()
        self.saved.emit()

    def _mark_dirty_keep(self) -> None:
        C.save_draft(self.path, {"calibration": self.cfg, "channel": self.key, "fit_mode": self.fit_mode,
                                 "preserve": self.preserve, "base_revision": self.base_revision,
                                 "dirty_channels": sorted(self.dirty_channels),
                                     "station_base": {k: self.station_base.get(k) for k in self.dirty_channels
                                                      if k in C.SYNCED}})

    def _discard(self) -> None:
        if not self.dirty:
            return
        if not _confirm(self, "Discard unsaved calibration changes?",
                        "This removes the local draft and reloads the calibration file. The file is not changed."):
            return
        C.clear_draft(self.path)
        self._load()
        self.set_status("Draft discarded; calibration file reloaded.", "info")

    def _reload(self) -> None:
        if self.dirty:
            self.set_status("Unsaved changes: Save or Discard them before reloading.", "warn")
            return
        self._load()

    # ------------------------------------------------------------------
    # Sensor / direction
    # ------------------------------------------------------------------
    def _select_sensor(self, s: C.Sensor) -> None:
        if self.capture_busy:
            self.sensor_btns[self.key].setChecked(True)
            return
        self.sensor = s
        self.unit = ReadingUnit(s)
        self.man_mass.clear()
        self.man_raw.clear()
        self.max_settle_edit.clear()
        self._refresh()

    def _set_direction(self, d: str) -> None:
        self.direction = d
        self._refresh()

    # ------------------------------------------------------------------
    # Live samples and capture
    # ------------------------------------------------------------------
    def on_samples(self, b: dict) -> None:
        board_us, chans = b["board_us"], b["channel"]
        volts, iadc = b["volts"], b["iadc"]
        items: dict[str, list] = {"ch1": [], "ch0": [], "iadc": []}
        for i in range(len(board_us)):
            c = chans[i]
            if c == 1:
                items["ch1"].append(((board_us[i], 1), volts[i]))
            elif c == 0:
                items["ch0"].append(((board_us[i], 0), volts[i]))
            items["iadc"].append(((board_us[i], c), float(iadc[i])))
        for k, v in items.items():
            self._live[k].extend(x[1] for x in v)
        if self._capture is not None:
            self._capture.feed(items[self._capture_key])
            if self._capture_cb:
                self._capture_cb[0](len(self._capture.values), self._capture.target)
            if self._capture.done:
                self._finish_capture()

    def start_capture(self, progress: Callable[[int, int], None],
                      done: Callable[[Optional[C.CaptureSummary], Optional[str]], None]) -> bool:
        if self.capture_busy:
            return False
        self.capture_busy = True
        self._capture_key = self.key
        self._capture = C.CaptureSession(self.capture_target())
        self._capture_cb = (progress, done)
        self._refresh_steps()
        return True

    def abort_capture(self, reason: str) -> None:
        if self._capture is None:
            return
        cb = self._capture_cb
        self._capture = None
        self._capture_cb = None
        self.capture_busy = False
        if cb:
            cb[1](None, reason)
        self._refresh()

    def _check_capture(self) -> None:
        if self._capture is not None and self._capture.stalled():
            self.abort_capture("No new samples for 2 s; capture aborted. Calibration was not changed.")

    def _finish_capture(self) -> None:
        cap, cb = self._capture, self._capture_cb
        self._capture = None
        self._capture_cb = None
        self.capture_busy = False
        try:
            summary = C.summarize_capture(cap.values, self.guard())
        except C.CaptureError as e:
            cb[1](None, str(e))
            self._refresh()
            return
        cb[1](summary, None)
        self._refresh()

    # ------------------------------------------------------------------
    # Sequence
    # ------------------------------------------------------------------
    def _open_dialog(self, *, mode: str, replace: bool, weight: str, status: str) -> None:
        if self._dialog is not None:
            self._dialog.close()
        self._dialog = SequenceDialog(self, mode=mode, replace_existing=replace, weight=weight, status=status)
        self._dialog.finished.connect(lambda _r: setattr(self, "_dialog", None))
        self._dialog.show()

    def _new_sequence(self) -> None:
        desc = self.direction == DECREASING
        self._open_dialog(
            mode=C.SEQUENCE_POINT if desc else C.SEQUENCE_ZERO, replace=True,
            weight=self.known_mass.text() if desc else "0",
            status=("Keep the highest known load applied and capture it first. Then remove weight and capture "
                    "progressively lower points.") if desc else
                   "Remove all load, allow the reading to settle, and capture zero first.")

    def _continue_sequence(self) -> None:
        desc = self.direction == DECREASING
        self._open_dialog(
            mode=C.SEQUENCE_POINT, replace=False, weight=self.known_mass.text(),
            status=("Remove weight, let the reading settle, enter the lower remaining mass, and capture. Reusing a "
                    "mass replaces that point.") if desc else
                   ("Add weight, let the reading settle, enter the total known mass, and capture. Reusing a mass "
                    "replaces that point."))

    def _finish_at_zero(self) -> None:
        self._open_dialog(mode=C.SEQUENCE_ZERO, replace=False, weight="0",
                          status="Remove all load, wait for a stable reading, then capture the final zero point. "
                                 "Existing weighted points are kept.")

    def apply_sequence(self, mode: str, weight: float, raw: float, replace: bool) -> None:
        C.apply_sequence_capture(self.cfg, self.key, mode, weight, raw, replace)
        err = C.refresh_fit(self.cfg, self.key, self.fit_mode)
        self._mark_dirty()
        what = "zero" if mode == C.SEQUENCE_ZERO else f"{weight:g} {self.sensor.expected_unit}"
        if err:
            self.set_status(f"Captured {what} locally, but the refit failed: {err}.", "warn")
        else:
            self.set_status(f"Captured {what} on {self.sensor.label} locally. Save to write it to the file.", "ok")

    def points_summary(self) -> str:
        ch = C.get_channel(self.cfg, self.key)
        if not ch or (not ch["points"] and ch.get("zero_raw") is None):
            return "No points yet."
        lines = []
        if ch.get("zero_raw") is not None:
            lines.append(f"zero  → {self.unit.fmt(ch['zero_raw'])}")
        for p in sorted(ch["points"], key=lambda p: p["expected"]):
            lines.append(f"{p['expected']:g} {self.sensor.expected_unit} → {self.unit.fmt(p['raw'])}")
        return "\n".join(lines)

    # ------------------------------------------------------------------
    # Advanced
    # ------------------------------------------------------------------
    def _toggle_advanced(self, on: bool) -> None:
        self.adv_body.setVisible(on)
        self.adv_toggle.setText("Advanced fit and manual point tools  " + ("▾" if on else "▸"))

    def _on_mode_changed(self, mode: str) -> None:
        self.fit_mode = mode

    def _on_preserve(self, on: bool) -> None:
        self.preserve = bool(on)

    def _refit(self) -> None:
        try:
            chosen = C.refit_channel(self.cfg, self.key, self.fit_mode)
        except ValueError as e:
            self.set_status(f"Refit failed: {e}", "danger")
            return
        self._mark_dirty()
        self.set_status(f"Refit {self.sensor.label}: {chosen}.", "ok")

    def _use_live(self) -> None:
        live = self._live_value()
        if live is not None:
            self.man_raw.setText(self.unit.entry(live))

    def _add_manual_point(self) -> None:
        mass = _float(self.man_mass.text())
        raw = self.unit.parse(self.man_raw.text())
        if mass is None or raw is None:
            self.set_status("Enter a finite mass and reading.", "warn")
            return
        sel = self._selected_point_index()
        try:
            if sel is not None and abs(mass) > C.ZERO_TOL:
                C.update_point(self.cfg, self.key, sel, mass, raw)
            else:
                C.upsert_point(self.cfg, self.key, mass, raw, self.preserve)
        except (ValueError, IndexError) as e:
            self.set_status(str(e), "warn")
            return
        err = C.refresh_fit(self.cfg, self.key, self.fit_mode)
        self._mark_dirty()
        self.set_status(f"Point {mass:g} → {self.unit.fmt(raw)} set." + (f" Refit failed: {err}" if err else ""),
                        "warn" if err else "ok")

    def _selected_point_index(self) -> Optional[int]:
        rows = self.table.selectionModel().selectedRows() if self.table.selectionModel() else []
        if not rows:
            return None
        item = self.table.item(rows[0].row(), 0)
        idx = item.data(QtCore.Qt.ItemDataRole.UserRole) if item else None
        return None if idx is None or idx < 0 else int(idx)

    def _on_row_selected(self) -> None:
        rows = self.table.selectionModel().selectedRows()
        if not rows:
            return
        item = self.table.item(rows[0].row(), 0)
        idx = item.data(QtCore.Qt.ItemDataRole.UserRole)
        ch = C.get_channel(self.cfg, self.key)
        if ch is None:
            return
        if idx == -1:
            self.man_mass.setText("0")
            self.man_raw.setText(self.unit.entry(ch["zero_raw"]))
        elif idx is not None and 0 <= idx < len(ch["points"]):
            p = ch["points"][idx]
            self.man_mass.setText(f"{p['expected']:g}")
            self.man_raw.setText(self.unit.entry(p["raw"]))

    def _remove_selected(self) -> None:
        rows = self.table.selectionModel().selectedRows()
        if not rows:
            self.set_status("Select a point to remove.", "warn")
            return
        idx = self.table.item(rows[0].row(), 0).data(QtCore.Qt.ItemDataRole.UserRole)
        if idx == -1:
            self._remove_zero()
            return
        if C.remove_point(self.cfg, self.key, int(idx)):
            C.refresh_fit(self.cfg, self.key, self.fit_mode)
            self._mark_dirty()
            self.set_status("Point removed.", "info")

    def _remove_zero(self) -> None:
        if C.remove_zero(self.cfg, self.key):
            C.refresh_fit(self.cfg, self.key, self.fit_mode)
            self._mark_dirty()
            self.set_status("Zero removed.", "info")

    def _rezero_blocked(self) -> str:
        """Why this cell cannot be re-zeroed now, or ""."""
        if self.in_use:
            return IN_USE_TEXT
        if not C.ChannelEval(C.get_channel(self.cfg, self.key)).valid:
            return "Calibrate this cell first."
        if self.key in self.dirty_channels:
            return "Save or discard the changes first."
        return ""

    def _save_whole(self, ch: dict) -> bool:
        """Save this cell's channel at once."""
        self.cfg["extra_channels"][self.key] = copy.deepcopy(ch)
        self._mark_dirty()
        self._save()
        if self.key in self.dirty_channels:      # refused: the reason is shown, nothing stays half done
            reason = self.status.text()
            self.dirty_channels.discard(self.key)
            if self.dirty_channels:
                self._mark_dirty_keep()
            else:
                C.clear_draft(self.path)
            self.cfg["extra_channels"][self.key] = C.get_channel(C.load_file(self.path), self.key) or C.empty_channel()
            self._refresh()
            self.set_status(reason, "danger")
            return False
        return True

    def _rezero(self) -> None:
        if self.capture_busy or self._rezero_blocked():
            return
        key = self.key

        def done(summary, error):
            if error:
                self.set_status(error, "danger")
                return
            ch = C.get_channel(self.cfg, key)
            if key != self.key or self._rezero_blocked():
                self.set_status("Not re-zeroed: the calibration changed during the measurement. Try again.", "warn")
                return
            now, old = C.evaluate(ch, summary.mean), copy.deepcopy(ch)
            try:
                new = C.rezeroed(ch, summary.mean)
            except ValueError as e:
                self.set_status(f"Not re-zeroed: {e}.", "warn")
                return
            if not _confirm(self, f"Re-zero the {self.sensor.label}?",
                            f"It reads {now:+.3f} {self.sensor.expected_unit} now. This becomes 0.\n\n"
                            "Nothing may hang or press on it, except what should not be weighed. "
                            "The curve moves as a whole: a change in voltage gives the same change in kg as before."):
                self.set_status("Not re-zeroed.", "info")
                return
            # The station may have sent another calibration while the question was open.
            if self._rezero_blocked() or not C.same_channel(old, C.get_channel(self.cfg, key)):
                self.set_status("Not re-zeroed: the calibration changed meanwhile. Try again.", "warn")
                return
            if self._save_whole(new):
                self._rezeroed[key] = (old, float(summary.mean))
                self._refresh()
                self.set_status(f"{self.sensor.label} re-zeroed: {now:+.3f} {self.sensor.expected_unit} is now 0. "
                                "It is sent to the ground station when connected.", "ok")

        if self.start_capture(lambda n, t: self.set_status(f"Measuring the zero: {n}/{t}…", "info"), done):
            self.set_status("Measuring the zero…", "info")

    def _undo_rezero(self) -> None:
        last = self._rezeroed.get(self.key)
        if last is None or self.capture_busy or self._rezero_blocked() or not self._zero_is(last[1]):
            return
        if self._save_whole(last[0]):
            self._rezeroed.pop(self.key, None)
            self._refresh()
            self.set_status(f"{self.sensor.label}: the zero from before is back.", "ok")

    def _zero_is(self, zero: float) -> bool:
        z = (C.get_channel(self.cfg, self.key) or {}).get("zero_raw")
        return z is not None and abs(z - zero) <= 1e-6 * abs(zero) + 1e-12      # the station keeps f32

    def _capture_tare(self) -> None:
        def done(summary, error):
            if error:
                self.set_status(error, "danger")
                return
            C.set_zero_raw(self.cfg, self.key, summary.mean, self.preserve)
            err = C.refresh_fit(self.cfg, self.key, self.fit_mode)
            self._mark_dirty()
            self.set_status(f"Zero set to {self.unit.fmt(summary.mean)} ({summary.stats_text(self.guard())})"
                            + (" with points shifted to keep the regression." if self.preserve else ".")
                            + (f" Refit failed: {err}" if err else ""), "ok")

        if self.start_capture(lambda n, t: self.set_status(f"Capturing zero: {n}/{t}…", "info"), done):
            self.set_status("Capturing zero…", "info")

    def _capture_ambient_zero(self) -> None:
        """The PT's zero at ambient: a tare that keeps the slope (the stored
        points move with the zero, as "Preserve regression")."""
        def done(summary, error):
            if error:
                self.set_status(error, "danger")
                return
            ch = C.get_channel(self.cfg, self.key)
            had_zero = bool(ch and ch.get("zero_raw") is not None)
            C.set_zero_raw(self.cfg, self.key, summary.mean, True)
            err = C.refresh_fit(self.cfg, self.key, self.fit_mode)
            self._mark_dirty()
            self.set_status(f"Ambient zero set to {self.unit.fmt(summary.mean)} ({summary.stats_text(self.guard())})"
                            + ("; slope kept. Save to use it." if had_zero else
                               "; there was no zero before, so it joins the fit as a 0 psi point. Check the fit.")
                            + (f" Refit failed: {err}" if err else ""), "ok" if had_zero and not err else "warn")

        if self.start_capture(lambda n, t: self.set_status(f"Capturing ambient zero: {n}/{t}…", "info"), done):
            self.set_status("Capturing ambient zero (PT vented to ambient)…", "info")

    def _reset_channel(self) -> None:
        if not _confirm(self, f"Reset {self.sensor.label}?",
                        "This clears every point, the zero and the fit for this sensor in the draft. Nothing is "
                        "written until you Save."):
            return
        C.reset_channel(self.cfg, self.key)
        self._mark_dirty()
        self.set_status(f"{self.sensor.label} reset in the draft.", "warn")

    def _apply_manual_linear(self) -> None:
        m, b = _float(self.man_m.text()), _float(self.man_b.text())
        if m is None or b is None:
            self.set_status("Enter finite m and b.", "warn")
            return
        C.set_manual_linear(self.cfg, self.key, m, b)
        self._mark_dirty()
        self.set_status(f"Manual linear fit applied: y = {m:g}·x {b:+g}.", "ok")

    # ------------------------------------------------------------------
    # Refresh
    # ------------------------------------------------------------------
    def set_status(self, text: str, tone: str = "info") -> None:
        self.status.setText(text)
        set_prop(self.status, "notice", tone)

    def _live_value(self) -> Optional[float]:
        d = self._live[self.key]
        if not d:
            return None
        tail = list(d)[-50:]
        return sum(tail) / len(tail)

    def _refresh_live(self) -> None:
        live = self._live_value()
        ch = C.get_channel(self.cfg, self.key)
        self.m_live.set(self.unit.fmt(live), None if live is not None else "muted")
        st = self.station_channel()
        if st is not None and self.key in C.SYNCED and not C.same_channel(st, ch):
            st = None                        # edited or saved here, not the station's yet
        if st is not None:
            # What the HTFP applies: the station's channel (the PT on connector volts).
            raw = None if live is None else (C.pt_volts(live) if self.key == "iadc" else live)
            cal = None if raw is None else C.evaluate(st, raw)
            self.m_cal.title.setText("CALIBRATED (STATION)")
        else:
            cal = C.evaluate(ch, live) if (ch is not None and live is not None) else None
            self.m_cal.title.setText("CALIBRATED")
        self.m_cal.set("—" if cal is None else f"{cal:.3f} {self.sensor.expected_unit}", "accent" if cal is not None else "muted")
        if live is not None:
            self.live_line.setPos(live * (1e3 if self.unit.volts else 1.0))
            self.live_line.show()
        else:
            self.live_line.hide()

    def _refresh_steps(self) -> None:
        ch = C.get_channel(self.cfg, self.key)
        has = bool(ch and (ch["points"] or ch.get("zero_raw") is not None))
        if self.capture_busy:
            step = 2
        elif self.key in self.dirty_channels:
            step = 3
        elif has:
            step = 1
        else:
            step = 0
        for i, chip in enumerate(self.steps):
            chip.setChecked(i == step)

    def _refresh(self) -> None:
        self._take_station()
        s = self.sensor
        ch = C.get_channel(self.cfg, self.key)
        self.file_lbl.setText(f"{self.path.name} · {self.path.parent.name}/")
        self.file_lbl.setToolTip(str(self.path))
        self._set_badge(self.rev_badge, f"REV {self.base_revision}", "muted")
        dirty_here = self.key in self.dirty_channels
        if self.dirty:
            others = sorted(self.dirty_channels - {self.key})
            txt = "UNSAVED" + (f" (+{', '.join(others)})" if others else "")
            self._set_badge(self.dirty_badge, txt, "warn")
        else:
            self._set_badge(self.dirty_badge, "SAVED", "ok")
        self.save_btn.setText(f"Save {s.label}")
        self.save_btn.setEnabled(dirty_here and not self.capture_busy and not self.in_use)
        self.discard_btn.setEnabled(self.dirty and not self.capture_busy and not self.in_use)
        self.reload_btn.setEnabled(not self.capture_busy and not self.in_use)
        self.unit_lbl.setText(s.expected_unit)
        self.known_mass.setPlaceholderText(s.expected_unit)
        self.known_mass_lbl.setText("CURRENT MASS (START HIGH)" if self.direction == DECREASING else "NEXT KNOWN MASS")
        self.m_live.title.setText(f"LIVE READING ({self.unit.label.upper()})")
        self.m_fit.set(C.fit_mode_of(ch), "accent" if C.fit_mode_of(ch) != "none" else "muted")
        self.m_zero.set(self.unit.fmt(ch.get("zero_raw")) if ch else "—")
        npts = len(ch["points"]) if ch else 0
        self.m_pts.set(f"{npts} + {'zero' if ch and ch.get('zero_raw') is not None else 'no zero'}")
        has_zero = bool(ch and ch.get("zero_raw") is not None)
        busy = self.capture_busy
        self.new_seq_btn.setEnabled(not busy)
        self.cont_seq_btn.setVisible((self.direction == INCREASING and has_zero) or
                                     (self.direction == DECREASING and npts > 0))
        self.finish_zero_btn.setVisible(self.direction == DECREASING and npts > 0 and not has_zero)
        owned = self.station_owned
        for w in (self.cont_seq_btn, self.finish_zero_btn, self.capture_zero_btn, self.add_point_btn,
                  self.refit_btn, self.reset_btn, self.apply_linear_btn, self.remove_point_btn, self.remove_zero_btn):
            w.setEnabled(not busy and not owned and not self.in_use)
        self.new_seq_btn.setEnabled(not busy and not owned and not self.in_use)
        cell = self.key in C.SYNCED              # the PT is zeroed at the station
        why = self._rezero_blocked()
        last = self._rezeroed.get(self.key)
        self.rezero_btn.setVisible(cell)
        self.rezero_btn.setEnabled(not busy and not why)
        self.undo_zero_btn.setVisible(cell and last is not None and self._zero_is(last[1]))
        self.undo_zero_btn.setEnabled(not busy and not why)
        self.rezero_lbl.setText((why or "Moves the curve so that the empty cell reads 0. The slope stays.") if cell else "")
        rev = (self.station or {}).get("revision")
        shared = self.key in C.SYNCED and self.station_channel() is not None
        self.station_lbl.setVisible(owned or shared or self.in_use)
        self.station_lbl.setText(
            IN_USE_TEXT if self.in_use else
            f"The station has a calibration for this cell (revision {rev}). What you save here goes to the station too."
            if shared else
            f"The ground station owns this channel's calibration (revision {rev}): zero and calibrate it "
            "at the station (its Re-zero moves only the zero). The station's calibration is what the HTFP "
            "uses; the local entries below are kept in the file but not applied, and are read-only here."
            if owned else "")
        for b in self.sensor_btns.values():
            b.setEnabled(not busy)
        self.settle_unit.setText(self.unit.label)
        g = C.capture_guard(self.key)
        self.max_settle_edit.setPlaceholderText(self.unit.entry(g.max_settle) if self.unit.volts else f"{g.max_settle:g}")
        # The PT runs on the station's calibration for now (calibration.StationPtEval),
        # which needs no zero: no prompt for the file's PT points.
        needs_zero = (self.key == "iadc" and not getattr(C.Calibration(None).iadc, "station_default", False)
                      and sensor_fault.pt_needs_zero(C.ChannelEval(ch)))
        needs_zero = needs_zero and not owned
        self.pt_zero_lbl.setVisible(needs_zero)
        self.pt_zero_btn.setVisible(needs_zero)
        self.pt_zero_btn.setEnabled(not busy and not self.in_use)
        self._fill_table(ch)
        self._fill_plot(ch)
        self._refresh_steps()
        self._refresh_live()
        if self._dialog is not None:
            self._dialog._sync()

    def _fill_table(self, ch: Optional[dict]) -> None:
        res = C.residuals(ch)
        self.table.setRowCount(len(res))
        index_of = {}
        if ch:
            for i, p in enumerate(ch["points"]):
                index_of[(p["expected"], p["raw"])] = i
        u = self.sensor.expected_unit
        for r, x in enumerate(res):
            idx = -1 if x.is_zero else index_of.get((x.expected, x.raw), None)
            cells = [("zero" if x.is_zero else f"{x.expected:g} {u}"), self.unit.fmt(x.raw),
                     "—" if x.predicted is None else f"{x.predicted:.3f}",
                     "—" if x.residual is None else f"{x.residual:+.3f}"]
            for c, text in enumerate(cells):
                item = QtWidgets.QTableWidgetItem(text)
                item.setTextAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter
                                      if c else QtCore.Qt.AlignmentFlag.AlignLeft | QtCore.Qt.AlignmentFlag.AlignVCenter)
                if c == 0:
                    item.setData(QtCore.Qt.ItemDataRole.UserRole, idx)
                self.table.setItem(r, c, item)
        warns = C.step_consistency_warnings([(raw, e) for raw, e in C.points_for_fit(ch)], u) if ch else []
        self.warn_lbl.setVisible(bool(warns))
        self.warn_lbl.setText("\n".join(warns))

    def _fill_plot(self, ch: Optional[dict]) -> None:
        T.style_plot(self.plot.getPlotItem(), left=self.sensor.expected_unit, bottom=f"reading ({self.unit.label})")
        scale = 1e3 if self.unit.volts else 1.0
        pts = ch["points"] if ch else []
        self.scatter.setData([p["raw"] * scale for p in pts], [p["expected"] for p in pts])
        if ch and ch.get("zero_raw") is not None:
            self.zero_scatter.setData([ch["zero_raw"] * scale], [0.0])
        else:
            self.zero_scatter.setData([], [])
        self.live_line.setPen(pg.mkPen(T.WARNING_BORDER, width=1, style=QtCore.Qt.PenStyle.DashLine))
        xs = [x for x, _ in C.points_for_fit(ch)]
        self.fit_curve.setPen(pg.mkPen(self.sensor.color, width=2))
        if ch and len(xs) >= 1 and C.evaluate(ch, xs[0]) is not None:
            lo, hi = min(xs), max(xs)
            pad = (hi - lo) * 0.1 or abs(lo) * 0.1 or 1.0
            n = 120
            gx = [lo - pad + (hi - lo + 2 * pad) * i / (n - 1) for i in range(n)]
            gy = [C.evaluate(ch, x) for x in gx]
            self.fit_curve.setData([x * scale for x in gx], gy)
        else:
            self.fit_curve.setData([], [])
        self.eq_lbl.setText(C.fit_equation(ch, "V" if self.unit.volts else "raw") +
                            ("" if not ch or ch.get("zero_raw") is None else "   (tared at the zero)"))

    @staticmethod
    def _set_badge(lbl: QtWidgets.QLabel, text: str, tone: str) -> None:
        lbl.setText(text)
        set_prop(lbl, "badge", tone)

    def closeEvent(self, e) -> None:  # noqa: N802
        if self.capture_busy:
            self.abort_capture("Window closed.")
        if self._dialog is not None:
            self._dialog.close()
        # Unsaved edits stay in the draft file and come back next time.
        self.closed.emit()
        super().closeEvent(e)


def _float(text: str) -> Optional[float]:
    try:
        v = float(str(text).strip())
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def _divider() -> QtWidgets.QFrame:
    f = QtWidgets.QFrame()
    f.setProperty("divider", True)
    f.setFixedHeight(1)
    return f


def _confirm(parent, title: str, text: str) -> bool:
    r = QtWidgets.QMessageBox.question(parent, title, text,
                                       QtWidgets.QMessageBox.StandardButton.Yes | QtWidgets.QMessageBox.StandardButton.No,
                                       QtWidgets.QMessageBox.StandardButton.No)
    return r == QtWidgets.QMessageBox.StandardButton.Yes


def main() -> int:
    """Standalone editor (no live samples): edit points/fits by hand."""
    import argparse
    import sys
    ap = argparse.ArgumentParser(description="HTFP calibration editor")
    ap.add_argument("path", nargs="?", default=str(Path(__file__).with_name("loadcell_calibration.json")))
    args, qt = ap.parse_known_args()
    app = QtWidgets.QApplication([sys.argv[0], *qt])
    T.apply(app)
    w = CalibrationWindow(args.path)
    w.resize(1280, 900)
    w.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
