"""The window's side of the HTFP in place of the DAQ (control.py): the banner
shown on every page while the station has chosen this HTFP, the "Keep running"
question, and keeping the computer awake. It shows what the station says; it
overrides and hides nothing."""
from __future__ import annotations

import logging
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Optional

from PyQt6 import QtCore, QtWidgets

import control
from theme import button, card, label, set_prop

log = logging.getLogger("htfp.gs")
BATTERY_EVERY_S = 15.0


class ControlBanner(QtWidgets.QFrame):
    """Headline, refusal, conditions, missing calibrations, clock and battery."""

    def __init__(self, on_sync: Optional[Callable[[], None]] = None, parent=None) -> None:
        super().__init__(parent)
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        box = card()
        outer.addWidget(box)
        lay = QtWidgets.QVBoxLayout(box)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(6)
        self.headline = label("", notice="info")
        self.refusal = label("", notice="danger")
        self.conditions = label("", "secondary")
        self.notes = label("", notice="warn")
        self.clock = label("", notice="warn")
        for w in (self.headline, self.refusal, self.conditions, self.notes, self.clock):
            w.setWordWrap(True)
            # The station's words are shown as they are, never as markup.
            w.setTextFormat(QtCore.Qt.TextFormat.PlainText)
        lay.addWidget(self.headline)
        lay.addWidget(self.refusal)
        lay.addWidget(self.conditions)
        lay.addWidget(self.notes)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.clock, 1)
        self.sync_btn = button("Sync clock again", "info")
        if on_sync is not None:
            self.sync_btn.clicked.connect(lambda _=False: on_sync())
        row.addWidget(self.sync_btn)
        lay.addLayout(row)
        self._shown: Optional[tuple] = None
        self.hide()

    def show_view(self, v: control.ControlView, notes: tuple = ()) -> None:
        if (v, notes) == self._shown:
            return
        self._shown = (v, notes)
        self.setVisible(v.shown)
        if not v.shown:
            return
        self.headline.setText(v.headline)
        tone = "danger" if v.link_lost else "warn" if v.in_use or not v.known else "ok" if v.ready else "info"
        set_prop(self.headline, "notice", tone)
        self.refusal.setText(f"Station refuses the data: {v.refusal}" if v.refusal else "")
        self.refusal.setVisible(bool(v.refusal))
        # Old ticks say nothing about now.
        conds = v.conditions if v.known else ()
        # Failed ones a line each, the met ones together: the plots keep their room.
        lines = [f"✗ {name}: {why or 'not met'}" for name, ok, why in conds if not ok]
        met = "   ".join(f"✓ {name}" for name, ok, _ in conds if ok)
        self.conditions.setText("\n".join(lines + ([met] if met else [])))
        self.conditions.setVisible(bool(conds))
        self.notes.setText(" · ".join(n.rstrip(".") for n in notes))
        self.notes.setVisible(bool(notes))
        bad_clock = v.known and v.clock_failed
        ms = lambda x: "—" if x is None else f"{x:.0f} ms"  # noqa: E731
        self.clock.setText(f"Clock: {ms(v.clock_error_ms)} ahead of the station, offset {ms(v.clock_offset_ms)}, "
                           f"round trip {ms(v.round_trip_ms)}. Check the network delay and automatic time "
                           "changes on this computer." if bad_clock else "")
        self.clock.setVisible(bad_clock)
        self.sync_btn.setVisible(bad_clock)


def ask_keep_running(parent, view: control.ControlView, action: str) -> bool:
    """True: go on with `action` although the station uses this HTFP."""
    box = QtWidgets.QMessageBox(parent)
    box.setIcon(QtWidgets.QMessageBox.Icon.Warning)
    box.setWindowTitle("The station is using this HTFP")
    box.setText(view.closing_text)
    keep = box.addButton("Keep running", QtWidgets.QMessageBox.ButtonRole.RejectRole)
    go = box.addButton(action, QtWidgets.QMessageBox.ButtonRole.DestructiveRole)
    box.setDefaultButton(keep)
    box.setEscapeButton(keep)
    box.exec()
    return box.clickedButton() is go


def on_battery() -> Optional[bool]:
    """True on battery, False on mains, None unknown."""
    try:
        if sys.platform == "darwin":
            out = subprocess.run(["pmset", "-g", "batt"], capture_output=True, text=True, timeout=3).stdout
            return True if "'Battery Power'" in out else False if "'AC Power'" in out else None
        if sys.platform == "win32":
            import ctypes
            buf = (ctypes.c_ubyte * 12)()
            if not ctypes.windll.kernel32.GetSystemPowerStatus(buf):
                return None
            return {0: True, 1: False}.get(buf[0])
        mains = [p for p in Path("/sys/class/power_supply").glob("*") if (p / "online").exists()]
        return not any((p / "online").read_text().strip() == "1" for p in mains) if mains else None
    except (OSError, subprocess.SubprocessError):
        return None


class Power:
    """Keeps the computer awake while told to, and watches for battery."""

    def __init__(self) -> None:
        self.battery: Optional[bool] = None
        self.failed = False              # could not keep the computer awake
        self._proc: Optional[subprocess.Popen] = None
        self._awake = False
        self._next = 0.0

    def update(self, awake: bool) -> None:
        if awake != self._awake:
            self._awake = awake
            self._hold(awake)
        elif awake and self._proc is not None and self._proc.poll() is not None:
            self._proc, self.failed = None, True
        if awake and time.monotonic() >= self._next:
            self._next = time.monotonic() + BATTERY_EVERY_S
            threading.Thread(target=self._read_battery, daemon=True, name="battery").start()

    def _read_battery(self) -> None:
        self.battery = on_battery()

    def _hold(self, on: bool) -> None:
        self.failed = False
        if sys.platform == "win32":
            import ctypes
            # ES_CONTINUOUS | ES_SYSTEM_REQUIRED | ES_DISPLAY_REQUIRED
            self.failed = not ctypes.windll.kernel32.SetThreadExecutionState(0x80000003 if on else 0x80000000)
            return
        if not on:
            if self._proc is not None:
                self._proc.terminate()
                self._proc.wait()
                self._proc = None
            return
        # Both end by themselves when this process does.
        cmd = (["caffeinate", "-di", "-w", str(os.getpid())] if sys.platform == "darwin" else
               ["systemd-inhibit", "--what=idle:sleep", "--who=HTFP", "--why=The station uses this HTFP",
                "tail", f"--pid={os.getpid()}", "-f", "/dev/null"])
        try:
            self._proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                          stderr=subprocess.DEVNULL)
        except OSError as e:
            self.failed = True
            log.warning("cannot keep the computer awake: %s", e)

    def notes(self) -> tuple:
        return ((("This computer runs on battery: plug it in.",) if self.battery else ())
                + (("This computer may go to sleep: turn sleep off in its settings.",) if self.failed else ()))
