#! /usr/bin/env python3
"""HTFP UI entry point and the radio worker.

The worker thread owns the serial port (or the simulated board): it runs the
SiK radio check when the port opens, decodes link v2 frames, sends commands,
CONFIG and the once-a-second TIME_SYNC, calibrates samples, feeds session
recording and launch files, and hands the GUI batched samples and status.
"""
from __future__ import annotations

import dataclasses
import argparse
import math
import json
import os
import queue
import signal
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Optional

from PyQt6 import QtCore, QtWidgets

import htfp_protocol as P
import rfd_modem
import calibration
import control
from calibration import Calibration, pt_volts
import gs_link
import gs_pairing
import ui_settings
import gs_sd_export
import sensor_fault
import time_check
from thrust_load import ThrustLoad
from link import LinkDecoder
from radio import Radio, is_sim_port
from recording import CSV_HEADER_LINE, CsvSpooler, LaunchRecorder, RowBuilder

UI_DIR = Path(__file__).resolve().parent
REPO_ROOT = UI_DIR.parents[1]
DEFAULT_PROFILE = REPO_ROOT / "config" / "rfd-profile.json"
DATA_DIR = UI_DIR / "Data"
SETTINGS_PATH = ui_settings.SETTINGS_PATH
save_setting = ui_settings.save_setting
pt_role_at_start = ui_settings.pt_role_at_start
PT_ROLES = ui_settings.PT_ROLES


GS_LOG_NAME = "gs_link.log"


def attach_gs_log(data_dir: Path) -> Optional[Path]:
    """Always-on log of the GS link (status, errors, buffer, time check) in
    the data folder, whether or not a recording runs: 2 MB x 5 files."""
    import logging
    import logging.handlers
    lg = logging.getLogger("htfp.gs")
    lg.setLevel(logging.INFO)
    path = Path(data_dir) / GS_LOG_NAME
    for h in lg.handlers:
        if isinstance(h, logging.handlers.RotatingFileHandler) and Path(h.baseFilename) == path.resolve():
            return path
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        h = logging.handlers.RotatingFileHandler(path, maxBytes=2_000_000, backupCount=5, encoding="utf-8")
    except OSError:
        return None
    h.setFormatter(logging.Formatter("%(asctime)s.%(msecs)03d %(levelname)s %(message)s", "%Y-%m-%d %H:%M:%S"))
    lg.addHandler(h)
    return path


def _r(v):
    return None if v is None else round(v)


def default_baud(profile_path: Path) -> int:
    try:
        return rfd_modem.RadioProfile.load(profile_path).serial_baud
    except Exception:
        return 115200


class RadioWorker(QtCore.QThread):
    samples = QtCore.pyqtSignal(object)        # dict of lists, ~20 per second
    link_stats = QtCore.pyqtSignal(object)     # dict, 4 per second
    board_status = QtCore.pyqtSignal(object)   # htfp_protocol.Status
    gs_launch = QtCore.pyqtSignal()          # the station launched: start saving
    gs_status = QtCore.pyqtSignal(dict)        # ground-station link: {"ok", "label", "kind", "t0_utc_s"}
    hello = QtCore.pyqtSignal(object)          # htfp_protocol.Hello
    ack = QtCore.pyqtSignal(object)            # dict
    radio_check = QtCore.pyqtSignal(object)    # dict
    recording = QtCore.pyqtSignal(object)      # dict
    status = QtCore.pyqtSignal(str)
    link_state = QtCore.pyqtSignal(bool)
    calibration_status = QtCore.pyqtSignal(bool, str)
    # {"ch1": bool, "ch0": bool, "iadc": bool, "pt_needs_zero": bool}: which
    # channels the loaded calibration covers (ch0 False: the GS stream's
    # kg50_absent) and whether the PT calibration was never zeroed at ambient.
    calibration_channels = QtCore.pyqtSignal(object)

    ACK_GUARD_SECONDS = 0.5
    ACK_WAIT_TIMEOUT_SECONDS = 2.0
    TIME_SYNC_PERIOD_S = 1.0
    # No frame from the board for this long: check the port (pulled / replugged
    # USB radio), and say so in the status line.
    SILENT_CHECK_S = 3.0
    # Silent this long with the same port: reopen it anyway (a wedged
    # adapter), at most every SILENT_REOPEN_EVERY_S.
    SILENT_REOPEN_S = 15.0
    SILENT_REOPEN_EVERY_S = 30.0
    SAMPLE_EMIT_PERIOD_S = 0.01  # each block reaches the plots as it arrives
    STATS_EMIT_PERIOD_S = 0.25
    RECENT_SECONDS = 10.0

    def __init__(self, *, com_port: str, calibration_path: Path, baudrate: int = 115200,
                 radio_check: bool = True, profile_path: Path = DEFAULT_PROFILE,
                 sim_rate_hz: Optional[float] = None, sim_loss: float = 0.0,
                 data_dir: Path = DATA_DIR, pt_role: str = "ox_tank",
                 gs_url: Optional[str] = None, gs_token: Optional[str] = None,
                 gs_upload_token: Optional[str] = None,
                 gs_setup: Optional[gs_pairing.GsSetup] = None, parent=None):
        super().__init__(parent)
        self._com_port = com_port
        self._baudrate = int(baudrate)
        self.radio = Radio(com_port, baudrate, sim_rate_hz=sim_rate_hz, sim_loss=sim_loss)
        self._radio_check_enabled = bool(radio_check) and not self.radio.simulate
        self._profile_path = Path(profile_path)
        self._calibration_path = Path(calibration_path)
        self._cal = Calibration.load(self._calibration_path)
        self._data_dir = Path(data_dir)
        attach_gs_log(self._data_dir)
        self._stop = threading.Event()
        self._inbox: "queue.Queue[tuple]" = queue.Queue()
        self.decoder = LinkDecoder()
        self._rows = RowBuilder()
        self._state = 0
        self._outputs = 0
        # What the HTFP's PT measures: ox_tank, chamber, or off (nothing plugged
        # in; the board's PT stream is turned off).
        self._pt_role = pt_role if pt_role in PT_ROLES else "ox_tank"
        self._tank_pt_sent_at = 0.0
        # Ground station (gs_link.py): launch clock, network time, live
        # ingest and the launch-file upload. Data ingress only: the GS never
        # sequences or controls the HTFP. gs_setup (gs_pairing.py) holds the
        # command line and the stored pairing; reload_gs() applies changes.
        if gs_setup is None:
            gs_setup = gs_pairing.GsSetup(url_arg=gs_url, upload_token_arg=gs_upload_token, view_token=gs_token)
        self.gs_setup = gs_setup
        self._gs_t0_net_ms: Optional[float] = None
        self._gs_kind = "idle"
        self._gs_launched = False
        self._gs_session = None
        self._report = control.ControlReport()   # the HTFP in place of the DAQ
        # A simulated board never changes a station's calibration.
        self.sync_calibration = not self.radio.simulate
        self._cal_refused: Optional[tuple] = None    # (channels, message) the station refused
        self._last_block_mono: Optional[float] = None
        self._block_gap_s = 0.0
        self._next_gap_log = 0.0
        self._gs: Optional[gs_link.GsClient] = None
        self._gs_cfg: Optional[gs_link.GsConfig] = None
        self._last_upload: Optional[dict] = None
        # The 1000 kg load with the KG50 unloading (the GS definition).
        self._thrust = ThrustLoad()
        # Per-channel fault detection (sensor_fault.py): a faulted channel's
        # calibrated values are not recorded or sent, the UI shows "No sensor".
        self._health = sensor_fault.SensorHealth()
        self._thrust_step = sensor_fault.ThrustStep()
        # (first board_us, Calibration) of each calibration applied: the launch
        # file names the one valid for each row, its pre-roll included.
        self._cal_periods: list[tuple[int, Calibration]] = []
        self._ch1_bad = False      # the newest ch1 conversion was railed / in error
        self._ch0_bad = False      # the newest ch0 conversion was railed / in error
        self._last_sample_ms: Optional[float] = None
        self._firmware = ""
        self._connected_at = time.monotonic()
        self._last_silence_check = 0.0
        self._last_silent_reopen = 0.0
        self._silent_reported = False
        self._worker_errors = 0
        self._time_check = time_check.TimeCheck()
        self._last_worker_error_status = 0.0
        # commands
        self._seq = 0
        self._pending: dict[int, tuple[str, bool, float]] = {}
        self._ack_guard_until = 0.0
        # recording
        self._spooler = CsvSpooler(self._data_dir / "save_spool_v2.db")
        self._logging_enabled = False
        self._logging_paused = False
        self._csv_path: Optional[Path] = None
        self._recent: deque[list] = deque(maxlen=20000)  # [mono, line, written]
        self._event_log_file = None
        self._event_log_lock = threading.Lock()
        self._ui_state: dict = {}
        self.launch = LaunchRecorder(self._data_dir / "LAUNCH", on_event=self._on_launch_event)
        self._last_radio_check: dict = {"result": "skipped" if self.radio.simulate else "pending",
                                        "label": "sim" if self.radio.simulate else "pending", "summary": ""}
        # The station's HTFP calibration (it owns it when it has one): the last
        # one fetched from this station, kept across restarts so the HTFP
        # follows it before the station answers again.
        cfg = gs_setup.config()
        self._station_cal: Optional[dict] = self._load_station_cal(cfg.url if cfg else None)
        if self._station_cal is not None:
            self._cal = Calibration.load(self._calibration_path, self._station_cal)
        self._gs = self._make_gs(cfg)

    # ------------------------------------------------------------------
    # Thread-safe API (called from the GUI thread)
    # ------------------------------------------------------------------
    def stop(self) -> None:
        self._stop.set()

    def send_command(self, command: str, on: bool) -> None:
        cmd = str(command).upper()[:1]
        if cmd in P.OUTPUT_BITS:
            self._ack_guard_until = time.monotonic() + self.ACK_GUARD_SECONDS + self.ACK_WAIT_TIMEOUT_SECONDS
            self._inbox.put(("command", cmd, bool(on)))

    def send_config(self, ad_fs: int) -> None:
        self._inbox.put(("config", int(ad_fs)))

    def set_pt_role(self, role: str) -> None:
        """What the HTFP's PT measures: ox_tank (a GS tank PT candidate),
        chamber (the GS chamber PT) or off (none plugged in, e.g. the HTFP only
        logs the load cells): the board's PT stream is off. Saved."""
        if role not in PT_ROLES:
            raise ValueError(role)
        self._inbox.put(("pt_role", role))
        save_setting("pt_role", role)

    @property
    def pt_role(self) -> str:
        return self._pt_role

    def reload_gs(self) -> None:
        """Re-read the GS setup (after pairing, Forget or the certificate
        choice) and reconnect with it."""
        self._inbox.put(("gs_config", self.gs_setup.config()))

    @property
    def gs_config(self) -> Optional[gs_link.GsConfig]:
        return self._gs_cfg

    @property
    def _tank_pt(self) -> bool:
        """The board streams its PT (any role but off)."""
        return self._pt_role != "off"

    @QtCore.pyqtSlot(str)
    def start_logging(self, filename: str) -> None:
        self._inbox.put(("start_logging", filename))

    @QtCore.pyqtSlot()
    def stop_logging(self) -> None:
        self._inbox.put(("stop_logging",))

    @QtCore.pyqtSlot(bool)
    def set_logging_paused(self, paused: bool) -> None:
        self._inbox.put(("pause_logging", bool(paused)))

    @QtCore.pyqtSlot(str)
    def save_last_10s(self, filename: str) -> None:
        self._inbox.put(("save_last_10s", filename))

    @QtCore.pyqtSlot()
    def reload_calibration(self) -> None:
        self._inbox.put(("reload_calibration",))

    @QtCore.pyqtSlot(str)
    def set_calibration_path(self, path: str) -> None:
        self._inbox.put(("calibration_path", path))

    @QtCore.pyqtSlot(str)
    def update_ui_state(self, ui_state_json: str) -> None:
        self._inbox.put(("ui_state", ui_state_json))

    # ------------------------------------------------------------------
    # Worker thread
    # ------------------------------------------------------------------
    def _handle_inbox(self) -> None:
        while True:
            try:
                msg = self._inbox.get_nowait()
            except queue.Empty:
                return
            kind = msg[0]
            try:
                if kind == "command":
                    self._send_command(msg[1], msg[2])
                elif kind == "config":
                    self._send_config(msg[1])
                elif kind == "gs_calibration":
                    # Only from the current station (not one replaced since).
                    if self._gs_cfg is not None and msg[2] == self._gs_cfg.url:
                        self._on_station_calibration(msg[1])
                elif kind == "gs_calibration_sent":
                    if self._gs_cfg is not None and msg[2] == self._gs_cfg.url:
                        self._on_calibration_sent(msg[1])
                elif kind == "resolve_calibration":
                    self._resolve_calibration(msg[1], msg[2])
                elif kind == "gs_clock":
                    self._on_gs_clock(msg[1], msg[2])
                elif kind == "gs_status":
                    self._emit_gs_status()
                elif kind == "gs_config":
                    self._apply_gs(msg[1])
                elif kind == "gs_upload":
                    d = msg[1]
                    self._last_upload = d
                    text = f"GS upload {d.get('file')}: {d.get('status')}" + (
                        f" ({d.get('message')})" if d.get("message") else "")
                    self._log_event("info", "gs_upload", text, extra={k: d.get(k) for k in
                                    ("file", "status", "http", "upload_id", "capture")})
                    self.status.emit(text)
                elif kind == "pt_role":
                    self._pt_role = msg[1]
                    if msg[1] == "off":
                        self._health.reset_pt()
                    if self._gs is not None:
                        self._gs.pressure_role = msg[1]
                    self._tank_pt_sent_at = 0.0
                    self._log_event("info", "pt_role", msg[1])
                    self.status.emit(f"HTFP PT: {ui_settings.PT_ROLE_LABELS[msg[1]]}")
                elif kind == "start_logging":
                    self._start_logging(msg[1])
                elif kind == "stop_logging":
                    self._stop_logging()
                elif kind == "pause_logging":
                    self._logging_paused = msg[1]
                    self._log_event("info", "saving_paused" if msg[1] else "saving_resumed", "")
                    if self._logging_enabled:
                        self.status.emit("Saving: PAUSED" if msg[1] else "Saving: RUNNING")
                elif kind == "save_last_10s":
                    self._save_last_10s(Path(msg[1]))
                elif kind == "reload_calibration":
                    self._reload_calibration()
                elif kind == "calibration_path":
                    self._calibration_path = Path(msg[1]).expanduser()
                    self._reload_calibration()
                elif kind == "ui_state":
                    try:
                        self._ui_state = json.loads(msg[1])
                    except Exception:
                        self._ui_state = {"raw": str(msg[1])}
                    self._log_event("info", "ui_state", "")
            except ConnectionError as e:
                self.status.emit(f"Link error: {e}")
            except Exception as e:  # never let a UI request kill the link
                self.status.emit(f"Worker error ({kind}): {e}")
                self._log_event("error", "worker_error", f"{kind}: {e}")

    # -- the station's HTFP calibration ------------------------------------
    def _station_cal_path(self) -> Path:
        return self._data_dir / "station_calibration.json"

    def _load_station_cal(self, url: Optional[str]) -> Optional[dict]:
        """The cached station calibration, if it came from this station."""
        if not url:
            return None
        try:
            d = json.loads(self._station_cal_path().read_text())
        except (OSError, ValueError):
            return None
        cal = d.get("calibration") if isinstance(d, dict) and d.get("url") == url else None
        return cal if isinstance(cal, dict) else None

    def _on_station_calibration(self, cal: Optional[dict], persist: bool = True) -> None:
        """A new calibration from the current station (GS client), applied at
        once and cached (persist); or, on a change of station, that
        station's cached one or None (persist False: the cache is kept)."""
        if cal == self._station_cal:
            self._sync_calibration()
            return
        changes = calibration.station_changes(self._station_cal, cal)
        old_rev = (self._station_cal or {}).get("revision")
        self._station_cal = cal
        # A re-zero or new fit takes effect from the next block (the worker
        # swaps the evaluators between blocks): logged with what changed.
        gs_link.log.info("station calibration r%s -> r%s: %s", old_rev, (cal or {}).get("revision"),
                         "; ".join(changes) or "no HTFP channel changed")
        path = self._station_cal_path()
        try:
            if not persist:
                pass
            elif cal is None:
                path.unlink(missing_ok=True)
            else:
                path.parent.mkdir(parents=True, exist_ok=True)
                tmp = path.with_suffix(".tmp")
                tmp.write_text(json.dumps({"url": self._gs_cfg.url if self._gs_cfg else None,
                                           "calibration": cal}, indent=1))
                os.replace(tmp, path)
        except OSError as e:
            self._log_event("warning", "station_calibration_cache", str(e))
        self._reload_calibration()
        used = Calibration(None, cal)
        names = {"ch1": "1000 kg", "ch0": "50 kg", "iadc": "PT"}
        which = [names[k] for k, v in used.sources.items() if v == "station"]
        text = (f"Station calibration r{used.station_revision}: {', '.join(which)}" if which
                else "Station calibration: none for the HTFP (local calibration)")
        self.status.emit(text)
        self._log_event("info", "station_calibration", text,
                        extra={"revision": (cal or {}).get("revision"), "channels": which, "changes": changes})

    def _on_calibration_sent(self, d: dict) -> None:
        names = " and ".join({"htfp_kg1000": "1000 kg", "htfp_kg50": "50 kg"}.get(c, c) for c in sorted(d["channels"]))
        if d["ok"]:
            text = f"Calibration {names}: sent to the station (revision {d['revision']})"
        else:
            text = f"Calibration {names}: the station refused it: {d['message']}"
            if d["final"]:
                self._cal_refused = (d["channels"], d["message"])
        self._log_event("info" if d["ok"] else "warning", "calibration_sent", text)
        self._reload_calibration()
        self.status.emit(text)

    def resolve_calibration(self, key: str, use: str) -> None:
        """The operator's choice for a channel: "htfp" sends this app's
        calibration to the station, "station" takes the station's."""
        self._inbox.put(("resolve_calibration", key, use))

    def _resolve_calibration(self, key: str, use: str) -> None:
        self._cal_refused = None
        calibration.mark_sync(self._calibration_path, key,
                              calibration.sync_entry(self._station_cal, key) if use == "htfp" else None)
        self._log_event("info", "calibration_choice", f"{key}: {use}")
        self._reload_calibration()

    def _station_cal_fresh(self) -> bool:
        """The station's calibration was read over this connection (not the copy
        kept from last time)."""
        rev = getattr(self._gs, "calibration_revision", None)
        return rev is not None and (self._station_cal or {}).get("revision") == rev

    def _sync_calibration(self) -> None:
        """Send what was saved here and the station does not have yet; forget the
        mark once the station's own copy is the same."""
        gs = self._gs
        if gs is None or not self.sync_calibration or not self._station_cal_fresh():
            return
        marks = calibration.pending_sync(self._cal.cfg)
        done = [k for k, v in self._cal.sync.items() if v == calibration.CONFIRMED]
        for k in done:
            calibration.mark_sync(self._calibration_path, k, None, marks[k].get("saved_at_ms"))
            (self._cal.cfg.get(calibration.SYNC_KEY) or {}).pop(k, None)
            self._cal.sync.pop(k)
            text = f"{'1000 kg' if k == 'ch1' else '50 kg'} calibration: the station has it (revision {gs.calibration_revision})"
            self._log_event("info", "calibration_synced", text)
            self.status.emit(text)
        channels = {calibration.STATION_CHANNELS[k]:
                    calibration.upload_channel(calibration.get_channel(self._cal.cfg, k))
                    for k, v in self._cal.sync.items() if v == calibration.SEND}
        if self._cal_refused is not None and self._cal_refused[0] != channels:
            self._cal_refused = None
        gs.queue_calibration(None if self._cal_refused else channels, gs.calibration_revision)

    def _reload_calibration(self) -> None:
        self._cal = Calibration.load(self._calibration_path, self._station_cal)
        self._sync_calibration()
        ok = self._cal.loaded
        self.calibration_status.emit(ok, str(self._calibration_path))
        needs_zero = sensor_fault.pt_needs_zero(self._cal.iadc)
        self.calibration_channels.emit({"ch1": self._cal.ch1.valid, "ch0": self._cal.ch0.valid,
                                        "iadc": self._cal.iadc.valid, "pt_needs_zero": needs_zero,
                                        "sources": dict(self._cal.sources),
                                        "station_revision": self._cal.station_revision,
                                        "station": self._station_cal, "sync": dict(self._cal.sync),
                                        "refused": self._cal_refused[1] if self._cal_refused else None,
                                        # Calibrated here before, unknown to the station.
                                        "offer": [k for k in calibration.SYNCED if self.sync_calibration
                                                  and self._station_cal_fresh() and k not in self._cal.sync
                                                  and calibration.station_channel(self._station_cal, k) is None
                                                  and getattr(self._cal, k).valid]})
        if needs_zero:
            self.status.emit("PT calibration needs a zero at ambient (0 psi maps to 0 V)")
            self._log_event("warning", "pt_needs_zero", "PT calibration was never zeroed at ambient")
        self.status.emit("Calibration: loaded" if ok else "Calibration: not loaded (uncalibrated values hidden)")
        if self._cal.cfg is not None:
            self._log_event("info", "calibration_loaded", str(self._calibration_path),
                            extra={"revision": self._cal.cfg.get("revision")})

    def _send_command(self, cmd: str, on: bool) -> None:
        self._seq = self._seq % 255 + 1
        seq = self._seq
        self._pending[seq] = (cmd, on, time.monotonic() + self.ACK_WAIT_TIMEOUT_SECONDS)
        self.radio.write(P.encode_command(seq, cmd, on))
        self._log_event("info", "command_sent", f"{cmd} {'ON' if on else 'OFF'}", extra={"seq": seq})

    def _send_config(self, ad_fs: int) -> None:
        if self._state != 0:
            self.status.emit("CONFIG refused: board is not Idle")
            return
        self.radio.write(P.encode_config(ad_fs))
        self._log_event("info", "config_sent", f"AD7193 FS {ad_fs}")
        self.status.emit(f"CONFIG sent: AD7193 FS {ad_fs}")

    def _reconcile_tank_pt(self, st) -> None:
        """Keep the board's tank PT stream as the operator set it (also after a
        board restart). CONFIG with FS 0 changes only the flag (no AD7193
        restart); the board accepts it only while Idle."""
        if st.pressure_off == (not self._tank_pt) or st.state != 0:
            return
        now = time.monotonic()
        if now - self._tank_pt_sent_at < 1.0:
            return
        self._tank_pt_sent_at = now
        self.radio.write(P.encode_config(0, pressure_off=not self._tank_pt))

    def _expire_acks(self, now: float) -> None:
        for seq, (cmd, on, deadline) in list(self._pending.items()):
            if now > deadline:
                del self._pending[seq]
                self.ack.emit({"seq": seq, "cmd": cmd, "requested_on": on, "timeout": True})
                self._log_event("warning", "ack_timeout", f"{cmd} {'ON' if on else 'OFF'}", extra={"seq": seq})

    def _handle_ack(self, a: P.Ack) -> None:
        info = {"seq": a.seq, "cmd": a.cmd, "pin_on": a.pin_on, "result": a.result, "state": a.state,
                "solicited": a.seq != 0, "timeout": False, "late": False, "requested_on": None}
        if a.seq != 0:
            req = self._pending.pop(a.seq, None)
            if req is None:
                info["late"] = True
            else:
                info["requested_on"] = req[1]
        bit = P.OUTPUT_BITS.get(a.cmd)
        if bit:
            self._outputs = (self._outputs | bit) if a.pin_on else (self._outputs & ~bit)
        self._state = a.state
        self.ack.emit(info)
        self._log_event("info", "ack", f"{a.cmd} pin={'ON' if a.pin_on else 'OFF'} result={a.result}",
                        extra={"seq": a.seq, "state": a.state})
        if a.cmd == "I" and a.result == 0 and a.pin_on and info["requested_on"]:
            self.launch.trigger("igniter ON acknowledged")
        self.launch.on_state(a.state)

    def _run_radio_check(self) -> None:
        try:
            profile = rfd_modem.RadioProfile.load(self._profile_path)
        except Exception as e:
            self._last_radio_check = {"result": "no_profile", "label": "no profile", "summary": str(e)}
            self.radio_check.emit(self._last_radio_check)
            return
        self.radio_check.emit({"result": "running", "label": "checking…", "summary": ""})
        self.status.emit("Checking the local radio (SiK profile)…")
        res = rfd_modem.check_modem(self.radio.ser, profile)
        if res.ok and res.final_baud:
            self.radio.set_baudrate(res.final_baud)
        elif res.result == rfd_modem.NO_MODEM:
            self.radio.set_baudrate(self._baudrate)  # a direct cable to the board: keep --baud
        self._last_radio_check = {"result": res.result, "label": res.label, "summary": res.summary(),
                                  "log": res.log[-20:]}
        self.radio_check.emit(self._last_radio_check)
        self._log_event("info" if res.ok else "warning", "radio_check", res.summary())
        try:
            self.radio.ser.reset_input_buffer()
        except Exception:
            pass

    def _connect(self) -> bool:
        if not self.radio.open():
            return False
        if self._radio_check_enabled and self.radio.ser is not None:
            self._run_radio_check()
        elif not self.radio.simulate:
            self._last_radio_check = {"result": "skipped", "label": "skipped", "summary": "--no-radio-check"}
            self.radio_check.emit(self._last_radio_check)
        else:
            self.radio_check.emit(self._last_radio_check)
        self.decoder.reset_sequence()
        return True

    def run(self) -> None:
        self._spooler.start()
        self._reload_calibration()
        if self._gs is not None:
            self._gs.pressure_role = self._pt_role
            self._gs.start()
        connected = False
        last_status_msg = ""
        last_sync = 0.0
        last_emit = time.monotonic()
        last_stats = time.monotonic()
        prev = (0, 0, 0, time.monotonic())  # bytes, blocks, conversions, t
        batch = _new_batch()
        try:
            while not self._stop.is_set():
                if not self.radio.is_connected():
                    if connected:
                        connected = False
                        self.link_state.emit(False)
                        self._log_event("warning", "link_status", "Disconnected")
                    if self._connect():
                        connected = True
                        self._connected_at = time.monotonic()
                        self._report.firmware(None)
                        self.link_state.emit(True)
                        msg = "Simulated board" if self.radio.simulate else f"Connected {self._com_port}"
                        self.status.emit(msg)
                        self._log_event("info", "link_status", msg)
                        last_status_msg = ""
                    else:
                        msg = f"Disconnected (retrying…) {self.radio.last_error}".strip()
                        if msg != last_status_msg:
                            self.status.emit(msg)
                            last_status_msg = msg
                        self._handle_inbox_offline()
                        self._stop.wait(0.5)
                        continue

                try:
                    self._handle_inbox()
                    now = time.monotonic()
                    if self._link_silence_check(now):
                        continue
                    try:
                        if now - last_sync >= self.TIME_SYNC_PERIOD_S:
                            # One-way sync on the GS network clock when connected.
                            self.radio.write(P.encode_time_sync(self._now_us()))
                            last_sync = now
                        data = self.radio.read()
                    except ConnectionError as e:
                        self.status.emit(f"Serial error: {e}")
                        continue
                    if data:
                        host_utc_us = self._now_us()
                        for ev in self.decoder.feed(data, host_utc_us, time.monotonic()):
                            if ev.kind == "block":
                                self._handle_samples(ev.samples, batch, ev.value)
                            elif ev.kind == "status":
                                st = ev.value
                                self._local_t0(st)
                                self._state, self._outputs = st.state, st.outputs
                                self._report.board_sync(self.decoder.time.age_ms)
                                self._rows.mcu_temp_c, self._rows.adc_temp_c = st.mcu_temp_c, st.adc_temp_c
                                self.launch.on_state(st.state)
                                self._reconcile_tank_pt(st)
                                self.board_status.emit(st)
                            elif ev.kind == "ack":
                                self._handle_ack(ev.value)
                            elif ev.kind == "hello":
                                h = ev.value
                                self._firmware = f"htfp-{h.fw_major}.{h.fw_minor}"
                                self._report.firmware(f"{h.fw_major}.{h.fw_minor}")
                                self._health.per_channel_errors = (h.fw_major, h.fw_minor) >= (2, 1)
                                self.hello.emit(h)
                                self._log_event("info", "hello", f"fw {ev.value.fw_major}.{ev.value.fw_minor}",
                                                extra={"radio_result": ev.value.radio_result, "baud": ev.value.baud,
                                                       "profile": ev.value.profile})
                    now = time.monotonic()
                    self._expire_acks(now)
                    self.launch.tick()
                    if now - last_emit >= self.SAMPLE_EMIT_PERIOD_S:
                        if batch["t"]:
                            self.samples.emit(batch)
                            batch = _new_batch()
                        last_emit = now
                    if now - last_stats >= self.STATS_EMIT_PERIOD_S:
                        c = self.decoder.counters
                        dt = now - prev[3]
                        stats = {
                            "bytes_per_s": (c.bytes - prev[0]) / dt, "blocks_per_s": (c.blocks - prev[1]) / dt,
                            "conv_per_s": (c.conversions - prev[2]) / dt, "loss_pct": c.loss_pct,
                            "blocks_lost": c.blocks_lost, "dropped_flags": c.dropped_flags, "blocks": c.blocks,
                            "rejected": self.decoder.rejected, "decode_errors": c.decode_errors,
                            "frame_age_s": None if c.last_frame_mono is None else now - c.last_frame_mono,
                            "sync": {"synced": self.decoder.time.synced, "offset_us": self.decoder.time.offset_us,
                                     "age_ms": self.decoder.time.age_ms},
                            "ack_pending": bool(self._pending),
                        "time_check": self._time_check.snapshot() if self._gs is not None else None,
                        }
                        prev = (c.bytes, c.blocks, c.conversions, now)
                        self.link_stats.emit(stats)
                        self.recording.emit(self._recording_snapshot())
                        last_stats = now
                except ConnectionError as e:
                    # A write outside the read path (a command, a config) found the port
                    # gone: close it so the loop above reconnects.
                    self.status.emit(f"Serial error: {e}")
                    self.radio.close()
                except Exception as e:  # never let one bad cycle stop the stream
                    self._worker_error(e)
                    self._stop.wait(0.05)

        finally:
            if self._gs is not None:
                self._gs.stop()
            try:
                self._stop_logging(quiet=True)
            except Exception:
                pass
            self.launch.close()
            try:
                self._spooler.stop()
                self._spooler.cleanup_storage()
            except Exception:
                pass
            self.radio.close()
            self.link_state.emit(False)
            self._log_event("info", "worker_shutdown", "Radio worker shutting down")
            self._close_event_log()

    def _worker_error(self, e: BaseException) -> None:
        """An unexpected error in one loop cycle: logged with its traceback
        (worker_errors.log in the data folder, the event log, the status line)
        and the loop carries on. Before, it ended the worker thread: the window
        kept running with no data until the UI was restarted."""
        import traceback
        tb = traceback.format_exc()
        self._worker_errors += 1
        try:
            self._data_dir.mkdir(parents=True, exist_ok=True)
            with open(self._data_dir / "worker_errors.log", "a", encoding="utf-8") as f:
                f.write(f"--- {datetime.now().isoformat(timespec='seconds')} ---\n{tb}\n")
        except Exception:
            pass
        self._log_event("error", "worker_error", f"{type(e).__name__}: {e}", extra={"traceback": tb[-2000:]})
        now = time.monotonic()
        if now - self._last_worker_error_status >= 2.0:
            self._last_worker_error_status = now
            self.status.emit(f"Recovered from an internal error ({type(e).__name__}: {e}); "
                             f"see {self._data_dir / 'worker_errors.log'}")

    def _link_silence_check(self, now: float) -> bool:
        """True when the port was closed for the reconnect loop to reopen."""
        if self.radio.simulate:
            return False
        last = self.decoder.counters.last_frame_mono
        since = now - max(last if last is not None else 0.0, self._connected_at)
        if since < self.SILENT_CHECK_S:
            if self._silent_reported:
                self._silent_reported = False
                self.status.emit(f"Data from the HTFP again ({self._com_port})")
            return False
        if now - self._last_silence_check < 1.0:
            return False
        self._last_silence_check = now
        replaced = self.radio.port_replaced()
        stale = since >= self.SILENT_REOPEN_S and now - self._last_silent_reopen >= self.SILENT_REOPEN_EVERY_S
        if replaced or stale:
            self._last_silent_reopen = now
            why = "the radio's port went away or was replaced" if replaced else f"no data for {since:.0f} s"
            self.status.emit(f"Reopening {self._com_port}: {why}")
            self._log_event("warning", "link_status", f"reopen: {why}")
            self.radio.close()
            return True
        self._silent_reported = True
        self.status.emit(f"No data from the HTFP for {since:.0f} s (radio link or board power?)")
        return False

    def _handle_inbox_offline(self) -> None:
        """While the port is down, still serve recording/calibration requests."""
        pending = []
        while True:
            try:
                msg = self._inbox.get_nowait()
            except queue.Empty:
                break
            if msg[0] in ("command", "config"):
                self.status.emit(f"{msg[0].capitalize()} not sent: link is down")
                if msg[0] == "command":
                    self.ack.emit({"seq": 0, "cmd": msg[1], "requested_on": msg[2], "timeout": True,
                                   "not_sent": True})
                continue
            pending.append(msg)
        for m in pending:
            self._inbox.put(m)
        self._handle_inbox()

    def _handle_samples(self, samples, batch: dict, block: Optional[P.DataBlock] = None) -> None:
        cal = self._cal
        if samples:
            self._note_calibration(cal, samples[0].board_us, samples[-1].board_us)
        rows = self._rows
        state, outputs = self._state, self._outputs
        lines_for_launch = []
        lines_for_log = []
        now = time.monotonic()
        logging = self._logging_enabled and not self._logging_paused
        # Rows count as GS network time while the board's time agrees with the
        # station's (time_check.py): checked per block, no fixed wait.
        if self._gs is not None and samples:
            newest = max((s for s in samples if s.synced), key=lambda s: s.utc_us, default=None)
            net_now = self._gs.clock.now_ms()
            late = None if newest is None or net_now is None else net_now - newest.utc_us / 1000.0
            tc = self._time_check
            before = tc.state
            tc.max_late_ms = self._gs.max_late_ms
            tc.update(self._gs.clock.valid, newest is not None, late,
                      self._gs.clock.offset_ms, self._gs.clock.host_ms())
            self._gs.time_ok = tc.ok
            if tc.state != before:
                # Every change, with the lateness that caused it (gs_link.log).
                snap = tc.snapshot()
                gs_link.log.warning(
                    "time check %s -> %s: block late %s ms (median %s, max %s of the last %d), "
                    "board synced %s, clock offset %s ms, clock steady %s",
                    before, tc.state, None if late is None else round(late), _r(snap["late_ms_median"]),
                    _r(snap["late_ms_max"]), time_check.HISTORY, newest is not None,
                    _r(self._gs.clock.offset_ms), snap["clock_steady"])
                self._log_event("warning" if tc.state != time_check.GOOD else "info", "time_check",
                                f"{before} -> {tc.state}", extra={"late_ms": late, **snap})
        network = self._gs is not None and self._time_check.ok
        health = self._health
        # The station's countdown and burn: a rough chamber pressure is real
        # there, although the board itself is still Idle.
        burn = sensor_fault.in_burn_window(
            self._gs_t0_net_ms, self._gs.clock.now_ms() if self._gs is not None else None,
            max((s.utc_us / 1000.0 for s in samples if s.synced), default=None))
        for s in samples:
            if s.channel == 1 and abs(s.volts) < calibration.AD_RAIL_V and cal.ch1.valid and not health.faulted("ch1"):
                self._thrust_step.feed(s.board_us, cal.ch1(s.volts))
        burn = burn or self._thrust_step.burning(samples[-1].board_us if samples else None)
        if block is not None:
            ad_bad, pt_bad, events = health.feed_block(block, samples, state, self._tank_pt, burn)
            for ev in events:
                self._on_sensor_fault(ev)
        else:
            ad_bad, pt_bad = [False] * len(samples), [False] * len(samples)
        ch0_fault, ch1_fault, pt_fault = (health.withheld(c, burn) for c in ("ch0", "ch1", "pt"))
        # A faulted 50 kg cell counts as not fitted: kg50_absent, load = kg1000.
        ch0_absent = not cal.ch0.valid or ch0_fault
        # The GS batch flags (htfp-live-ingest.md): an uncalibrated or faulted
        # 1000 kg cell is kg1000_absent, a faulted PT pressure_absent.
        ch1_absent = not cal.ch1.valid or ch1_fault
        pt_absent = pt_fault and self._tank_pt
        if self._gs is not None:
            self._gs.kg50_absent = ch0_absent
            self._gs.kg1000_absent = ch1_absent
            self._gs.pressure_absent = pt_absent
        if self._last_block_mono is not None:
            self._block_gap_s = max(self._block_gap_s, now - self._last_block_mono)
        self._last_block_mono = now
        if now >= self._next_gap_log:
            if self._block_gap_s:
                gs_link.log.info("radio: longest wait between two blocks %.0f ms in the last minute",
                                 self._block_gap_s * 1000.0)
            self._block_gap_s, self._next_gap_log = 0.0, now + 60.0
        self._report.conversions({"kg1000" if s.channel == 1 else "kg50" for s in samples if s.channel in (0, 1)}
                                 | ({"pt"} if any(s.iadc is not None for s in samples) else set()))
        why = health.snapshot()
        self._report.state(
            calibrated={"kg1000": cal.ch1.valid, "kg50": cal.ch0.valid, "pt": cal.iadc.valid},
            faults={control.CHANNEL_INPUT[c]: (control.FAULT_CODES.get(why[c]["reason"], "fault") if held else None)
                    for c, held in (("ch0", ch0_fault), ("ch1", ch1_fault), ("pt", pt_fault))},
            clock_state=self._time_check.state)
        live: list[gs_link.LiveSample] = []
        thrust = self._thrust
        nan = float("nan")
        for i, s in enumerate(samples):
            t_ms = s.utc_us / 1000.0
            self._last_sample_ms = t_ms
            ch1_v = s.volts if s.channel == 1 else rows.ch1_v
            ch0_v = s.volts if s.channel == 0 else rows.ch0_v
            if s.channel == 1:
                self._ch1_bad = ad_bad[i]
            elif s.channel == 0:
                self._ch0_bad = ad_bad[i]
            # Railed / faulted readings get no calibrated value (raw is kept).
            kg1000 = cal.ch1(ch1_v) if ch1_v is not None and not (ch1_fault or self._ch1_bad) else nan
            if s.channel == 0 and not (ad_bad[i] or ch0_fault):
                thrust.add_kg50(t_ms, cal.ch0(s.volts))
            if not ch0_absent:
                kg50 = thrust.kg50_at(t_ms)
                load = thrust.load(t_ms, kg1000)
            else:
                # No calibrated (or a faulted) 50 kg cell: the 1000 kg cell alone
                # (the GS rule "no KG50 sample, invalid" is for a stale cell).
                kg50, load = nan, kg1000
            psi = cal.iadc(s.iadc) if s.iadc is not None and not (pt_fault or pt_bad[i]) else nan
            source = "network" if network and s.synced else "local"
            line = rows.line(s, load, psi, state, outputs, kg1000, kg50, source)
            # One live sample per ch1 conversion. An absent channel (no
            # calibration, or in fault) sends no field and the batch says so;
            # any other value that is not finite (a single railed reading, a
            # stale 50 kg cell) is left out of the sample, the rest still goes.
            if source == "network" and s.channel == 1:
                live.append(gs_link.LiveSample(
                    int(t_ms), None if ch1_absent else kg1000, None if ch0_absent else kg50,
                    None if ch1_absent else load, psi if self._tank_pt and not pt_absent else None,
                    kg1000_absent=ch1_absent, pressure_absent=pt_absent, kg50_absent=ch0_absent,
                    # Raw volts only from a channel that is not in fault (and
                    # not this one bad reading): the station calibrates any raw
                    # value it gets, whatever the *_absent flags say, so an open
                    # PT input would read ~0 psi there. Uncalibrated is fine.
                    kg1000_v=None if (ch1_fault or self._ch1_bad) else ch1_v,
                    kg50_v=None if (ch0_fault or self._ch0_bad) else ch0_v,
                    pt_v=(None if s.iadc is None or pt_fault or pt_bad[i] or self._pt_role == "off"
                          else pt_volts(s.iadc)),
                    cal_revision=cal.station_revision, mcu_temp_c=rows.mcu_temp_c, adc_temp_c=rows.adc_temp_c,
                    recv_mono=now))
            lines_for_launch.append((s.board_us, line))
            self._recent.append([now, line, logging])
            if logging:
                lines_for_log.append(line)
            batch["t"].append(s.utc_us / 1e6)
            batch["synced"].append(s.synced)
            batch["board_us"].append(s.board_us)
            batch["channel"].append(s.channel)
            batch["volts"].append(s.volts)
            batch["iadc"].append(nan if s.iadc is None else s.iadc)
            batch["ch1_v"].append(nan if ch1_v is None else ch1_v)
            batch["ch0_v"].append(nan if ch0_v is None else ch0_v)
            batch["load_kg"].append(load)
            batch["ch0_kg"].append(kg50)
            batch["psi"].append(psi)
        batch["faults"] = health.snapshot()
        batch["breaks"] = dict(health.breaks)
        self.launch.add_lines(lines_for_launch)
        if live and self._gs is not None:
            self._gs.queue_samples(live)
        if lines_for_log:
            self._spooler.enqueue_lines(lines_for_log)

    def _note_calibration(self, cal: Calibration, first_us: int, last_us: int) -> None:
        p = self._cal_periods
        if p and last_us < p[-1][0]:
            p.clear()                            # the board restarted
        if not p or (p[-1][1].used, p[-1][1].station_revision) != (cal.used, cal.station_revision):
            p.append((first_us, cal))
            keep = first_us - int((LaunchRecorder.CAP_S + LaunchRecorder.PRE_ROLL_S + 60) * 1e6)
            while len(p) > 1 and p[1][0] < keep:
                p.pop(0)

    def _on_sensor_fault(self, ev: "sensor_fault.Transition") -> None:
        """A channel went into fault or recovered, or its signal broke briefly:
        event log and footer."""
        self._log_event("info" if ev.kind == "end" else "warning", f"sensor_fault_{ev.kind}", ev.text,
                        extra={"channel": ev.channel, "reason": ev.reason, "board_us": ev.board_us})
        self.status.emit(ev.text)

    # ------------------------------------------------------------------
    # Session recording
    # ------------------------------------------------------------------
    @staticmethod
    def _next_non_overwriting_csv_path(path: Path) -> Path:
        p = Path(path).expanduser()
        if not p.exists():
            return p
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        candidate = p.with_name(f"{p.stem or 'data'}_{ts}{p.suffix}")
        idx = 2
        while candidate.exists():
            candidate = p.with_name(f"{p.stem or 'data'}_{ts}_{idx}{p.suffix}")
            idx += 1
        return candidate

    def _start_logging(self, filename: str) -> None:
        if self._logging_enabled:
            self.status.emit("Saving already active; start ignored")
            return
        path = self._next_non_overwriting_csv_path(Path(filename))
        self._csv_path = path
        self._open_event_log_for_csv(path)
        self._spooler.start()
        self._spooler.start_session(path)
        self._logging_enabled = True
        self._logging_paused = False
        cal = self._cal.cfg or {}
        self._log_event("info", "saving_start", f"Saving started: {path.resolve()}",
                        extra={"calibration_path": str(self._calibration_path),
                               "calibration_revision": cal.get("revision"),
                               "calibration": {k: cal.get("extra_channels", {}).get(k) for k in ("ch1", "ch0", "iadc")},
                               "sensor_faults": self._health.snapshot()})
        self.status.emit(f"Saving: ON → {path.resolve()}")

    def _stop_logging(self, quiet: bool = False) -> None:
        if not self._logging_enabled:
            return
        self._logging_enabled = False
        self._logging_paused = False
        self._spooler.stop_session()
        self._spooler.flush_now()
        self._log_event("info", "saving_stop", "Saving stopped")
        self._close_event_log()
        if not quiet:
            self.status.emit("Saving: OFF")

    def _save_last_10s(self, path: Path) -> None:
        cutoff = time.monotonic() - self.RECENT_SECONDS
        entries = [e for e in self._recent if e[0] >= cutoff]
        same_file = self._logging_enabled and self._csv_path is not None and Path(path) == self._csv_path
        if same_file:
            fresh = [e for e in entries if not e[2]]
            for e in fresh:
                e[2] = True
            self._spooler.enqueue_lines([e[1] for e in fresh])
            wrote = len(fresh)
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            new_file = not path.exists() or path.stat().st_size == 0
            with open(path, "a", newline="") as f:
                if new_file:
                    f.write(CSV_HEADER_LINE)
                f.write("".join(e[1] for e in entries))
            wrote = len(entries)
        self._log_event("info", "save_last_10s", str(path), extra={"rows": wrote})
        self.status.emit(f"Saved last 10s: wrote {wrote} row(s) → {path.resolve()}")

    def _recording_snapshot(self) -> dict:
        snap = self._spooler.snapshot()
        if not self._logging_enabled:
            state = "Off"
        elif self._logging_paused:
            state = "Paused"
        else:
            state = "Writing"
        last = snap["last_write"]
        return {
            "session": {"state": state, "path": snap["path"] if self._logging_enabled else None,
                        "rows": snap["rows"], "bytes": snap["bytes"],
                        "last_write_age_s": None if last is None else max(0.0, time.time() - last),
                        "errors": snap["errors"], "last_error": snap["last_error"]},
            "launch": self.launch.snapshot(),
        }

    # ------------------------------------------------------------------
    # Event log (JSONL next to the session CSV; launch events also in Data/LAUNCH)
    # ------------------------------------------------------------------
    def _open_event_log_for_csv(self, csv_path: Path) -> None:
        log_path = csv_path.with_name(f"{csv_path.name}.events.log")
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with self._event_log_lock:
            if self._event_log_file is not None:
                try:
                    self._event_log_file.close()
                except Exception:
                    pass
            self._event_log_file = open(log_path, "a", encoding="utf-8")
        self._log_event("info", "log_open", f"Event log opened: {log_path.resolve()}")

    def _close_event_log(self) -> None:
        with self._event_log_lock:
            if self._event_log_file is not None:
                try:
                    self._event_log_file.close()
                except Exception:
                    pass
                self._event_log_file = None

    def _event_record(self, level: str, event: str, message: str, extra: Optional[dict]) -> str:
        rec = {"ts": datetime.now().isoformat(timespec="milliseconds"), "level": level, "event": event,
               "message": message,
               "save_state": {"enabled": self._logging_enabled, "paused": self._logging_paused,
                              "csv_path": str(self._csv_path) if self._csv_path else None},
               "board": {"state": self._state, "outputs": self._outputs},
               "ui_state": self._ui_state}
        if extra:
            rec["extra"] = extra
        return json.dumps(rec, separators=(",", ":"), default=str) + "\n"

    def _log_event(self, level: str, event: str, message: str, extra: Optional[dict] = None) -> None:
        with self._event_log_lock:
            if self._event_log_file is None:
                return
            try:
                self._event_log_file.write(self._event_record(level, event, message, extra))
                self._event_log_file.flush()
            except Exception:
                pass

    # ------------------------------------------------------------------
    # Ground station
    # ------------------------------------------------------------------
    def _now_us(self) -> int:
        """UTC µs on the GS network clock when connected, else the host's."""
        if self._gs is not None:
            net = self._gs.clock.now_ms()
            if net is not None:
                return int(net * 1000)
        return time.time_ns() // 1000

    def _make_gs(self, cfg: Optional[gs_link.GsConfig]) -> Optional[gs_link.GsClient]:
        self._gs_cfg = cfg
        if cfg is None:
            return None
        try:
            gs = gs_link.GsClient(
                cfg.url, upload_token=cfg.upload_token, view_token=cfg.view_token, tls=cfg.tls,
                on_clock=lambda clock, st: self._inbox.put(("gs_clock", clock, st)),
                on_upload=lambda d: self._inbox.put(("gs_upload", d)),
                on_calibration=lambda cal, url=cfg.url: self._inbox.put(("gs_calibration", cal, url)),
                on_calibration_sent=lambda d, url=cfg.url: self._inbox.put(("gs_calibration_sent", d, url)),
                on_status=lambda st: self._inbox.put(("gs_status",)), report=self._report)
        except (ValueError, OSError) as e:
            self.status.emit(f"Ground station not used: {e}")
            self._gs_cfg = None
            return None
        gs.pressure_role = self._pt_role
        if self.radio.simulate:
            # The simulator streams as simulated: SIM- stream_id and, where the
            # station takes it, "simulated": true on every batch.
            gs.simulated = True
            gs.stream_id = gs_link.SIM_STREAM_PREFIX + gs.stream_id
        if cfg.tls.insecure and cfg.url.lower().startswith("https:"):
            self._log_event("warning", "gs_tls_insecure",
                            f"{cfg.url}: the station's TLS certificate is NOT checked (insecure)")
        return gs

    def _apply_gs(self, cfg: Optional[gs_link.GsConfig]) -> None:
        """Replace the GS client (worker thread)."""
        old = self._gs
        if old is not None:
            old.stop()
        if (cfg.url if cfg else None) != (self._gs_cfg.url if self._gs_cfg else None):
            # Another station (or none): its calibration is not this one's.
            self._on_station_calibration(self._load_station_cal(cfg.url if cfg else None), persist=False)
        self._gs_t0_net_ms = None
        self._gs_kind = "idle"
        self._gs = self._make_gs(cfg)
        if self._gs is not None:
            self._gs.start()
        self._log_event("info", "gs_config", "ground station link "
                        + (f"{cfg.url} ({cfg.tls.describe()}, "
                           f"{'upload token' if cfg.upload_token else 'no upload token'})" if cfg else "off"))
        self._emit_gs_status()

    def _on_gs_clock(self, clock: "gs_link.GsClock", st: Optional[dict] = None) -> None:
        self._gs_kind = clock.kind
        if clock.t0_net_ms is not None:
            self._gs_t0_net_ms = clock.t0_net_ms
            self._thrust.set_t0(clock.t0_net_ms)
        # The recording follows the window the DAQ was given (launch_log); a
        # station without it: the launch clock.
        follows_log = st is not None and "launch_log" in st
        win = st["launch_log"] if follows_log else None
        t0 = win["t0_utc_ms"] if win else None if follows_log else clock.t0_net_ms
        session = win["session"] if win else None
        if t0 is not None:
            self._launch_window(t0, session)
        elif follows_log or clock.kind == "idle":
            self._gs_launched = False
            self.launch.gs_clock(None)
        self._emit_gs_status()

    def _launch_window(self, t0_net_ms: float, session) -> None:
        net_now = self._gs.clock.now_ms() if self._gs is not None else None
        host_ms = self._gs.clock.to_host_ms(t0_net_ms) if self._gs is not None else None
        if host_ms is None or net_now is None or net_now > t0_net_ms + self.launch.POST_S * 1000.0:
            return                               # over: the value stays until the station resets it
        self.launch.gs_clock(host_ms / 1000.0)
        if not self._gs_launched or session != self._gs_session:
            self._gs_launched, self._gs_session = True, session
            self._log_event("info", "gs_launch", "The station launched")
            self.gs_launch.emit()

    def _emit_gs_status(self) -> None:
        st = dict(self._gs.status) if self._gs is not None else {"ok": False, "label": "off"}
        net_now = self._gs.clock.now_ms() if self._gs is not None else None
        t0 = self._gs_t0_net_ms if self._gs_kind != "idle" else None
        st.update(kind=self._gs_kind, t_rel_s=None if t0 is None or net_now is None
                  else (net_now - t0) / 1000.0,
                  tank_source=(self._gs.tank_pressure_source if self._gs is not None else None),
                  tls=(self._gs.tls.mode if self._gs is not None else None))
        self.gs_status.emit(st)

    def control_view(self) -> control.ControlView:
        """The station's state for the window. Asked for by the GUI thread, so
        a radio that blocks this worker cannot freeze it."""
        gs = self._gs
        if gs is None:
            return control.ControlView()
        v = gs.control.view()
        if v.clock_failed:
            v = dataclasses.replace(v, clock_offset_ms=gs.clock.offset_ms, round_trip_ms=gs.clock.round_trip_ms)
        return v

    def sync_clock_again(self) -> None:
        gs = self._gs
        if gs is not None:
            gs.sync_clock_again()

    def _local_t0(self, st) -> None:
        """Without a GS T0, the HTFP's own pilot-valve opening is T0 (the GS's
        T+ anchor is the earlier of the countdown end and the pilot opening)."""
        if self._gs_t0_net_ms is not None and self._gs_kind != "idle":
            return
        if st.state == 2 and self._state != 2 and self._last_sample_ms is not None:
            from htfp_protocol import STATE_NAMES  # noqa: F401  (state 2 = pilot open)
            opened_ago_ms = max(0, st.fire_ms - 5000)
            self._thrust.set_t0(self._last_sample_ms - opened_ago_ms)

    def _export_launch_file(self, path: str) -> None:
        try:
            out = gs_sd_export.export(Path(path), cal=self._cal_periods or self._cal,
                                      pressure_role=self._pt_role, firmware=self._firmware,
                                      kg50_absent=True if not self._cal.ch0.valid else None)
        except Exception as e:
            self._log_event("error", "gs_export_failed", f"{Path(path).name}: {e}")
            self.status.emit(f"GS-format export failed: {e}")
            return
        if out is None:
            self.status.emit("GS-format launch file not written: no calibrated rows")
            return
        self._log_event("info", "gs_export", f"{out.name} written", extra={"path": str(out), "from": path})
        if self._gs is not None and self._gs._upload_token:
            self._gs.queue_upload(out)
            self.status.emit(f"{out.name} written; uploading to the ground station")
        else:
            self.status.emit(f"{out.name} written (GS format)")

    def _on_launch_event(self, kind: str, message: str, extra: dict) -> None:
        self._log_event("info", kind, message, extra)
        if kind == "launch_file_close" and extra.get("path"):
            self._export_launch_file(extra["path"])
        try:
            d = self._data_dir / "LAUNCH"
            d.mkdir(parents=True, exist_ok=True)
            with open(d / "launch_events.log", "a", encoding="utf-8") as f:
                f.write(self._event_record("info", kind, message, extra))
        except Exception:
            pass
        self.status.emit(message)


def _new_batch() -> dict:
    return {k: [] for k in ("t", "synced", "board_us", "channel", "volts", "iadc", "ch1_v", "ch0_v",
                            "load_kg", "ch0_kg", "psi")}


def gs_setup_from_args(args, store: gs_pairing.PairingStore) -> gs_pairing.GsSetup:
    """--gs and its tokens (manual), the stored pairing and the TLS choices."""
    return gs_pairing.GsSetup(
        url_arg=args.gs or None,
        upload_token_arg=gs_link.read_token(args.gs_upload_token_file, "HTFP_GS_UPLOAD_TOKEN"),
        view_token=gs_link.read_token(args.gs_token_file),
        ca_file=args.gs_ca_file, insecure_cli=bool(args.gs_insecure_tls), store=store)


def pair_headless(store: gs_pairing.PairingStore, args) -> int:
    """--gs-pair CODE: pair with --gs, store the pairing, print it (never the token)."""
    if not args.gs:
        print("--gs-pair needs --gs http://<station>:3000 (or HTFP_GS_URL)", file=sys.stderr)
        return 2
    if args.gs_insecure_tls:
        print("WARNING: pairing without checking the station's certificate (--gs-insecure-tls)", file=sys.stderr)
    tls = gs_link.TlsOptions(insecure=bool(args.gs_insecure_tls), ca_file=args.gs_ca_file)
    try:
        p = gs_pairing.claim(args.gs, args.gs_pair, device_name=args.gs_device_name or gs_pairing.default_device_name(),
                             device_id=store.device_id(), tls=tls)
    except gs_pairing.PairingError as e:
        print(f"Pairing failed: {e}", file=sys.stderr)
        return 1
    store.save(p)
    print(f"Paired with {p.label()}")
    print(f"  {p.expiry_text()}")
    print(f"  certificate: {'pinned SHA-256 ' + p.tls_cert_sha256 if p.tls_cert_sha256 else 'none reported (http)'}")
    print(f"  stored in {store.path} (mode 0600); start the UI without --gs to use it")
    return 0


def main() -> None:
    profile_default = DEFAULT_PROFILE
    parser = argparse.ArgumentParser(description="HTFP test-fire UI")
    parser.add_argument("--port", "--com-port", dest="port",
                        default=os.environ.get("ANALOG_TEARS_PORT", "/dev/tty.usbserial-BG00HPF3"),
                        help="Serial port of the local RFD900 (or a direct cable); 'dummy'/'test' for the simulator")
    parser.add_argument("port_positional", nargs="?", default=None, help=argparse.SUPPRESS)
    parser.add_argument("--radio-profile", default=str(profile_default), help="SiK radio profile JSON")
    parser.add_argument("--baud", type=int, default=None,
                        help="Serial baud (default: the radio profile's serial_baud, 115200)")
    parser.add_argument("--no-radio-check", action="store_true", help="Do not check/configure the local radio")
    parser.add_argument("--gs", default=os.environ.get("HTFP_GS_URL"),
                        help="Ground station URL (e.g. http://gs.local:3000): its launch clock opens the launch file")
    parser.add_argument("--gs-token-file", default=None,
                        help="File with a GS view_data token (or HTFP_GS_TOKEN): launch clock without an upload token")
    parser.add_argument("--gs-upload-token-file", default=None,
                        help="File with a GS board data upload token, gsu1.… (or HTFP_GS_UPLOAD_TOKEN): "
                             "live ingest, launch clock and the launch-file upload; never logged. "
                             "Manual fallback: pairing stores a token itself")
    parser.add_argument("--gs-pair", metavar="CODE", default=None,
                        help="Pair with the station at --gs using the code shown in the GS app "
                             "(Settings > Ground Station > Pair extra hardware), store it and exit")
    parser.add_argument("--gs-device-name", default=None,
                        help="Name this HTFP shows in the station when pairing (default: the host name)")
    parser.add_argument("--gs-forget", action="store_true", help="Forget the stored pairing and exit")
    parser.add_argument("--gs-insecure-tls", action="store_true",
                        help="Do not check the station's https certificate (insecure; logged as a warning)")
    parser.add_argument("--gs-ca-file", default=None,
                        help="CA certificate (PEM) to verify the station's https certificate with")
    parser.add_argument("--gs-pairing-file", default=str(gs_pairing.STORE_PATH), help=argparse.SUPPRESS)
    parser.add_argument("--pt-role", choices=PT_ROLES, default=None,
                        help="What the HTFP PT measures: ox_tank, chamber (the GS chamber PT) or off "
                             "(overrides the saved choice)")
    parser.add_argument("--no-tank-pt", action="store_true", help="Same as --pt-role off")
    parser.add_argument("--csv", default=str(DATA_DIR / "HTF_Data.csv"), help="Default session CSV filename")
    parser.add_argument("--calibration", default=str(UI_DIR / "loadcell_calibration.json"),
                        help="Calibration JSON")
    parser.add_argument("--sim-rate-hz", type=float, default=0.0, help="Simulator conversions per second")
    parser.add_argument("--sim-loss", type=float, default=0.0, help="Simulator block loss fraction (0..1)")
    args, qt_args = parser.parse_known_args()

    store = gs_pairing.PairingStore(Path(args.gs_pairing_file))
    if args.gs_forget:
        store.forget()
        print("Ground station pairing forgotten.")
        return
    if args.gs_pair:
        sys.exit(pair_headless(store, args))
    com_port = str(args.port_positional or args.port).strip()
    profile_path = Path(args.radio_profile)
    baud = args.baud or int(os.environ.get("ANALOG_TEARS_BAUD") or 0) or default_baud(profile_path)

    from gui import MainWindow
    import theme

    app = QtWidgets.QApplication([sys.argv[0], *qt_args])
    theme.apply(app)

    sigint = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: sigint.set())
    pump = QtCore.QTimer()

    def on_pump() -> None:
        # Once per Ctrl+C: the window may ask first (the station uses this HTFP).
        if sigint.is_set():
            sigint.clear()
            app.quit()
    pump.timeout.connect(on_pump)
    pump.start(100)

    worker = RadioWorker(com_port=com_port, calibration_path=Path(args.calibration), baudrate=baud,
                         radio_check=not args.no_radio_check, profile_path=profile_path,
                         sim_rate_hz=args.sim_rate_hz or None, sim_loss=args.sim_loss,
                         pt_role=pt_role_at_start(args.pt_role, args.no_tank_pt),
                         gs_setup=gs_setup_from_args(args, store))
    win = MainWindow(worker=worker, port_label="SIM" if is_sim_port(com_port) else com_port)
    win.set_filename(args.csv)
    win.set_calibration_filename(str(Path(args.calibration)))
    win.resize(1500, 940)
    win.showMaximized()
    worker.start()
    code = 0
    try:
        code = app.exec()
    finally:
        worker.stop()
        worker.wait(3000)
    sys.exit(code)


if __name__ == "__main__":
    main()
