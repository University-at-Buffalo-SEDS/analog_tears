"""The HTFP in place of the DAQ (station feature control_source, GroundStation26
Test Fire): what every batch reports about this HTFP, and what the station
answers. Qt-free.

The app decides nothing and commands nothing: it reports, the station judges.

ControlReport collects, from the radio worker, when each input last had a new
conversion, its calibration and fault, the board's firmware and the time
check. body() works the batch's `control` object out when the batch is sent,
so it describes now, also for a batch that resends old samples. Ages are on
the monotonic clock: setting the laptop's clock changes none of them, and they
keep growing while the board is gone.

StationControl keeps the station's last `control` object. Without a new one
for STATE_HOLD_S the state is unknown; in_use then stays as it was until a
reply says otherwise, so the closing warnings outlive a lost connection.
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field, replace
from typing import Callable, Optional

APP_VERSION = "2.5.0"
FEATURE = "control_source"
PROTOCOL = 1
INPUTS = ("kg1000", "kg50", "pt")
# sensor_fault.py channel and reason -> the contract's input and fault code.
CHANNEL_INPUT = {"ch1": "kg1000", "ch0": "kg50", "pt": "pt"}
FAULT_CODES = {"railed": "railed", "ad_error": "adc_error", "noisy": "noisy",
               "below_floor": "out_of_range", "above_ceiling": "out_of_range"}

STATE_HOLD_S = 5.0
LINK_LOST_S = 2.0                # no reply for this long while in use: alarm
CLOCK_RELEARN_EVERY_S = 10.0
STAGES = ("idle", "test", "fill", "hold", "fire")


def _age_ms(then: Optional[float], now: float) -> Optional[int]:
    return None if then is None else max(0, int(round((now - then) * 1000.0)))


class ControlReport:
    def __init__(self, mono: Callable[[], float] = time.monotonic) -> None:
        self._mono = mono
        self._lock = threading.Lock()
        self._last: dict[str, Optional[float]] = dict.fromkeys(INPUTS)
        self._calibrated = dict.fromkeys(INPUTS, False)
        self._fault: dict[str, Optional[str]] = dict.fromkeys(INPUTS)
        self._firmware: Optional[str] = None
        self._clock_state = "not_synced"
        self._sync: Optional[tuple[float, float]] = None     # (age ms at the STATUS, when it came)

    # -- from the radio worker ------------------------------------------
    def conversions(self, inputs) -> None:
        """New conversions of these inputs have just been received."""
        now = self._mono()
        with self._lock:
            for k in inputs:
                self._last[k] = now

    def state(self, *, calibrated: dict, faults: dict, clock_state: str) -> None:
        with self._lock:
            self._calibrated.update(calibrated)
            self._fault.update(faults)
            self._clock_state = clock_state

    def board_sync(self, age_ms: Optional[int]) -> None:
        with self._lock:
            self._sync = None if age_ms is None else (float(age_ms), self._mono())

    def firmware(self, version: Optional[str]) -> None:
        """major.minor from the board's HELLO; None when the board (re)connects."""
        with self._lock:
            self._firmware = version

    # -- from the GS client ---------------------------------------------
    def body(self, *, offset_ms: Optional[float], round_trip_ms: Optional[float], echo: tuple,
             newest_received: Optional[float]) -> dict:
        """The batch's `control` object, as of now. echo: (token, when it came)."""
        now = self._mono()
        r = lambda v: None if v is None else int(round(v))  # noqa: E731
        with self._lock:
            sync = None if self._sync is None else self._sync[0] + (now - self._sync[1]) * 1000.0
            return {"protocol": PROTOCOL, "app_version": APP_VERSION, "firmware": self._firmware,
                    "clock": {"state": self._clock_state, "offset_ms": r(offset_ms),
                              "round_trip_ms": r(round_trip_ms), "board_sync_age_ms": r(sync)},
                    "echo": {"token": echo[0], "age_ms": _age_ms(echo[1], now)},
                    "newest_received_age_ms": _age_ms(newest_received, now),
                    "inputs": {k: {"age_ms": _age_ms(self._last[k], now), "calibrated": bool(self._calibrated[k]),
                                   "fault": self._fault[k]} for k in INPUTS}}


@dataclass(frozen=True)
class ControlView:
    """What the window shows; compared to see a change."""
    known: bool = False              # a control object within STATE_HOLD_S
    selected: bool = False
    in_use: bool = False             # held over a lost connection
    stage: str = "idle"
    ready: bool = False
    banner: Optional[str] = None
    conditions: tuple = ()           # (label, ok, reason)
    clock_error_ms: Optional[float] = None
    zero_state: str = "none"
    link_lost: bool = False          # in use, and no reply for LINK_LOST_S
    refusal: Optional[str] = None    # the station's last refusal, until it accepts again
    clock_failed: bool = False
    clock_offset_ms: Optional[float] = None      # these two from this HTFP's own clock
    round_trip_ms: Optional[float] = None

    @property
    def shown(self) -> bool:
        return self.selected or self.in_use

    @property
    def headline(self) -> str:
        if self.link_lost:
            return "Station cannot see this HTFP"
        if not self.known:
            return "Station state unknown"
        return self.banner or ("The station uses this HTFP." if self.in_use else "The station has chosen this HTFP.")

    @property
    def closing_text(self) -> str:
        return ("The station is using this HTFP. "
                + ("The burn is being recorded." if self.stage == "fire" else "Closing the app pauses the fill."))


def _bool(d: dict, k: str) -> bool:
    return d.get(k) is True


@dataclass
class StationControl:
    mono: Callable[[], float] = time.monotonic
    token: Optional[str] = None
    _token_at: Optional[float] = None
    _at: Optional[float] = None
    _reply_at: Optional[float] = None
    _view: ControlView = field(default_factory=ControlView)
    _refusal: Optional[str] = None
    _relearn_at: Optional[float] = None
    _lock: threading.Lock = field(default_factory=threading.Lock)

    def reply(self, reply: dict, status: int) -> bool:
        """One station reply. True: learn the station's time again now (it
        reports this HTFP's clock as the failed condition)."""
        now = self.mono()
        c = reply.get("control")
        with self._lock:
            self._reply_at = now
            if status == 200:
                self._refusal = None
            else:
                text = reply.get("message") or reply.get("code")
                self._refusal = str(text)[:300] if text else f"HTTP {status}"
            if not isinstance(c, dict):
                return False
            token = c.get("token")
            if isinstance(token, str) and token:
                self.token, self._token_at = token, now
            self._at = now
            conds, clock_failed = [], False
            for x in c.get("conditions") if isinstance(c.get("conditions"), list) else ():
                if isinstance(x, dict):
                    ok = _bool(x, "ok")
                    conds.append((str(x.get("label") or ""), ok, None if x.get("reason") is None else str(x["reason"])))
                    clock_failed |= x.get("id") == "clock" and not ok
            stage = c.get("stage")
            zero = c.get("zero") if isinstance(c.get("zero"), dict) else {}
            err = c.get("clock_error_ms")
            self._view = ControlView(
                True, _bool(c, "selected"), _bool(c, "in_use"), stage if stage in STAGES else "hold",
                _bool(c, "ready"), str(c["banner"]) if c.get("banner") else None, tuple(conds),
                float(err) if isinstance(err, (int, float)) and not isinstance(err, bool) else None,
                str(zero.get("state") or "none"), clock_failed=clock_failed)
            due = self._relearn_at is None or now - self._relearn_at >= CLOCK_RELEARN_EVERY_S
            if clock_failed and due:
                self._relearn_at = now
                return True
            return False

    @property
    def echo(self) -> tuple:
        with self._lock:
            return self.token, self._token_at

    @property
    def selected(self) -> bool:
        """The quick timing applies: the station has chosen this HTFP, or had
        when it was last heard."""
        with self._lock:
            return self._view.shown

    def view(self) -> ControlView:
        now = self.mono()
        with self._lock:
            v = self._view
            if self._at is None:
                return v
            known = now - self._at <= STATE_HOLD_S
            lost = v.in_use and (self._reply_at is None or now - self._reply_at > LINK_LOST_S)
            return replace(v, known=known, ready=v.ready and known, link_lost=lost,
                           refusal=self._refusal if v.shown else None)
