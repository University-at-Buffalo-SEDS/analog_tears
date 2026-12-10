"""Sensor fault detection for the HTFP inputs: the two load cells (AD7193 ch0
50 kg, ch1 1000 kg) and the PT (STM32 ADC "iadc"). Qt-free; the radio worker
feeds it every decoded block and the tests drive it directly.

A conversion is *bad* when the reading cannot be a measurement:

* Load cells: the AD7193 input at its full-scale rail (|pin volts| >=
  calibration.AD_RAIL_V, 98 % of +/-25.8 mV; the AD7193 clamps an
  over/under-range result to code 0 or 0xFFFFFF and sets its ERR status bit,
  which the board reports per block as BLOCK_FLAG_AD_ERROR). The ERR flag is
  per block, not per channel: a railed conversion in the block takes it; a
  block with ERR and no railed conversion marks every conversion in it bad
  (the error cannot be attributed).
* PT: the transducer's output outside 0.5-4.5 V with a margin (below
  PT_FLOOR_V: open or shorted; above PT_CEIL_V), or a block far noisier than
  a connected transducer (PT_NOISE_STD_COUNTS, see below).

A channel is *in fault* once its conversions have been bad without a single
good one for QUALIFY_S (and at least MIN_SAMPLES conversions); it recovers
after RECOVER_S (and MIN_SAMPLES) of good conversions without a bad one.
Times are board microseconds of the conversions, so radio bursts and gaps
don't change the verdict. A board restart (time going backwards) restarts the
runs but keeps the current state.

While a channel is in fault the UI shows "No sensor / fault", its calibrated
values are not recorded (raw volts / counts are) and never go to the ground
station. A single bad conversion's calibrated value is dropped too, before
the fault qualifies (a railed reading is not a measurement).

A load cell that read clean and then has a bad conversion counts one *break*
(SensorHealth.breaks), however short: a lead that opens for a moment recovers
before the fault qualifies. The main window keeps showing it until clicked.
"""
from __future__ import annotations

import math
import statistics
from collections import deque
from dataclasses import dataclass
from typing import Optional, Sequence

import htfp_protocol as P
from calibration import AD_RAIL_V

QUALIFY_S = 0.5
RECOVER_S = 1.0
MIN_SAMPLES = 10

# PT input scaling, from the bench (2026-12-04): 1.70 V at the PT reads
# ~1.04 V at the STM32 pin (J4 -> U2 buffer -> PA0), i.e. a 0.5 V PT output
# is ~380 counts: 760 counts per PT volt (12 bit, 3.3 V reference).
PT_COUNTS_PER_V = 760.0
PT_ZERO_COUNTS = 380            # a 0.5-4.5 V PT at 0 psig (only for a non-station PT calibration)
# The PT is the station's PX309-1KG5V, 0..5 V: 0 V is a valid 0 psig, so
# there is no floor (an open input floats near 1.7 V and is caught as noise);
# the ceiling is 5 V full scale plus 200 mV (the ADC tops out near 5.37 V).
PT_FLOOR_V = 0.0
PT_CEIL_V = 5.2
PT_FLOOR_COUNTS = PT_FLOOR_V * PT_COUNTS_PER_V      # 342
PT_CEIL_COUNTS = PT_CEIL_V * PT_COUNTS_PER_V        # 3496
# Noise: standard deviation of one block's counts about their own straight
# line (so a pressure ramp is not noise). A connected PT through the buffer
# reads within a few counts (STM32 ADC ~2-3 counts plus a few mV of PT noise,
# ~4 counts); the floating J4 input on the bench jumped +/-70 counts
# (1284-1419), a deviation of ~20-40 counts. 12 counts (~16 mV at the PT) is
# 3x a noisy connected PT and well under the floating input.
PT_NOISE_STD_COUNTS = 12.0
PT_NOISE_MIN_N = 8
# Only while the board is Idle: in a fire a real chamber PT can be rough
# (combustion), so noise neither raises nor clears a fault then; the range
# checks always apply. When the ground station fires the motor the board stays
# Idle, so the station's T0 opens the same exemption (in_burn_window).
STATE_IDLE = 0
BURN_BEFORE_S = 60.0
BURN_AFTER_S = 20.0
# Without a T0 (no station, or lost before the countdown) the thrust itself
# opens it: the 1000 kg cell up by this much within THRUST_STEP_S. A jack or a
# hanging weight is slower or smaller.
THRUST_STEP_KG = 50.0
THRUST_STEP_S = 0.5

# Calibrated 0 psi this far from the PT's 0.5 V point means the calibration
# was never zeroed at ambient (e.g. b = 0: 0 psi at 0 V).
PT_ZERO_WARN_PSI = 25.0

CHANNELS = ("ch0", "ch1", "pt")
LABELS = {"ch0": "50 kg load cell (ch0)", "ch1": "1000 kg load cell (ch1)", "pt": "PT"}
REASON_TEXT = {
    "railed": "AD7193 input at full scale (cell unplugged, open bridge or wiring)",
    "ad_error": "AD7193 error status (ERR) on every block",
    "below_floor": f"PT output below {PT_FLOOR_V:.2f} V (open or shorted)",
    "above_ceiling": f"PT output above {PT_CEIL_V:.2f} V",
    "noisy": "PT reading far noisier than a connected transducer (floating input?)",
}


def pt_needs_zero(iadc_eval) -> bool:
    """The PT calibration maps 0 V to 0 psi (b = 0, never zeroed), or gives a
    0.5 V reading far from 0 psi: it needs a zero (tare) at ambient."""
    if iadc_eval is None or not getattr(iadc_eval, "valid", False):
        return False
    if getattr(iadc_eval, "station_default", False):
        return False  # the station's PX309 line: 0 V is 0 psig, no zero needed
    at0, at_zero = iadc_eval(0.0), iadc_eval(float(PT_ZERO_COUNTS))
    if not (math.isfinite(at0) and math.isfinite(at_zero)):
        return False
    return abs(at0) < 1e-9 or abs(at_zero) > PT_ZERO_WARN_PSI


class FaultQualifier:
    """Bad/good conversions -> a debounced fault state with hysteresis."""

    def __init__(self, qualify_s: float = QUALIFY_S, recover_s: float = RECOVER_S,
                 min_samples: int = MIN_SAMPLES) -> None:
        self.qualify_us = int(qualify_s * 1e6)
        self.recover_us = int(recover_s * 1e6)
        self.min_samples = int(min_samples)
        self.faulted = False
        self.reason = ""
        self._run_bad: Optional[bool] = None
        self._run_start_us = 0
        self._run_n = 0
        self._last_us: Optional[int] = None
        self._run_reason = ""

    def reset(self) -> None:
        self.__init__(self.qualify_us / 1e6, self.recover_us / 1e6, self.min_samples)

    def update(self, t_us: int, bad: Optional[bool], reason: str = "") -> Optional[str]:
        """One conversion: bad True/False, or None (no verdict: neither run
        moves). Returns "start" or "end" when the state changes."""
        if self._last_us is not None and t_us < self._last_us:
            self._run_bad = None          # board restarted
        self._last_us = t_us
        if bad is None:
            return None
        if bad != self._run_bad:
            self._run_bad, self._run_start_us, self._run_n = bad, t_us, 0
        self._run_n += 1
        if bad:
            self._run_reason = reason or self._run_reason
        span = t_us - self._run_start_us
        if bad and not self.faulted and self._run_n >= self.min_samples and span >= self.qualify_us:
            self.faulted, self.reason = True, self._run_reason
            return "start"
        if bad and self.faulted and reason:
            self.reason = reason
        if not bad and self.faulted and self._run_n >= self.min_samples and span >= self.recover_us:
            self.faulted = False
            return "end"
        return None


def block_ad_verdicts(block: P.DataBlock, volts: Sequence[float],
                      channels: Optional[Sequence[int]] = None) -> list[tuple[bool, str]]:
    """(bad, reason) per conversion of a block, for its AD7193 channel.

    With firmware 2.1+ (`channels` given) the block says which channel had
    the ERR bit, so only that channel's conversions are bad: an unplugged
    1000 kg cell no longer faults a connected 50 kg cell. Older firmware has
    one ERR flag per block: a railed conversion takes it, otherwise every
    conversion in the block is bad."""
    railed = [abs(v) >= AD_RAIL_V for v in volts]
    if channels is not None:
        err = {0: bool(block.flags & P.BLOCK_FLAG_AD_ERROR_CH0), 1: bool(block.flags & P.BLOCK_FLAG_AD_ERROR_CH1)}
        out = []
        for r, ch in zip(railed, channels):
            if r:
                out.append((True, "railed"))
            elif err.get(ch, False):
                out.append((True, "ad_error"))
            else:
                out.append((False, ""))
        return out
    if block.flags & P.BLOCK_FLAG_AD_ERROR and not any(railed):
        return [(True, "ad_error")] * len(volts)
    return [(r, "railed" if r else "") for r in railed]


def block_noise_std(values: Sequence[float]) -> Optional[float]:
    """Standard deviation of values about their least-squares line (index as
    x); None for fewer than PT_NOISE_MIN_N values."""
    n = len(values)
    if n < PT_NOISE_MIN_N:
        return None
    xm = (n - 1) / 2.0
    ym = sum(values) / n
    sxx = sum((i - xm) ** 2 for i in range(n))
    slope = sum((i - xm) * (v - ym) for i, v in enumerate(values)) / sxx
    ss = sum((v - ym - slope * (i - xm)) ** 2 for i, v in enumerate(values))
    return math.sqrt(ss / (n - 2))


def block_pt_verdicts(iadc: Sequence[Optional[int]], idle: bool) -> list[tuple[Optional[bool], str]]:
    """(bad, reason) per PT reading of a block. Out of range is bad; a noisy
    block is bad while Idle and no verdict otherwise (see PT_NOISE_STD_COUNTS)."""
    vals = [v for v in iadc if v is not None]
    std = block_noise_std(vals)
    noisy = std is not None and std > PT_NOISE_STD_COUNTS
    out: list[tuple[Optional[bool], str]] = []
    for v in iadc:
        if v is None:
            out.append((None, ""))
        elif PT_FLOOR_COUNTS > 0 and v < PT_FLOOR_COUNTS:
            out.append((True, "below_floor"))
        elif v > PT_CEIL_COUNTS:
            out.append((True, "above_ceiling"))
        elif noisy:
            out.append((True, "noisy") if idle else (None, ""))
        else:
            out.append((False, ""))
    return out


def in_burn_window(t0_ms: Optional[float], *times_ms: Optional[float]) -> bool:
    """Any of the times (ms, the same clock as T0) lies from BURN_BEFORE_S
    before the station's T0 to BURN_AFTER_S after it. The last known T0 is
    enough: losing the station during the countdown changes nothing."""
    if t0_ms is None:
        return False
    return any(t is not None and -BURN_BEFORE_S * 1e3 <= t - t0_ms <= BURN_AFTER_S * 1e3 for t in times_ms)


class ThrustStep:
    """A burn seen from the 1000 kg cell, in board time."""

    def __init__(self) -> None:
        self._kg: deque[tuple[int, float]] = deque()
        self._seen_us: Optional[int] = None

    def feed(self, t_us: int, kg: float) -> None:
        """One good conversion (never a railed one: an open lead is a step too)."""
        if not math.isfinite(kg):
            return
        if self._kg and t_us < self._kg[-1][0]:
            self._kg.clear()                     # board restarted
            self._seen_us = None
        self._kg.append((t_us, kg))
        while t_us - self._kg[0][0] > THRUST_STEP_S * 1e6:
            self._kg.popleft()
        if len(self._kg) < 2 * MIN_SAMPLES:
            return
        # Medians, so that single readings make no step.
        old = statistics.median(v for _, v in list(self._kg)[:5])
        new = statistics.median(v for _, v in list(self._kg)[-5:])
        if new - old >= THRUST_STEP_KG:
            self._seen_us = t_us

    def burning(self, t_us: Optional[int]) -> bool:
        return (self._seen_us is not None and t_us is not None
                and 0 <= t_us - self._seen_us <= BURN_AFTER_S * 1e6)


@dataclass
class Transition:
    channel: str        # ch0 | ch1 | pt
    kind: str           # start | end | break
    reason: str
    board_us: int

    @property
    def text(self) -> str:
        label = LABELS[self.channel]
        if self.kind == "start":
            return f"{label}: FAULT, no sensor ({REASON_TEXT.get(self.reason, self.reason)})"
        if self.kind == "break":
            return f"{label}: signal broke off ({REASON_TEXT.get(self.reason, self.reason)}); check the lead"
        return f"{label}: fault cleared"


class SensorHealth:
    """The three qualifiers. feed_block() returns, per conversion, whether its
    own reading is bad (ch0/ch1: the conversion's channel; pt: its PT
    reading), plus the state changes."""

    def __init__(self) -> None:
        self.q = {c: FaultQualifier() for c in CHANNELS}
        # Load cells: breaks in a clean signal since the start, and the start
        # of the current clean run (None: not clean since the last bad reading).
        self.breaks = {"ch0": 0, "ch1": 0}
        self._clean: dict[str, Optional[tuple[int, int]]] = {"ch0": None, "ch1": None}
        # Set from the board's HELLO: firmware 2.1+ flags AD7193 errors per channel.
        self.per_channel_errors = False

    def faulted(self, channel: str) -> bool:
        return self.q[channel].faulted

    def withheld(self, channel: str, burn: bool = False) -> bool:
        """In fault, and its readings must not be used. In the burn window a PT
        that is only "noisy" still counts: the warning stays, the data goes."""
        q = self.q[channel]
        return q.faulted and not (burn and channel == "pt" and q.reason == "noisy")

    def snapshot(self) -> dict:
        return {c: {"fault": q.faulted, "reason": q.reason if q.faulted else ""} for c, q in self.q.items()}

    def _broke(self, channel: str, t_us: int, bad: bool) -> bool:
        """One load cell conversion; True when it ends a clean run of at least
        RECOVER_S and MIN_SAMPLES, so one wiggle of a lead is one break."""
        run = self._clean[channel]
        if not bad:
            self._clean[channel] = (t_us, 1) if run is None or t_us < run[0] else (run[0], run[1] + 1)
            return False
        self._clean[channel] = None
        if run is None or run[1] < MIN_SAMPLES or t_us - run[0] < int(RECOVER_S * 1e6):
            return False
        self.breaks[channel] += 1
        return True

    def reset_pt(self) -> None:
        """The PT stream was turned off (role off): no verdict on it."""
        self.q["pt"].reset()

    def feed_block(self, block: P.DataBlock, samples, state: int,
                   pt_on: bool = True, burn: bool = False) -> tuple[list[bool], list[bool], list[Transition]]:
        ad = block_ad_verdicts(block, [s.volts for s in samples],
                               [s.channel for s in samples] if self.per_channel_errors else None)
        has_pt = pt_on and any(s.iadc is not None for s in samples)
        pt = block_pt_verdicts([s.iadc for s in samples], state == STATE_IDLE and not burn) if has_pt else \
            [(None, "")] * len(samples)
        events: list[Transition] = []
        ad_bad, pt_bad = [], []
        for s, (bad, why), (pbad, pwhy) in zip(samples, ad, pt):
            key = "ch1" if s.channel == 1 else "ch0" if s.channel == 0 else None
            if key is not None:
                if self._broke(key, s.board_us, bad):
                    events.append(Transition(key, "break", why, s.board_us))
                ev = self.q[key].update(s.board_us, bad, why)
                if ev:
                    events.append(Transition(key, ev, self.q[key].reason, s.board_us))
            ad_bad.append(bad)
            ev = self.q["pt"].update(s.board_us, pbad, pwhy)
            if ev:
                events.append(Transition("pt", ev, self.q["pt"].reason, s.board_us))
            # Only an out-of-range PT reading is bad on its own; noise is a block property.
            pt_bad.append(bool(pbad) and pwhy in ("below_floor", "above_ceiling"))
        return ad_bad, pt_bad, events
