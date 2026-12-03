"""The 1000 kg load with the KG50 unloading, exactly as the ground station
defines it (GroundStation26 docs/integration/htfp-live-ingest.md section 1,
backend/src/thrust_load.rs):

    load_kg(t) = KG1000(t) + max(0, KG50_ref - KG50(t))

    KG50_ref = median of KG50 over [T0 - 3.0 s, T0 - 0.2 s]  while T0 - 0.2 s <= t <= T0 + 20 s
               (fewer than 5 samples there: the newest KG50 sample before
               T0 - 0.2 s; none: 0)
             = 0, the tared KG50 zero                        otherwise

    KG50(t) is the newest KG50 sample at or before t, at most 250 ms older;
    without one the load is invalid (NaN), not KG1000 alone.

The rocket hangs from the 50 kg cell, tared with the empty rocket hanging, so
before ignition it reads the propellant; thrust unloads it from there before
the 1000 kg cell takes any load. Times are ms on one clock (the GS network
clock when connected). T0 is the GS launch clock's; without a GS the HTFP's
own pilot-valve opening stands in for it (the GS's T+ anchor is the earlier
of the countdown end and the observed pilot opening).
"""
from __future__ import annotations

import bisect
import math
from statistics import median
from typing import Optional

REF_FROM_MS = -3000
REF_TO_MS = -200
WINDOW_END_MS = 20000
KG50_MAX_AGE_MS = 250
MIN_REF_SAMPLES = 5
HISTORY_MS = 30000


class ThrustLoad:
    def __init__(self) -> None:
        self._t: list[float] = []   # KG50 sample times (ms), increasing
        self._v: list[float] = []
        self._t0_ms: Optional[float] = None
        self._ref: Optional[float] = None  # cached KG50_ref for the current T0

    @property
    def t0_ms(self) -> Optional[float]:
        return self._t0_ms

    def set_t0(self, t0_ms: Optional[float]) -> None:
        """T0 on the samples' clock, or None. A new T0 recomputes the reference.
        None keeps a window already running (a GS clock reset after an abort
        keeps the window, as the DAQ does) until it ends."""
        if t0_ms is None:
            return
        if self._t0_ms is None or abs(t0_ms - self._t0_ms) > 1.0:
            self._t0_ms = float(t0_ms)
            self._ref = None

    def add_kg50(self, t_ms: float, kg50: float) -> None:
        if not math.isfinite(kg50):
            return
        if self._t and t_ms < self._t[-1]:
            self._t.clear()   # the clock went back (board restart): start over
            self._v.clear()
        self._t.append(t_ms)
        self._v.append(kg50)
        if self._t[0] < t_ms - 2 * HISTORY_MS:  # trim in chunks, not per sample
            k = bisect.bisect_left(self._t, t_ms - HISTORY_MS)
            del self._t[:k]
            del self._v[:k]

    def kg50_at(self, t_ms: float) -> float:
        i = bisect.bisect_right(self._t, t_ms) - 1
        if i < 0 or t_ms - self._t[i] > KG50_MAX_AGE_MS:
            return math.nan
        return self._v[i]

    def _reference(self) -> float:
        if self._ref is not None:
            return self._ref
        t0 = self._t0_ms
        lo, hi = t0 + REF_FROM_MS, t0 + REF_TO_MS
        a = bisect.bisect_left(self._t, lo)
        b = bisect.bisect_right(self._t, hi)
        vals = [self._v[i] for i in range(a, b)]
        if len(vals) >= MIN_REF_SAMPLES:
            ref = median(vals)
        else:
            j = bisect.bisect_left(self._t, hi) - 1
            ref = self._v[j] if j >= 0 else 0.0
        self._ref = ref
        return ref

    def in_window(self, t_ms: float) -> bool:
        t0 = self._t0_ms
        return t0 is not None and t0 + REF_TO_MS <= t_ms <= t0 + WINDOW_END_MS

    def load(self, t_ms: float, kg1000: float) -> float:
        if not math.isfinite(kg1000):
            return math.nan
        kg50 = self.kg50_at(t_ms)
        if not math.isfinite(kg50):
            return math.nan
        ref = self._reference() if self.in_window(t_ms) else 0.0
        return kg1000 + max(0.0, ref - kg50)
