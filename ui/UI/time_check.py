"""Is the board's time good enough to stream as GS network time?

Each block is checked: how late its newest board-mapped sample is against the
UI's GS network time on arrival. Five blocks in a row that pass make it good
(stream); five that fail make it settling again (heartbeats only), so one
late block never flips it. Without a station clock or with the board
reporting no time sync it is not synced.

A block passes when either:

* it is within STRICT_LATE_MS (-250 ms .. +1 s): the board's time and the
  station's agree, whatever happened before (the quick start); or
* the UI's network clock has been steady (its offset within
  STABLE_OFFSET_MS) for STABLE_SPAN_MS and the block is within the station's
  lateness window (-2 s .. max_late_ms - margin). The board's time offset is
  the best of its last 16 TIME_SYNCs and goes stale after 120 s
  (htfp_logic.h), all sent on that steady clock, so its timestamps are right
  and lateness is only the radio delivering late: the samples go out with
  their real times (fw/UI before 2026-12-07 stopped streaming here, and those
  samples were never sent: the 98 s and 110 s station gaps of 2026-12-07).

A board offset that is grossly off (the bench's 208 s late session) fails
both rules. A step in the network clock makes the strict rule the only one
for STABLE_SPAN_MS, until every sync the board holds was sent on the new
clock.
"""
from __future__ import annotations

import statistics
from collections import deque
from typing import Optional

STRICT_LATE_MS = (-250.0, 1000.0)
GROSS_EARLY_MS = -2000.0            # the station flags samples from -2 s; earlier is a clock fault
DEFAULT_MAX_LATE_MS = 30_000.0      # the station's limit unless its reply advertises another
LATE_MARGIN_MS = 2_000.0            # a sample waits in the client before it is sent
STABLE_OFFSET_MS = 250.0
# Board sync stale after 120 s + its 16-sync window + margin.
STABLE_SPAN_MS = 140_000.0
OFFSET_SAMPLE_MS = 500.0            # the steady-clock record keeps one offset per this
RUN = 5
HISTORY = 50

NOT_SYNCED, SETTLING, GOOD = "not_synced", "settling", "good"
LABELS = {NOT_SYNCED: "not synced", SETTLING: "settling", GOOD: "good"}


class TimeCheck:
    def __init__(self) -> None:
        self.state = NOT_SYNCED
        self._good_run = 0
        self._bad_run = 0
        self._late: deque[float] = deque(maxlen=HISTORY)
        # (host ms, network clock offset ms), the steady-clock evidence.
        self._offsets: deque[tuple[float, float]] = deque()
        self._steady_since: Optional[float] = None
        self.max_late_ms = DEFAULT_MAX_LATE_MS

    @property
    def ok(self) -> bool:
        return self.state == GOOD

    def _note_offset(self, offset_ms: Optional[float], now_ms: Optional[float]) -> bool:
        """Record the clock offset; True when it has stayed within
        STABLE_OFFSET_MS for STABLE_SPAN_MS."""
        if offset_ms is None or now_ms is None:
            self._offsets.clear()
            self._steady_since = None
            return False
        if self._offsets and now_ms - self._offsets[-1][0] < OFFSET_SAMPLE_MS \
                and abs(offset_ms - self._offsets[-1][1]) <= STABLE_OFFSET_MS:
            return now_ms - self._steady_since >= STABLE_SPAN_MS   # at most 2 entries a second
        self._offsets.append((now_ms, offset_ms))
        lo = min(o for _, o in self._offsets)
        hi = max(o for _, o in self._offsets)
        while hi - lo > STABLE_OFFSET_MS and len(self._offsets) > 1:
            # A step: steady only from after the oldest sample that disagrees.
            self._offsets.popleft()
            lo = min(o for _, o in self._offsets)
            hi = max(o for _, o in self._offsets)
            self._steady_since = self._offsets[0][0]
        if self._steady_since is None:
            self._steady_since = self._offsets[0][0]
        while len(self._offsets) > 1 and now_ms - self._offsets[1][0] >= STABLE_SPAN_MS:
            self._offsets.popleft()
        return now_ms - self._steady_since >= STABLE_SPAN_MS

    @property
    def clock_steady(self) -> bool:
        return (self._steady_since is not None and bool(self._offsets)
                and self._offsets[-1][0] - self._steady_since >= STABLE_SPAN_MS)

    def passes(self, late_ms: float, steady: bool) -> bool:
        if STRICT_LATE_MS[0] <= late_ms <= STRICT_LATE_MS[1]:
            return True
        return steady and GROSS_EARLY_MS <= late_ms <= self.max_late_ms - LATE_MARGIN_MS

    def update(self, station_clock: bool, board_synced: bool, late_ms: Optional[float],
               clock_offset_ms: Optional[float] = None, now_ms: Optional[float] = None) -> str:
        steady = self._note_offset(clock_offset_ms if station_clock else None, now_ms)
        if not station_clock or not board_synced or late_ms is None:
            self.state, self._good_run, self._bad_run = NOT_SYNCED, 0, 0
            return self.state
        self._late.append(late_ms)
        if self.passes(late_ms, steady):
            self._good_run, self._bad_run = self._good_run + 1, 0
        else:
            self._bad_run, self._good_run = self._bad_run + 1, 0
        if self.state != GOOD and self._good_run >= RUN:
            self.state = GOOD
        elif self.state == GOOD and self._bad_run >= RUN:
            self.state = SETTLING
        elif self.state == NOT_SYNCED:
            self.state = SETTLING
        return self.state

    def snapshot(self) -> dict:
        late = list(self._late)
        return {"state": self.state, "label": LABELS[self.state],
                "late_ms_median": statistics.median(late) if late else None,
                "late_ms_max": max(late) if late else None,
                "clock_steady": self.clock_steady}
