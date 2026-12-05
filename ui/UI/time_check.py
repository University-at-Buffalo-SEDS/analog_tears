"""Is the board's time good enough to stream as GS network time?

Instead of a fixed wait after the station clock first syncs, each block is
checked: how late its newest board-mapped sample is against the UI's GS
network time on arrival. Five blocks in a row within GOOD_LATE_MS make it
good (stream); five outside make it settling again (heartbeats only), so
one late block never flips it. Without a station clock or with the board
reporting no time sync it is not synced.
"""
from __future__ import annotations

import statistics
from collections import deque
from typing import Optional

GOOD_LATE_MS = (-250.0, 1000.0)   # the GS itself accepts -2 s .. +30 s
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

    @property
    def ok(self) -> bool:
        return self.state == GOOD

    def update(self, station_clock: bool, board_synced: bool, late_ms: Optional[float]) -> str:
        if not station_clock or not board_synced or late_ms is None:
            self.state, self._good_run, self._bad_run = NOT_SYNCED, 0, 0
            return self.state
        self._late.append(late_ms)
        if GOOD_LATE_MS[0] <= late_ms <= GOOD_LATE_MS[1]:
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
                "late_ms_max": max(late) if late else None}
