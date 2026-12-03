"""HTFP link decoding above the framing: per-conversion samples, board time to
UTC, data-loss counters. Qt-free (used by the radio worker and the tests)."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import htfp_protocol as P

# A sequence jump larger than this is a board restart, not lost blocks.
MAX_SEQ_GAP = 2000


@dataclass(slots=True)
class Sample:
    utc_us: int
    synced: bool
    board_us: int
    block_seq: int
    index: int        # conversion index within the block
    channel: int      # AD7193 channel of this conversion
    volts: float      # AD7193 pin volts for `channel`
    iadc: int         # STM32 12-bit pressure reading at this conversion


@dataclass
class LinkCounters:
    bytes: int = 0
    frames: int = 0
    blocks: int = 0
    conversions: int = 0
    blocks_lost: int = 0           # sequence gaps seen by the UI
    dropped_flags: int = 0         # blocks carrying the board's DROPPED flag
    ad_error_blocks: int = 0
    decode_errors: int = 0
    unknown_frames: int = 0
    last_frame_mono: Optional[float] = None

    @property
    def loss_pct(self) -> float:
        total = self.blocks + self.blocks_lost
        return 100.0 * self.blocks_lost / total if total else 0.0


@dataclass
class TimeMap:
    """utc_us = board_us + offset_us while the board says its sync is valid."""
    offset_us: int = 0
    synced: bool = False
    age_ms: Optional[int] = None

    def update(self, status: P.Status) -> None:
        self.synced = status.time_synced
        self.offset_us = status.offset_us if status.time_synced else 0
        self.age_ms = None if status.sync_age_ms == 0xFFFFFFFF else status.sync_age_ms


def block_samples(block: P.DataBlock, tmap: TimeMap, host_utc_us: int) -> list[Sample]:
    """Decode a block into samples. Synced when the block was taken with a
    valid sync and the UI has the board's offset; otherwise the host receive
    time stands in for the last conversion (rows marked unsynced)."""
    times = block.times_us()
    synced = bool(block.flags & P.BLOCK_FLAG_TIME_SYNC) and tmap.synced
    if synced:
        base = tmap.offset_us
    else:
        base = host_utc_us - times[-1]
    to_volts = P.ad_code_to_volts
    return [Sample(t + base, synced, t, block.seq, i, block.channel[i], to_volts(block.code[i]), block.iadc[i])
            for i, t in enumerate(times)]


@dataclass
class LinkEvent:
    kind: str                          # "block", "status", "ack", "hello"
    value: object
    samples: list[Sample] = field(default_factory=list)


class LinkDecoder:
    def __init__(self) -> None:
        self.reader = P.FrameReader()
        self.counters = LinkCounters()
        self.time = TimeMap()
        self.status: Optional[P.Status] = None
        self.hello: Optional[P.Hello] = None
        self._last_seq: Optional[int] = None
        self._last_board_us: Optional[int] = None

    @property
    def rejected(self) -> int:
        return self.reader.rejected

    def reset_sequence(self) -> None:
        self._last_seq = None

    def _track_seq(self, block: P.DataBlock) -> None:
        if block.flags & P.BLOCK_FLAG_DROPPED:
            self.counters.dropped_flags += 1
        if block.flags & P.BLOCK_FLAG_AD_ERROR:
            self.counters.ad_error_blocks += 1
        if self._last_seq is not None:
            gap = (block.seq - self._last_seq - 1) & 0xFFFF
            if gap == 0xFFFF:
                pass  # repeated sequence: nothing lost
            elif gap <= MAX_SEQ_GAP:
                self.counters.blocks_lost += gap
        self._last_seq = block.seq

    def feed(self, data: bytes, host_utc_us: int, now_mono: float) -> list[LinkEvent]:
        out: list[LinkEvent] = []
        c = self.counters
        c.bytes += len(data)
        for ftype, payload in self.reader.feed(data):
            c.frames += 1
            c.last_frame_mono = now_mono
            try:
                if ftype == P.T_DATA_BLOCK:
                    block = P.decode_block(payload)
                    self._track_seq(block)
                    c.blocks += 1
                    c.conversions += block.n
                    out.append(LinkEvent("block", block, block_samples(block, self.time, host_utc_us)))
                elif ftype == P.T_STATUS:
                    st = P.decode_status(payload)
                    if self._last_board_us is not None and st.board_us < self._last_board_us:
                        self._last_seq = None  # board restarted: its block sequence restarts too
                    self._last_board_us = st.board_us
                    self.status = st
                    self.time.update(st)
                    out.append(LinkEvent("status", st))
                elif ftype == P.T_ACK:
                    out.append(LinkEvent("ack", P.decode_ack(payload)))
                elif ftype == P.T_HELLO:
                    self.hello = P.decode_hello(payload)
                    out.append(LinkEvent("hello", self.hello))
                else:
                    c.unknown_frames += 1
            except (ValueError, IndexError, Exception):  # noqa: BLE001 - a bad payload is a gap, never a crash
                c.decode_errors += 1
        return out
