"""Simulated HTFP board: a Python mirror of the firmware's block encoder plus a
board model (firing sequence, STATUS/HELLO/ACK, one-way time sync).

Used only by sim mode (port `dummy`/`test`) and the tests. The encoder mirrors
firmware/Core/Src/htfp_codec.c (put_stream / htfp_encode_block) bit for bit, so
the UI's decoder is exercised with the same frames the board sends.
"""
from __future__ import annotations

import math
import random
import struct
import time
from collections import deque
from typing import Callable, Sequence

import htfp_protocol as P

# ---------------------------------------------------------------------------
# Encoder (mirror of htfp_codec.c)
# ---------------------------------------------------------------------------


class _BitWriter:
    def __init__(self) -> None:
        self._v = 0
        self.bits = 0

    def put(self, value: int, nbits: int) -> None:
        if nbits:
            self._v = (self._v << nbits) | (value & ((1 << nbits) - 1))
            self.bits += nbits

    def ones(self, n: int) -> None:
        self.put((1 << n) - 1, n)

    def to_bytes(self) -> bytes:
        nbytes = (self.bits + 7) // 8
        return (self._v << (nbytes * 8 - self.bits)).to_bytes(nbytes, "big") if nbytes else b""


def _zigzag(d: int) -> int:
    d = ((d + 0x80000000) & 0xFFFFFFFF) - 0x80000000  # int32 wrap, as the C cast
    return ((d << 1) ^ (d >> 31)) & 0xFFFFFFFF


def _rice_cost(z: Sequence[int], k: int, width: int) -> int:
    bits = 0
    for v in z:
        q = v >> k
        bits += q + 1 + k if q < P.RICE_ESCAPE_Q else P.RICE_ESCAPE_Q + width + 1
    return bits


def put_stream(w: _BitWriter, values: Sequence[int], width: int) -> None:
    mask = (1 << width) - 1
    w.put(values[0] & mask, width)
    m = len(values)
    if m < 2:
        return
    z = [_zigzag((values[i] & mask) - (values[i - 1] & mask)) for i in range(1, m)]
    mean = sum(z) // (m - 1)
    k = 0
    while k < width and (1 << (k + 1)) <= mean:
        k += 1
    best = _rice_cost(z, k, width)
    while True:
        if k > 0:
            c = _rice_cost(z, k - 1, width)
            if c < best:
                best, k = c, k - 1
                continue
        if k < width:
            c = _rice_cost(z, k + 1, width)
            if c < best:
                best, k = c, k + 1
                continue
        break
    w.put(k, 5)
    for v in z:
        q = v >> k
        if q < P.RICE_ESCAPE_Q:
            w.ones(q)
            w.put(0, 1)
            if k:
                w.put(v & ((1 << k) - 1), k)
        else:
            w.ones(P.RICE_ESCAPE_Q)
            w.put(v, width + 1)


def encode_block(seq: int, t_first_us: int, t_last_us: int, flags: int, ad_fs: int,
                 channel: Sequence[int], code: Sequence[int], iadc: Sequence[int]) -> bytes:
    """DATA_BLOCK payload, byte-identical to htfp_encode_block()."""
    n = len(channel)
    if not 1 <= n <= 48 or len(code) != n or (len(iadc) != n and not flags & P.BLOCK_FLAG_NO_PRESSURE):
        raise ValueError("bad block")
    span = min(t_last_us - t_first_us, 0xFFFFFFFF)
    head = struct.pack("<HQIBBH", seq & 0xFFFF, t_first_us, span, n, flags, ad_fs)
    w = _BitWriter()
    for c in channel:
        w.put(c & 3, 2)
    for c in range(4):
        vals = [code[i] for i in range(n) if (channel[i] & 3) == c]
        if vals:
            put_stream(w, vals, P.AD_WIDTH)
    if not flags & P.BLOCK_FLAG_NO_PRESSURE:
        put_stream(w, list(iadc), P.IADC_WIDTH)
    payload = head + w.to_bytes()
    if len(payload) > P.MAX_PAYLOAD:
        raise ValueError("block does not fit in one frame")
    return payload


def encode_status(**f) -> bytes:
    def temp(v):
        return P.TEMP_UNKNOWN if v is None else int(round(v * 10))
    return P._STATUS.pack(
        P.PROTOCOL_VERSION, f.get("state", 0), f.get("outputs", 0), f.get("sync_flags", 0),
        f.get("board_us", 0), f.get("offset_us", 0), f.get("sync_age_ms", 0xFFFFFFFF),
        f.get("fire_ms", 0), int(round(f.get("battery_v", 12.6) * 1000)), temp(f.get("mcu_temp_c")),
        temp(f.get("adc_temp_c")), int(round(f.get("vdda_v", 3.3) * 1000)), f.get("blocks_sent", 0),
        f.get("blocks_dropped", 0), f.get("tx_bytes", 0), f.get("rx_frames", 0) & 0xFFFF,
        f.get("rx_rejected", 0) & 0xFFFF, f.get("commands", 0) & 0xFFFF, f.get("ad_errors", 0) & 0xFFFF,
        f.get("ad_fs", 2), f.get("radio_result", 0), f.get("ad_restarts", 0)) + bytes([f.get("config_flags", 0)])


def encode_ack(seq: int, cmd: str, pin_on: bool, result: int, state: int) -> bytes:
    return struct.pack("<BBBBB", seq, ord(cmd), 1 if pin_on else 0, result, state)


def encode_hello(fw_major: int, fw_minor: int, radio_result: int, baud: int, profile: str) -> bytes:
    name = profile.encode("ascii", "replace")[:16].ljust(16, b"\0")
    return struct.pack("<BBBBI", P.PROTOCOL_VERSION, fw_major, fw_minor, radio_result, baud) + name


def volts_to_ad_code(volts: float) -> int:
    """Inverse of htfp_protocol.ad_code_to_volts, clamped to 24 bits."""
    code = int(round((1.0 - volts * P.AD_GAIN / P.AD_VREF) * 8388608.0))
    return max(0, min(0xFFFFFF, code))


# ---------------------------------------------------------------------------
# Board model
# ---------------------------------------------------------------------------

# Firing sequence timing (seconds after the igniter command), as the firmware.
PILOT_OPEN_S = 5.0
PILOT_CLOSE_S = 6.5
SEQUENCE_END_S = 10.0
COMPLETE_HOLD_S = 2.0

# Sim load cell: the committed calibration's scale (about 154745 kg/V, zero -125 uV).
SIM_ZERO_V = -0.000125
SIM_V_PER_KG = 1.0 / 154745.0
SIM_TANK_RAW = 1600  # tank pressure raw counts before the burn


class SimBoard:
    """Byte-level board simulator. write() takes UI frames, read() returns the
    board's frames generated up to the current time of `clock`."""

    BLOCK_TARGET = 24

    def __init__(self, *, clock: Callable[[], float] = time.monotonic,
                 utc_us: Callable[[], int] = lambda: time.time_ns() // 1000,
                 conv_rate_hz: float | None = None, loss: float = 0.0, seed: int = 1,
                 radio_result: int = 1, profile: str = "htfp-sik-250k") -> None:
        self._clock = clock
        self._utc_us = utc_us
        self._t0 = clock()
        self._rng = random.Random(seed)
        self._rate_override = conv_rate_hz
        self.loss = float(loss)
        self.radio_result = radio_result
        self.profile = profile
        self.ad_fs = 2
        self.config_flags = 0
        self.state = 0
        self.outputs = 0
        self._fire_t: float | None = None
        self._last_fire_t: float | None = None
        self._complete_t: float | None = None
        self._out = bytearray()
        self._reader = P.FrameReader()
        self._seq = 0
        self._next_conv_t = 0.0
        self._next_ch = 0
        self._next_status_t = 0.0
        self._next_hello_t = 0.0
        self._pending_conv: list[tuple[int, int, int, int, bool]] = []  # (board_us, ch, code, iadc, err)
        self._sync_samples: deque[int] = deque(maxlen=16)
        self._last_sync_t: float | None = None
        self.blocks_sent = 0
        self.blocks_dropped = 0
        self.rx_frames = 0
        self.commands = 0
        self._flag_dropped = False
        # Fault injection (tests, bench rehearsal): AD7193 channels pinned at a
        # rail code (0 or 0xFFFFFF, as the bench's open ch1: +25.78 mV) with the
        # ERR status bit, and a floating PT input (J4 without a pull-down).
        self.railed_channels: dict[int, int] = {}
        self.pt_floating = False
        self.ad_errors = 0

    def rail_channel(self, ch: int, code: int | None = 0) -> None:
        """Pin AD7193 channel `ch` at `code` (None: release it)."""
        if code is None:
            self.railed_channels.pop(ch, None)
        else:
            self.railed_channels[ch] = code & 0xFFFFFF

    # -- time --------------------------------------------------------------
    def _now(self) -> float:
        return self._clock() - self._t0

    def board_us(self, t: float | None = None) -> int:
        return int((self._now() if t is None else t) * 1e6)

    @property
    def conv_rate_hz(self) -> float:
        if self._rate_override:
            return float(self._rate_override)
        return 1200.0 / max(1, self.ad_fs)

    # -- serial-like API ------------------------------------------------------
    def write(self, data: bytes) -> int:
        for ftype, payload in self._reader.feed(bytes(data)):
            self.rx_frames += 1
            self._handle(ftype, payload)
        return len(data)

    def read(self, max_bytes: int = 65536) -> bytes:
        self.step()
        out = bytes(self._out[:max_bytes])
        del self._out[:max_bytes]
        return out

    # -- frame handling --------------------------------------------------------
    def _send(self, ftype: int, payload: bytes) -> None:
        self._out += P.frame(ftype, payload)

    def _ack(self, seq: int, cmd: str, result: int = 0) -> None:
        self._send(P.T_ACK, encode_ack(seq, cmd, bool(self.outputs & P.OUTPUT_BITS[cmd]), result, self.state))

    def _handle(self, ftype: int, payload: bytes) -> None:
        if ftype == P.T_TIME_SYNC and len(payload) >= 8:
            (utc_us,) = struct.unpack_from("<Q", payload)
            # Radio latency only ever delays: the board sees the sync later.
            delay_us = 2000 + self._rng.randint(0, 6000)
            self._sync_samples.append(utc_us - (self.board_us() + delay_us))
            self._last_sync_t = self._now()
        elif ftype == P.T_COMMAND and len(payload) >= 3:
            seq, cmd, val = payload[0], chr(payload[1]), payload[2]
            self.commands += 1
            if cmd not in P.OUTPUT_BITS or val not in (1, 2):
                self._send(P.T_ACK, encode_ack(seq, cmd if cmd.isascii() else "?", False,
                                               1 if cmd not in P.OUTPUT_BITS else 2, self.state))
                return
            on = val == 1
            if cmd == "I":
                if on:
                    self.outputs |= P.OUTPUT_BITS["I"]
                    self.state = 1
                    self._fire_t = self._now()
                    self._last_fire_t = self._fire_t
                    self._complete_t = None
                else:
                    if self.state == 1:
                        self._last_fire_t = None  # aborted before the pilot opened: nothing burned
                    self.outputs &= ~(P.OUTPUT_BITS["I"] | P.OUTPUT_BITS["P"])
                    self.state = 0
                    self._fire_t = None
                    self._complete_t = None
            else:
                bit = P.OUTPUT_BITS[cmd]
                self.outputs = (self.outputs | bit) if on else (self.outputs & ~bit)
            self._ack(seq, cmd)
        elif ftype == P.T_CONFIG and len(payload) >= 2:
            (fs,) = struct.unpack_from("<H", payload)
            if self.state == 0 and fs <= 1023:  # as the firmware: idle only, FS 0 keeps it
                if len(payload) >= 3:
                    self.config_flags = payload[2] & P.CFG_NO_PRESSURE
                if fs:
                    self.ad_fs = fs

    # -- model -----------------------------------------------------------------
    def _sequence(self, t: float) -> None:
        if self._fire_t is not None:
            dt = t - self._fire_t
            if self.state == 1 and dt >= PILOT_OPEN_S:
                self.state = 2
                self.outputs |= P.OUTPUT_BITS["P"]
                self._ack(0, "P")
            if self.state == 2 and dt >= PILOT_CLOSE_S:
                self.state = 3
                self.outputs &= ~P.OUTPUT_BITS["P"]
                self._ack(0, "P")
            if self.state == 3 and dt >= SEQUENCE_END_S:
                self.state = 4
                self.outputs &= ~P.OUTPUT_BITS["I"]
                self._fire_t = None
                self._complete_t = t
                self._ack(0, "I")
        elif self.state == 4 and self._complete_t is not None and t - self._complete_t >= COMPLETE_HOLD_S:
            self.state = 0
            self._complete_t = None

    def thrust_kg(self, t: float) -> float:
        if self._fire_t is None:
            return 0.0
        dt = t - self._fire_t - PILOT_OPEN_S
        if dt < 0:
            return 0.0
        if dt < 0.4:
            return 260.0 * dt / 0.4
        if dt < 3.6:
            return 260.0 - 30.0 * (dt - 0.4) / 3.2
        if dt < 4.4:
            return 230.0 * (4.4 - dt) / 0.8
        return 0.0

    def tank_raw(self, t: float) -> float:
        """Tank pressure falls through the burn and refills slowly afterwards."""
        if self._last_fire_t is None:
            return SIM_TANK_RAW
        dt = t - self._last_fire_t - PILOT_OPEN_S
        if dt < 0:
            return SIM_TANK_RAW
        if dt < 4.4:
            return SIM_TANK_RAW - dt / 4.4 * 1100.0
        return min(SIM_TANK_RAW, SIM_TANK_RAW - 1100.0 + (dt - 4.4) * 20.0)

    def _conversion(self, t: float, ch: int) -> tuple[int, int]:
        kg = self.thrust_kg(t)
        noise = self._rng.gauss(0.0, 1.5e-6)
        if ch == 1:
            volts = SIM_ZERO_V + kg * SIM_V_PER_KG + noise
        else:
            volts = 0.00031 + 2e-6 * math.sin(t * 0.7) + noise
        if self.pt_floating:   # the bench's unplugged PT: ~1350 counts jumping +/-70
            iadc = int(round(1350 + self._rng.uniform(-70.0, 70.0)))
        else:
            iadc = int(round(self.tank_raw(t) + self._rng.gauss(0.0, 2.0)))
        code = self.railed_channels.get(ch)
        return (volts_to_ad_code(volts) if code is None else code), max(0, min(4095, iadc))

    def step(self) -> None:
        now = self._now()
        self._sequence(now)
        period = 1.0 / self.conv_rate_hz
        if self._next_conv_t < now - 1.0:
            self._next_conv_t = now - 1.0  # do not build an unbounded backlog after a stall
        while self._next_conv_t <= now:
            t = self._next_conv_t
            ch = self._next_ch
            self._next_ch ^= 1
            code, iadc = self._conversion(t, ch)
            # The AD7193 sets ERR when it clamps a result to all 0s or all 1s.
            err = ch in self.railed_channels and code in (0, 0xFFFFFF)
            self.ad_errors += err
            self._pending_conv.append((self.board_us(t), ch, code, iadc, err))
            self._next_conv_t += period
            if len(self._pending_conv) >= self.BLOCK_TARGET:
                self._flush_block()
        if now >= self._next_status_t:
            self._send_status(now)
            self._next_status_t = now + 0.2
        if now >= self._next_hello_t:
            self._send(P.T_HELLO, encode_hello(2, 4, self.radio_result, 115200, self.profile))
            self._next_hello_t = now + 10.0

    # As the firmware (HTFP_SYNC_STALE_US in firmware/Core/Inc/htfp_logic.h).
    SYNC_STALE_S = 120.0

    def _sync_valid(self, now: float) -> bool:
        return (bool(self._sync_samples) and self._last_sync_t is not None
                and now - self._last_sync_t < self.SYNC_STALE_S)

    def offset_us(self) -> int:
        return max(self._sync_samples) if self._sync_samples else 0

    def _flush_block(self) -> None:
        conv = self._pending_conv
        self._pending_conv = []
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFFFF
        if self.loss and self._rng.random() < self.loss:
            self.blocks_dropped += 1
            self._flag_dropped = True
            return
        flags = (P.BLOCK_FLAG_TIME_SYNC if self._sync_valid(self._now()) else 0)
        if self.config_flags & P.CFG_NO_PRESSURE:
            flags |= P.BLOCK_FLAG_NO_PRESSURE
        if any(c[4] for c in conv):
            flags |= P.BLOCK_FLAG_AD_ERROR
            # fw 2.1: which channel had the ERR bit.
            if any(c[4] and c[1] == 0 for c in conv):
                flags |= P.BLOCK_FLAG_AD_ERROR_CH0
            if any(c[4] and c[1] == 1 for c in conv):
                flags |= P.BLOCK_FLAG_AD_ERROR_CH1
        if self._flag_dropped:
            flags |= P.BLOCK_FLAG_DROPPED
            self._flag_dropped = False
        payload = encode_block(seq, conv[0][0], conv[-1][0], flags, self.ad_fs,
                               [c[1] for c in conv], [c[2] for c in conv], [c[3] for c in conv])
        self._send(P.T_DATA_BLOCK, payload)
        self.blocks_sent += 1

    def _send_status(self, now: float) -> None:
        valid = self._sync_valid(now)
        age = 0xFFFFFFFF if self._last_sync_t is None else int((now - self._last_sync_t) * 1000)
        fire_ms = 0 if self._fire_t is None else int((now - self._fire_t) * 1000)
        self._send(P.T_STATUS, encode_status(
            state=self.state, outputs=self.outputs, sync_flags=1 if valid else 0,
            board_us=self.board_us(now), offset_us=self.offset_us() if valid else 0, sync_age_ms=age,
            fire_ms=fire_ms, battery_v=12.42 - 0.002 * math.sin(now), mcu_temp_c=31.5 + 0.1 * math.sin(now / 9),
            adc_temp_c=27.0, vdda_v=3.302, blocks_sent=self.blocks_sent, blocks_dropped=self.blocks_dropped,
            tx_bytes=len(self._out), rx_frames=self.rx_frames, commands=self.commands, ad_fs=self.ad_fs,
            ad_errors=self.ad_errors,
            radio_result=self.radio_result, config_flags=self.config_flags))
