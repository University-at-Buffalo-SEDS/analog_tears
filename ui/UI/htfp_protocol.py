"""HTFP link protocol v2: framing, sample-block decoding and command encoding.

The wire format is specified in docs/link-protocol.md; the board's encoder is
firmware/Core/Src/htfp_codec.c. tests/test_htfp_protocol.py checks this
decoder against vectors produced by the C encoder.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Iterator

PROTOCOL_VERSION = 2
SYNC = b"\xA5\x5A"
FRAME_OVERHEAD = 7
MAX_PAYLOAD = 512

T_DATA_BLOCK = 0x01
T_STATUS = 0x02
T_ACK = 0x03
T_HELLO = 0x04
T_COMMAND = 0x81
T_TIME_SYNC = 0x82
T_CONFIG = 0x83

AD_WIDTH = 24
IADC_WIDTH = 12
RICE_ESCAPE_Q = 16

BLOCK_FLAG_AD_ERROR = 0x01
# fw 2.1+: which channel's conversions had the AD7193 ERR bit.
BLOCK_FLAG_AD_ERROR_CH0 = 0x10
BLOCK_FLAG_AD_ERROR_CH1 = 0x20
BLOCK_FLAG_DROPPED = 0x02
BLOCK_FLAG_TIME_SYNC = 0x04
BLOCK_FLAG_NO_PRESSURE = 0x08  # tank PT turned off: no pressure stream
CFG_NO_PRESSURE = 0x01

STATE_NAMES = {0: "Idle", 1: "Firing", 2: "Pilot open", 3: "Pilot closed", 4: "Complete"}
RADIO_RESULTS = {0: "not run", 1: "ok", 2: "fixed", 3: "no modem", 4: "not SiK", 5: "mismatch"}
OUTPUT_BITS = {"I": 1, "P": 2, "T": 4, "S": 8}
TEMP_UNKNOWN = 0x7FFF

# AD7193 code -> volts at the ADC pins, exactly as the old firmware sent them
# (bipolar, gain 128, 3.3 V reference, sign inverted for the bridge wiring).
AD_VREF = 3.3
AD_GAIN = 128


def ad_code_to_volts(code: int) -> float:
    return -((code / 8388608.0) - 1.0) * (AD_VREF / AD_GAIN)


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(ftype: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = struct.pack("<BH", ftype, len(payload)) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


class FrameReader:
    """Incremental frame reader: feed() bytes, get (type, payload) frames."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.rejected = 0

    def feed(self, data: bytes) -> Iterator[tuple[int, bytes]]:
        self._buf += data
        buf = self._buf
        while True:
            start = buf.find(SYNC)
            if start < 0:
                # Keep a trailing 0xA5: it may be the first half of a sync pair.
                del buf[: len(buf) - 1 if buf.endswith(SYNC[:1]) else len(buf)]
                return
            if start:
                del buf[:start]
            if len(buf) < 5:
                return
            ftype, length = struct.unpack_from("<BH", buf, 2)
            if length > MAX_PAYLOAD:
                self.rejected += 1
                del buf[:1]
                continue
            end = 5 + length + 2
            if len(buf) < end:
                return
            (crc,) = struct.unpack_from("<H", buf, 5 + length)
            if crc != crc16(bytes(buf[2 : 5 + length])):
                self.rejected += 1
                del buf[:1]
                continue
            payload = bytes(buf[5 : 5 + length])
            del buf[:end]
            yield ftype, payload


class _BitReader:
    def __init__(self, data: bytes) -> None:
        self._v = int.from_bytes(data, "big")
        self._n = len(data) * 8
        self.pos = 0

    def get(self, nbits: int) -> int:
        if nbits == 0:
            return 0
        if self.pos + nbits > self._n:
            raise ValueError("bitstream ended early")
        self.pos += nbits
        return (self._v >> (self._n - self.pos)) & ((1 << nbits) - 1)

    def ones(self, limit: int) -> int:
        q = 0
        while q < limit and self.get(1):
            q += 1
        return q


def _get_stream(r: _BitReader, m: int, width: int) -> list[int]:
    mask = (1 << width) - 1
    v = r.get(width)
    out = [v]
    if m < 2:
        return out
    k = r.get(5)
    for _ in range(m - 1):
        q = r.ones(RICE_ESCAPE_Q)
        if q < RICE_ESCAPE_Q:
            z = (q << k) | r.get(k)
        else:
            z = r.get(width + 1)
        d = (z >> 1) ^ -(z & 1)
        v = (v + d) & mask
        out.append(v)
    return out


@dataclass
class DataBlock:
    seq: int
    t_first_us: int
    span_us: int
    flags: int
    ad_fs: int
    channel: list[int]
    code: list[int]
    iadc: list[int]

    @property
    def n(self) -> int:
        return len(self.channel)

    def times_us(self) -> list[int]:
        n = self.n
        if n < 2:
            return [self.t_first_us]
        return [self.t_first_us + (self.span_us * i) // (n - 1) for i in range(n)]


def decode_block(payload: bytes) -> DataBlock:
    if len(payload) < 18:
        raise ValueError("block too short")
    seq, t_first, span, n, flags, fs = struct.unpack_from("<HQIBBH", payload, 0)
    if not 1 <= n <= 48:
        raise ValueError(f"bad conversion count {n}")
    r = _BitReader(payload[18:])
    channel = [r.get(2) for _ in range(n)]
    code = [0] * n
    for c in range(4):
        idx = [i for i, ch in enumerate(channel) if ch == c]
        if idx:
            for i, v in zip(idx, _get_stream(r, len(idx), AD_WIDTH)):
                code[i] = v
    # With the tank PT off the block has no pressure stream: iadc is None per sample.
    iadc = [None] * n if flags & BLOCK_FLAG_NO_PRESSURE else _get_stream(r, n, IADC_WIDTH)
    return DataBlock(seq, t_first, span, flags, fs, channel, code, iadc)


@dataclass
class Status:
    version: int
    state: int
    outputs: int
    sync_flags: int
    board_us: int
    offset_us: int
    sync_age_ms: int
    fire_ms: int
    battery_v: float
    mcu_temp_c: float | None
    adc_temp_c: float | None
    vdda_v: float
    blocks_sent: int
    blocks_dropped: int
    tx_bytes: int
    rx_frames: int
    rx_rejected: int
    commands: int
    ad_errors: int
    ad_fs: int
    radio_result: int
    ad_restarts: int
    config_flags: int = 0

    @property
    def pressure_off(self) -> bool:
        return bool(self.config_flags & CFG_NO_PRESSURE)

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"State {self.state}")

    @property
    def time_synced(self) -> bool:
        return bool(self.sync_flags & 1)

    def output_on(self, cmd: str) -> bool:
        return bool(self.outputs & OUTPUT_BITS[cmd])


_STATUS = struct.Struct("<BBBBQqIIHhhHIIIHHHHHBB")
assert _STATUS.size == 60


# Firmware up to 2.4 stretched its battery reading by an old trim (x 14 / 13.2,
# - 0.1 V), which reads about 0.7 V too high (measured at the stand, 2026-12-10).
BATTERY_OLD_GAIN = 14.0 / 13.2
BATTERY_OLD_OFFSET = -0.1


def battery_volts(reported: float, firmware: "tuple[int, int] | None") -> float:
    """The battery voltage without that trim. firmware None: not known yet, old."""
    if reported <= 0 or (firmware is not None and firmware >= (2, 5)):
        return reported
    return max(0.0, (reported - BATTERY_OLD_OFFSET) / BATTERY_OLD_GAIN)


def decode_status(payload: bytes) -> Status:
    f = list(_STATUS.unpack_from(payload, 0))
    temp = lambda raw: None if raw == TEMP_UNKNOWN else raw / 10.0  # noqa: E731
    return Status(
        version=f[0], state=f[1], outputs=f[2], sync_flags=f[3], board_us=f[4], offset_us=f[5],
        sync_age_ms=f[6], fire_ms=f[7], battery_v=f[8] / 1000.0, mcu_temp_c=temp(f[9]),
        adc_temp_c=temp(f[10]), vdda_v=f[11] / 1000.0, blocks_sent=f[12], blocks_dropped=f[13],
        tx_bytes=f[14], rx_frames=f[15], rx_rejected=f[16], commands=f[17], ad_errors=f[18],
        ad_fs=f[19], radio_result=f[20], ad_restarts=f[21],
        config_flags=payload[60] if len(payload) > 60 else 0)


@dataclass
class Ack:
    seq: int
    cmd: str
    pin_on: bool
    result: int
    state: int


def decode_ack(payload: bytes) -> Ack:
    seq, cmd, pin, result, state = struct.unpack_from("<BBBBB", payload, 0)
    return Ack(seq, chr(cmd), bool(pin), result, state)


@dataclass
class Hello:
    version: int
    fw_major: int
    fw_minor: int
    radio_result: int
    baud: int
    profile: str = field(default="")


def decode_hello(payload: bytes) -> Hello:
    version, major, minor, radio, baud = struct.unpack_from("<BBBBI", payload, 0)
    profile = payload[8:24].split(b"\0", 1)[0].decode("ascii", "replace")
    return Hello(version, major, minor, radio, baud, profile)


def encode_command(seq: int, cmd: str, on: bool) -> bytes:
    if cmd not in OUTPUT_BITS:
        raise ValueError(f"unknown command {cmd!r}")
    if not 1 <= seq <= 255:
        raise ValueError("sequence must be 1..255")
    return frame(T_COMMAND, struct.pack("<BBB", seq, ord(cmd), 1 if on else 2))


def encode_time_sync(utc_us: int) -> bytes:
    return frame(T_TIME_SYNC, struct.pack("<Q", utc_us))


def encode_config(ad_fs: int, pressure_off: bool | None = None) -> bytes:
    """ad_fs 1..1023, or 0 to keep the board's FS; pressure_off None leaves
    the tank PT stream as it is."""
    if not 0 <= ad_fs <= 1023:
        raise ValueError("AD7193 FS must be 1..1023 (0 keeps it)")
    payload = struct.pack("<H", ad_fs)
    if pressure_off is not None:
        payload += bytes([CFG_NO_PRESSURE if pressure_off else 0])
    return frame(T_CONFIG, payload)
