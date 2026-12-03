"""SiK radio check for the UI's local RFD900 (docs/link-protocol.md, "Radio profile").

The same steps the board runs at boot: find the modem with `+++`, require a SiK
banner, read ATI5 and match registers by NAME, write the targets that differ,
save and reboot, then verify at the profile baud.

`check_modem(port, profile)` works on any pyserial-like object with a settable
`baudrate` and `timeout`, `write()`, `read()` and `reset_input_buffer()`.
"""
from __future__ import annotations

import json
import re
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

OK = "ok"
FIXED = "fixed"
NO_MODEM = "no_modem"
NOT_SIK = "not_sik"
MISMATCH = "mismatch"
SKIPPED = "skipped"

RESULT_LABELS = {OK: "ok", FIXED: "fixed", NO_MODEM: "no modem", NOT_SIK: "not SiK",
                 MISMATCH: "mismatch", SKIPPED: "skipped"}

_PARAM_RE = re.compile(r"S(\d+)\s*:\s*([A-Z0-9_]+)\s*=\s*(-?\d+)")


@dataclass
class RadioProfile:
    name: str
    serial_baud: int
    probe_bauds: list[int]
    targets: dict[str, int]
    report_only: list[str] = field(default_factory=list)
    guard_ms: int = 1100
    reply_timeout_ms: int = 1000

    @classmethod
    def load(cls, path: str | Path) -> "RadioProfile":
        d = json.loads(Path(path).read_text())
        return cls(name=str(d.get("name", "")), serial_baud=int(d["serial_baud"]),
                   probe_bauds=[int(b) for b in d.get("probe_bauds", [])],
                   targets={str(k): int(v) for k, v in d.get("targets", {}).items()},
                   report_only=[str(x) for x in d.get("report_only", [])],
                   guard_ms=int(d.get("guard_ms", 1100)), reply_timeout_ms=int(d.get("reply_timeout_ms", 1000)))


@dataclass
class CheckResult:
    result: str
    baud: int | None = None          # baud the modem answered at first
    final_baud: int | None = None    # baud the port is left at
    banner: str = ""
    params: dict[str, int] = field(default_factory=dict)
    changed: dict[str, tuple[int, int]] = field(default_factory=dict)  # name -> (old, new)
    mismatches: dict[str, tuple[int | None, int]] = field(default_factory=dict)  # name -> (got, want)
    missing: list[str] = field(default_factory=list)  # target names the modem does not list
    log: list[str] = field(default_factory=list)

    @property
    def label(self) -> str:
        return RESULT_LABELS.get(self.result, self.result)

    @property
    def ok(self) -> bool:
        return self.result in (OK, FIXED)

    def summary(self) -> str:
        parts = [self.label]
        if self.final_baud:
            parts.append(f"{self.final_baud} baud")
        if self.changed:
            parts.append("set " + ", ".join(f"{k}={v[1]}" for k, v in self.changed.items()))
        if self.mismatches:
            parts.append("mismatch " + ", ".join(f"{k}={g} want {w}" for k, (g, w) in self.mismatches.items()))
        return "; ".join(parts)


def parse_ati5(text: str) -> dict[str, tuple[int, int]]:
    """ATI5 lines `S<n>:<NAME>=<value>` -> {NAME: (n, value)}."""
    out: dict[str, tuple[int, int]] = {}
    for m in _PARAM_RE.finditer(text):
        out[m.group(2)] = (int(m.group(1)), int(m.group(3)))
    return out


class _Session:
    def __init__(self, port, profile: RadioProfile, sleep, clock, log) -> None:
        self.port = port
        self.profile = profile
        self.sleep = sleep
        self.clock = clock
        self.log = log

    def _read_reply(self, timeout_s: float, done: Callable[[str], bool] | None = None,
                    idle_s: float = 0.15) -> str:
        buf = bytearray()
        start = self.clock()
        last_rx = None
        old_timeout = getattr(self.port, "timeout", None)
        try:
            self.port.timeout = 0.05
            while True:
                chunk = self.port.read(256)
                now = self.clock()
                if chunk:
                    buf += chunk
                    last_rx = now
                    if done is not None and done(buf.decode("ascii", "replace")):
                        break
                elif last_rx is not None and now - last_rx >= idle_s:
                    break
                if now - start >= timeout_s:
                    break
        finally:
            try:
                self.port.timeout = old_timeout
            except Exception:
                pass
        return buf.decode("ascii", "replace")

    @staticmethod
    def _has_ok(text: str) -> bool:
        return any(line.strip() == "OK" for line in text.replace("\r", "\n").split("\n"))

    def at(self, cmd: str, *, expect_ok: bool = False) -> str:
        try:
            self.port.reset_input_buffer()
        except Exception:
            pass
        self.port.write((cmd + "\r").encode("ascii"))
        timeout = self.profile.reply_timeout_ms / 1000.0
        reply = self._read_reply(timeout, self._has_ok if expect_ok else None)
        self.log(f"{cmd} -> {reply.strip()!r}")
        return reply

    def enter_command_mode(self, baud: int) -> bool:
        guard = self.profile.guard_ms / 1000.0
        self.port.baudrate = baud
        try:
            self.port.reset_input_buffer()
        except Exception:
            pass
        self.sleep(guard)
        self.port.write(b"+++")
        self.sleep(guard)
        reply = self._read_reply(self.profile.reply_timeout_ms / 1000.0, self._has_ok)
        if self._has_ok(reply):
            self.log(f"+++ at {baud}: OK")
            return True
        # Already in command mode (a previous check was interrupted): the +++
        # went into the command line, so end that line and ask AT.
        self.port.write(b"\r")
        self._read_reply(0.3)
        if self._has_ok(self.at("AT", expect_ok=True)):
            self.log(f"AT at {baud}: already in command mode")
            return True
        self.log(f"+++ at {baud}: no answer")
        return False


def check_modem(port, profile: RadioProfile, *, sleep: Callable[[float], None] = time.sleep,
                clock: Callable[[], float] = time.monotonic) -> CheckResult:
    res = CheckResult(NO_MODEM)
    s = _Session(port, profile, sleep, clock, res.log.append)
    original_baud = getattr(port, "baudrate", None)

    bauds = [profile.serial_baud] + [b for b in profile.probe_bauds if b != profile.serial_baud]
    for b in bauds:
        if s.enter_command_mode(b):
            res.baud = b
            break
    if res.baud is None:
        if original_baud is not None:
            port.baudrate = original_baud
        res.final_baud = original_baud
        return res

    res.banner = s.at("ATI").strip()
    if "SiK" not in res.banner:
        res.result = NOT_SIK
        s.at("ATO")
        res.final_baud = res.baud
        return res

    params = parse_ati5(s.at("ATI5"))
    res.params = {k: v for k, (_, v) in params.items()}
    failed = False
    for name, want in profile.targets.items():
        if name not in params:
            res.missing.append(name)
            continue
        num, got = params[name]
        if got == want:
            continue
        if s._has_ok(s.at(f"ATS{num}={want}", expect_ok=True)):
            res.changed[name] = (got, want)
        else:
            res.mismatches[name] = (got, want)
            failed = True

    if not res.changed and not failed:
        s.at("ATO")
        res.result = OK
        res.final_baud = res.baud
        return res

    if res.changed:
        if not s._has_ok(s.at("AT&W", expect_ok=True)):
            failed = True
            res.log.append("AT&W was not acknowledged")
        else:
            port.write(b"ATZ\r")
            s.sleep(1.5)  # the modem reboots at the new serial speed
            if not s.enter_command_mode(profile.serial_baud):
                res.result = MISMATCH
                res.final_baud = profile.serial_baud
                res.log.append("modem did not answer at the profile baud after ATZ")
                return res
            verify = parse_ati5(s.at("ATI5"))
            res.params = {k: v for k, (_, v) in verify.items()}
            for name, want in profile.targets.items():
                if name in verify and verify[name][1] != want:
                    res.mismatches[name] = (verify[name][1], want)
                    failed = True
    s.at("ATO")
    res.final_baud = port.baudrate
    res.result = MISMATCH if failed else FIXED
    return res
