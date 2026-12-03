"""Connection to the ground station (GS): follow its launch clock.

When the GS operator launches, the GS launch clock goes to T-minus (or
T-plus). The HTFP UI then opens its launch file on the same window as the
DAQ's launch file: from T0 - 15 s (with the in-memory pre-roll) until T0 + 20 s,
or later if the HTFP's own firing sequence is still running.

GET {gs}/api/launch_clock (Bearer token with view permission) answers
{"kind": "idle"|"t_minus"|"t_plus", "anchor_timestamp_ms": ..., "duration_ms": ...}.
As presented by the GS (backend telemetry_task/procedure_clock.rs) t_minus
carries the ms left to T0 and t_plus the ms since T0, with no anchor; a raw
clock carries the anchor (t_minus: anchor + duration = T0, or anchor alone =
T0; t_plus: anchor = T0). Both are accepted.

The token is read from HTFP_GS_TOKEN or a file and never logged.
"""
from __future__ import annotations

import json
import os
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional


@dataclass
class GsClock:
    kind: str                 # idle | t_minus | t_plus
    t0_utc_s: Optional[float]  # host-clock UTC of T0, None when idle


def t0_from_clock(msg: dict, now_utc_s: float) -> GsClock:
    kind = str(msg.get("kind") or "idle")
    anchor = msg.get("anchor_timestamp_ms")
    duration = msg.get("duration_ms")
    if kind == "t_minus":
        if anchor is not None and duration is not None:
            return GsClock(kind, (anchor + duration) / 1000.0)
        if anchor is not None:
            return GsClock(kind, anchor / 1000.0)
        if duration is not None:
            return GsClock(kind, now_utc_s + duration / 1000.0)
    elif kind == "t_plus":
        if anchor is not None:
            return GsClock(kind, anchor / 1000.0)
        if duration is not None:
            return GsClock(kind, now_utc_s - duration / 1000.0)
    return GsClock("idle", None)


def read_token(token_file: Optional[str]) -> Optional[str]:
    tok = os.environ.get("HTFP_GS_TOKEN")
    if not tok and token_file:
        try:
            tok = Path(token_file).expanduser().read_text(encoding="utf-8").strip()
        except OSError:
            tok = None
    return tok or None


class GsLaunchClock(threading.Thread):
    """Polls the GS launch clock and reports (GsClock, status dict)."""

    POLL_S = 0.5

    def __init__(self, base_url: str, token: Optional[str],
                 on_update: Callable[[GsClock, dict], None], *,
                 fetch: Optional[Callable[[str, dict], dict]] = None,
                 utc_now: Callable[[], float] = time.time) -> None:
        super().__init__(daemon=True, name="gs-launch-clock")
        self.url = base_url.rstrip("/") + "/api/launch_clock"
        self._token = token
        self._on_update = on_update
        self._fetch = fetch or self._http_get
        self._utc_now = utc_now
        self._stop = threading.Event()

    def stop(self) -> None:
        self._stop.set()

    @staticmethod
    def _http_get(url: str, headers: dict) -> dict:
        req = urllib.request.Request(url, headers=headers)
        with urllib.request.urlopen(req, timeout=2.0) as r:
            return json.loads(r.read().decode("utf-8"))

    def poll_once(self) -> tuple[GsClock, dict]:
        headers = {"Accept": "application/json"}
        if self._token:
            headers["Authorization"] = f"Bearer {self._token}"
        try:
            msg = self._fetch(self.url, headers)
            clock = t0_from_clock(msg, self._utc_now())
            return clock, {"ok": True, "label": "connected" if clock.kind == "idle" else clock.kind}
        except urllib.error.HTTPError as e:
            label = {401: "sign-in needed", 403: "no permission"}.get(e.code, f"HTTP {e.code}")
            return GsClock("idle", None), {"ok": False, "label": label}
        except Exception as e:  # network, JSON
            return GsClock("idle", None), {"ok": False, "label": f"unreachable ({type(e).__name__})"}

    def run(self) -> None:
        while not self._stop.is_set():
            clock, status = self.poll_once()
            try:
                self._on_update(clock, status)
            except Exception:
                pass
            self._stop.wait(self.POLL_S)
