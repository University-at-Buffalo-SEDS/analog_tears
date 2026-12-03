"""The HTFP UI's connection to the ground station (GS).

Contract: GroundStation26 docs/integration/htfp-live-ingest.md and
docs/integration/external-board-sd-format.md.

One background thread (GsClient) does all GS traffic:

* Live ingest: POST /api/ingest/live/HTFP every ~150 ms with the samples
  queued since the last batch (an empty batch is a heartbeat). Needs a token
  with upload_board_data (a board data upload token, gsu1.…). Resends after
  429/503 are safe: the GS drops everything at or before last_accepted_utc_ms.
* Launch clock: every ingest reply carries launch_clock and t0_utc_ms. Without
  an upload token, GET /api/launch_clock (view_data token) is polled instead.
* Network time: every reply carries server_utc_ms; with the request's round
  trip that gives the GS network clock (the sample with the smallest round
  trip of the last 10, none over 200 ms). Without an upload token,
  GET /api/network_time is used the same way. Samples and the board's
  TIME_SYNC are on this clock, so HTFP rows line up with the GS's.
* Launch-file upload: POST /api/board_sd/uploads?filename=… with the raw CSV
  (upload token), retried after network errors, 429 and 5xx; 422 (invalid) is
  final.

Tokens come from the environment or files and are never logged.
"""
from __future__ import annotations

import http.client
import json
import os
import threading
import time
import urllib.parse
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

SCHEMA = "gs26.htfp-live.v1"
BATCH_PERIOD_S = 0.15
MAX_BATCH = 1000
BUFFER_SAMPLES = 10_000          # ~10 s at 1 kHz; the SD upload is the complete record
CLOCK_MAX_RTT_MS = 200.0
CLOCK_SAMPLES = 10


@dataclass
class GsClock:
    kind: str                       # idle | t_minus | t_plus
    t0_net_ms: Optional[float]      # T0 on the GS network clock, None when idle


def t0_from_clock(msg: dict, now_net_ms: float, t0_utc_ms: Optional[float] = None) -> GsClock:
    """T0 from a launch_clock object (htfp-live-ingest.md section 4):
    t_minus: anchor + duration (duration = countdown length); t_plus: anchor.
    The simulator's anchorless form: now + remaining / now - elapsed."""
    kind = str((msg or {}).get("kind") or "idle")
    if kind not in ("t_minus", "t_plus"):
        return GsClock("idle", None)
    if t0_utc_ms is not None:
        return GsClock(kind, float(t0_utc_ms))
    anchor = msg.get("anchor_timestamp_ms")
    duration = msg.get("duration_ms")
    if kind == "t_minus":
        if anchor is not None:
            return GsClock(kind, float(anchor + (duration or 0)))
        if duration is not None:
            return GsClock(kind, now_net_ms + duration)
    else:
        if anchor is not None:
            return GsClock(kind, float(anchor))
        if duration is not None:
            return GsClock(kind, now_net_ms - duration)
    return GsClock("idle", None)


def read_token(token_file: Optional[str], env: str = "HTFP_GS_TOKEN") -> Optional[str]:
    tok = os.environ.get(env)
    if not tok and token_file:
        try:
            tok = Path(token_file).expanduser().read_text(encoding="utf-8").strip()
        except OSError:
            tok = None
    return tok or None


class NetworkClock:
    """GS network time = host time + offset, from (request, reply, server) samples."""

    def __init__(self, host_ms: Callable[[], float] = lambda: time.time() * 1000.0) -> None:
        self.host_ms = host_ms
        self._samples: deque[tuple[float, float]] = deque(maxlen=CLOCK_SAMPLES)  # (rtt, offset)
        self.valid_since_host_ms: Optional[float] = None

    def add(self, t_send_host_ms: float, t_recv_host_ms: float, server_ms: float) -> None:
        rtt = t_recv_host_ms - t_send_host_ms
        if rtt < 0 or rtt > CLOCK_MAX_RTT_MS:
            return
        self._samples.append((rtt, server_ms - (t_send_host_ms + t_recv_host_ms) / 2.0))
        if self.valid_since_host_ms is None:
            self.valid_since_host_ms = t_recv_host_ms

    @property
    def valid(self) -> bool:
        return bool(self._samples)

    @property
    def offset_ms(self) -> Optional[float]:
        if not self._samples:
            return None
        return min(self._samples)[1]

    def now_ms(self) -> Optional[float]:
        off = self.offset_ms
        return None if off is None else self.host_ms() + off

    def to_host_ms(self, net_ms: float) -> Optional[float]:
        off = self.offset_ms
        return None if off is None else net_ms - off

    def settled(self, seconds: float) -> bool:
        """Valid for at least `seconds` (the board's own sync window must
        have caught up before its timestamps count as network time)."""
        return (self.valid_since_host_ms is not None
                and self.host_ms() - self.valid_since_host_ms >= seconds * 1000.0)


class _Http:
    """A kept-alive HTTP(S) connection to the GS."""

    def __init__(self, base_url: str, timeout: float = 2.0) -> None:
        u = urllib.parse.urlsplit(base_url)
        if u.scheme not in ("http", "https") or not u.hostname:
            raise ValueError(f"GS URL must be http(s)://host[:port]: {base_url!r}")
        self._https = u.scheme == "https"
        self._host = u.hostname
        self._port = u.port
        self._prefix = u.path.rstrip("/")
        self._timeout = timeout
        self._conn: Optional[http.client.HTTPConnection] = None

    def request(self, method: str, path: str, token: Optional[str], body: Optional[bytes] = None,
                content_type: Optional[str] = None, timeout: Optional[float] = None) -> tuple[int, bytes, dict]:
        headers = {"Accept": "application/json", "Connection": "keep-alive"}
        if token:
            headers["Authorization"] = f"Bearer {token}"
        if content_type:
            headers["Content-Type"] = content_type
        for attempt in (0, 1):
            if self._conn is None:
                cls = http.client.HTTPSConnection if self._https else http.client.HTTPConnection
                self._conn = cls(self._host, self._port, timeout=timeout or self._timeout)
            try:
                self._conn.timeout = timeout or self._timeout
                self._conn.request(method, self._prefix + path, body=body, headers=headers)
                r = self._conn.getresponse()
                data = r.read()
                return r.status, data, {k.lower(): v for k, v in r.getheaders()}
            except (http.client.HTTPException, OSError):
                self.close()
                if attempt:
                    raise
        raise OSError("unreachable")

    def close(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None


@dataclass
class LiveSample:
    utc_ms: int
    kg1000: float
    kg50: Optional[float]   # None: no calibrated 50 kg cell (batch says kg50_absent)
    load_kg: float
    pressure_psi: Optional[float]   # the HTFP PT, sent as tank_psi or chamber_psi by its role


class GsClient(threading.Thread):
    def __init__(self, base_url: str, *, upload_token: Optional[str], view_token: Optional[str],
                 on_clock: Callable[[GsClock, dict], None],
                 on_upload: Callable[[dict], None] = lambda d: None,
                 stream_id: Optional[str] = None, http: Optional[_Http] = None,
                 host_ms: Callable[[], float] = lambda: time.time() * 1000.0,
                 sleep: Optional[Callable[[float], None]] = None) -> None:
        super().__init__(daemon=True, name="gs-client")
        self._http = http or _Http(base_url)
        self._upload_token = upload_token
        self._view_token = view_token
        self._on_clock = on_clock
        self._on_upload = on_upload
        self.clock = NetworkClock(host_ms)
        self._host_ms = host_ms
        self._stop = threading.Event()
        self._sleep = sleep or (lambda s: self._stop.wait(s))
        self._lock = threading.Lock()
        self._live: deque[LiveSample] = deque(maxlen=BUFFER_SAMPLES)
        self._last_queued_ms = -1
        self._pressure_role = "ox_tank"
        self.kg50_absent = False
        self.stream_id = stream_id or f"htfp-{int(host_ms())}"
        self._seq = 0
        self._uploads: deque[tuple[Path, float]] = deque()  # (path, not before host ms)
        self.status: dict = {"ok": False, "label": "connecting"}
        self.tank_pressure_source: Optional[dict] = None
        self.totals = {"accepted": 0, "duplicates": 0, "out_of_range": 0, "refused": 0}
        self._next_view_clock_ms = 0.0

    # -- called from the worker thread ------------------------------------
    def stop(self) -> None:
        self._stop.set()

    @property
    def pressure_role(self) -> str:
        return self._pressure_role

    @pressure_role.setter
    def pressure_role(self, role: str) -> None:
        """ox_tank | chamber | off. Queued samples lose their pressure on a
        change: it was measured under the old role."""
        if role not in ("ox_tank", "chamber", "off"):
            raise ValueError(role)
        with self._lock:
            if role != self._pressure_role:
                for s in self._live:
                    s.pressure_psi = None
            self._pressure_role = role

    @property
    def tank_pressure_disabled(self) -> bool:
        return self._pressure_role != "ox_tank"

    def queue_samples(self, samples: list[LiveSample]) -> None:
        if not self._upload_token:
            return
        with self._lock:
            for s in samples:
                if s.utc_ms > self._last_queued_ms:  # strictly increasing ms
                    self._live.append(s)
                    self._last_queued_ms = s.utc_ms

    def queue_upload(self, path: Path) -> None:
        with self._lock:
            self._uploads.append((Path(path), 0.0))

    # -- thread ------------------------------------------------------------
    def run(self) -> None:
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                self.step()
            except Exception as e:  # never let the GS link take the UI down
                self._set_status(False, f"error ({type(e).__name__})")
            self._sleep(max(0.0, BATCH_PERIOD_S - (time.monotonic() - started)))
        self._http.close()

    def step(self) -> None:
        if self._upload_token:
            self._post_live()
        elif self._view_token:
            self._poll_view()
        else:
            self._set_status(False, "no token")
        self._do_uploads()

    def _set_status(self, ok: bool, label: str) -> None:
        self.status = {"ok": ok, "label": label}

    def _timed(self, method: str, path: str, token: Optional[str], body: Optional[bytes] = None,
               content_type: Optional[str] = None):
        t0 = self._host_ms()
        status, data, headers = self._http.request(method, path, token, body, content_type)
        return status, data, headers, t0, self._host_ms()

    def _post_live(self) -> None:
        with self._lock:
            batch = list(self._live)[:MAX_BATCH] if self.clock.valid else []
        self._seq += 1
        body = {"schema": SCHEMA, "source": "HTFP", "stream_id": self.stream_id, "seq": self._seq,
                "tank_pressure_disabled": self.tank_pressure_disabled,
                "kg50_absent": bool(self.kg50_absent),
                "samples": [self._sample_json(s, self._pressure_role) for s in batch]}
        if self._pressure_role == "chamber":
            # Only when needed: stations before pressure_role refuse unknown
            # fields, and ox_tank / off are the defaults it implies.
            body["pressure_role"] = "chamber"
        try:
            status, data, headers, t_send, t_recv = self._timed(
                "POST", "/api/ingest/live/HTFP", self._upload_token, json.dumps(body).encode(), "application/json")
        except OSError as e:
            self._set_status(False, f"unreachable ({type(e).__name__})")
            return
        if status in (401, 403):
            self._set_status(False, "sign-in needed" if status == 401 else "no permission")
            return
        try:
            reply = json.loads(data.decode("utf-8")) if data else {}
        except ValueError:
            reply = {}
        if isinstance(reply.get("server_utc_ms"), (int, float)):
            self.clock.add(t_send, t_recv, reply["server_utc_ms"])
        if "launch_clock" in reply:
            now_net = self.clock.now_ms() or t_recv
            self._on_clock(t0_from_clock(reply.get("launch_clock") or {}, now_net, reply.get("t0_utc_ms")),
                           {"ok": True})
        if reply.get("tank_pressure_source") is not None:
            self.tank_pressure_source = reply["tank_pressure_source"]
        last = reply.get("last_accepted_utc_ms")
        if isinstance(last, (int, float)):
            with self._lock:
                while self._live and self._live[0].utc_ms <= last:
                    self._live.popleft()
        for k in ("accepted", "duplicates", "out_of_range"):
            self.totals[k] += int(reply.get(k) or 0)
        code = reply.get("code")
        if status == 200:
            self._set_status(True, "streaming" if batch else "connected")
        elif status == 409 and code == "clock_skew":
            # Our clock is off: drop what was sent with it, resync from this reply.
            with self._lock:
                for _ in range(len(batch)):
                    if self._live:
                        self._live.popleft()
            self.totals["refused"] += 1
            self._set_status(False, "clock skew; resyncing")
        elif status == 409 and code == "not_primary":
            self._set_status(False, "not the primary station")
        elif status in (429, 503):
            self._set_status(True, "GS busy; resending")  # keep the buffer, resend next time
        elif status in (400, 413):
            with self._lock:
                self._live.clear()
            self.totals["refused"] += 1
            self._set_status(False, f"refused ({code or status})")
        else:
            self._set_status(False, f"HTTP {status}")

    @staticmethod
    def _sample_json(s: LiveSample, role: str = "ox_tank") -> dict:
        d = {"utc_ms": int(s.utc_ms), "kg1000": round(s.kg1000, 4), "load_kg": round(s.load_kg, 4)}
        if s.kg50 is not None:
            d["kg50"] = round(s.kg50, 4)
        if s.pressure_psi is not None and role != "off":
            d["chamber_psi" if role == "chamber" else "tank_psi"] = round(s.pressure_psi, 3)
        return d

    def _poll_view(self) -> None:
        try:
            if self._host_ms() >= self._next_view_clock_ms or not self.clock.valid:
                status, data, _, t_send, t_recv = self._timed("GET", "/api/network_time", self._view_token)
                if status == 200:
                    self.clock.add(t_send, t_recv, json.loads(data)["timestamp_ms"])
                    self._next_view_clock_ms = t_recv + (6000.0 if len(self.clock._samples) >= 5 else 0.0)
            status, data, _, _, t_recv = self._timed("GET", "/api/launch_clock", self._view_token)
        except (OSError, ValueError, KeyError) as e:
            self._set_status(False, f"unreachable ({type(e).__name__})")
            return
        if status in (401, 403):
            self._set_status(False, "sign-in needed" if status == 401 else "no permission")
            return
        if status != 200:
            self._set_status(False, f"HTTP {status}")
            return
        msg = json.loads(data)
        self._on_clock(t0_from_clock(msg, self.clock.now_ms() or t_recv), {"ok": True})
        self._set_status(True, "connected (view only)")

    def _do_uploads(self) -> None:
        if not self._upload_token:
            return
        with self._lock:
            if not self._uploads or self._uploads[0][1] > self._host_ms():
                return
            path, _ = self._uploads.popleft()
        try:
            body = path.read_bytes()
        except OSError as e:
            self._on_upload({"file": path.name, "status": "error", "message": f"cannot read: {e}"})
            return
        q = urllib.parse.urlencode({"filename": path.name})
        try:
            status, data, headers = self._http.request("POST", f"/api/board_sd/uploads?{q}", self._upload_token,
                                                       body, "text/csv", timeout=60.0)
        except OSError as e:
            self._retry(path, 10.0, f"unreachable ({type(e).__name__}); retrying")
            return
        try:
            reply = json.loads(data.decode("utf-8"))
        except ValueError:
            reply = {"message": data.decode("utf-8", "replace")[:200]}
        if status in (200, 202, 422):
            self._on_upload({"file": path.name, "http": status, **reply})
        elif status in (429, 507) or status >= 500:
            self._retry(path, 30.0 if status == 429 else 10.0, f"HTTP {status}; retrying")
        else:
            self._on_upload({"file": path.name, "http": status, "status": "error",
                             "message": reply.get("message") or f"HTTP {status}"})

    def _retry(self, path: Path, after_s: float, message: str) -> None:
        with self._lock:
            self._uploads.append((path, self._host_ms() + after_s * 1000.0))
        self._on_upload({"file": path.name, "status": "retrying", "message": message})
