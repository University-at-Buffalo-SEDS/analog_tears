"""The HTFP UI's connection to the ground station (GS).

Contract: GroundStation26 docs/integration/htfp-live-ingest.md and
docs/integration/external-board-sd-format.md.

One background thread (GsClient) does all GS traffic:

* Live ingest: POST /api/ingest/live/HTFP every ~150 ms with the samples
  queued since the last batch (an empty batch is a heartbeat). Needs a token
  with upload_board_data (a board data upload token, gsu1.…). Resends after
  429/503 are safe: the GS drops everything at or before last_accepted_utc_ms.
* Pacing: at most SAMPLES_PER_S (token bucket, BURST_S credit) and one batch
  per BATCH_PERIOD_S, or 80 % of a reply's advertised limits.
* Station features (reply `features`): the absent flags and per-field
  omission go only to a station that lists them; others get the older shape
  (complete samples, no new fields: they refuse unknown fields).
* Absent channels: every batch says kg50_absent, kg1000_absent and
  pressure_absent (the channel has no calibration or is in fault); an absent
  channel's fields are left out of every sample, as is any value that is not
  finite (the rest of the sample still goes). A batch never mixes flag
  states. Fields the station reports nulled as out of range
  (<field>_out_of_range) show in the status.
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
* Backoff: 429 and 503 replies (live and upload) wait retry_after_ms (or the
  Retry-After header, seconds; live: else 250 ms doubling to 4 s) before the
  next try; 409 stream_conflict (another
  HTFP is streaming to the station) keeps the buffer and retries after
  retry_after_ms (2 s).

TLS (https:// station URLs, TlsOptions): verify normally (system CAs, or
--gs-ca-file); or pin the station's leaf certificate by its SHA-256
fingerprint (from pairing, gs_pairing.py): accepted iff the fingerprint
matches, whatever its CA and host name; or ignore the certificate
(--gs-insecure-tls, logged as a warning). http:// is unchanged.

Tokens come from pairing, the environment or files and are never logged.
"""
from __future__ import annotations

import hashlib
import http.client
import json
import logging
import math
import os
import ssl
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
STREAMING_HOLD_MS = 2000.0        # "streaming" while a batch with samples went out this recently
SETTLE_S = 20.0                  # rows count as network time this long after the clock first synced
STREAM_CONFLICT_RETRY_MS = 2000.0
NULLED_HOLD_MS = 3000.0
# Pacing. The station takes at most 20 batches and 2500 samples per second
# (429 rate_limited) and answers 503 busy while its recorder is loaded. The
# client stays under that with margin: samples through a token bucket of
# SAMPLES_PER_S with BURST_S of credit (so any one second carries at most
# SAMPLES_PER_S * (1 + BURST_S) = 2400), at most BATCHES_PER_S posts. A reply
# advertising limits {batches_per_s, samples_per_s} replaces the defaults,
# times LIMIT_MARGIN.
SAMPLES_PER_S = 2000.0
BATCHES_PER_S = 1.0 / BATCH_PERIOD_S     # 6.7, under the 10/s cap
MAX_BATCHES_PER_S = 10.0
BURST_S = 0.2
LIMIT_MARGIN = 0.8
BACKOFF_MIN_MS = 250.0           # 429/503 without retry_after_ms: doubling up to BACKOFF_MAX_MS
BACKOFF_MAX_MS = 4000.0
# Station features (reply `features`) that allow the newer sample shape;
# without them the client sends what every station accepts.
FEATURES = ("kg1000_absent", "pressure_absent", "per_field_validation")           # show "station nulled: …" this long after a reply reported it

log = logging.getLogger("htfp.gs")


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


def normalize_fingerprint(text: Optional[str]) -> Optional[str]:
    """A SHA-256 certificate fingerprint as 64 lower-case hex digits
    (accepts colons, spaces and upper case); None for an empty value.
    Raises ValueError for anything else."""
    if text is None:
        return None
    h = "".join(ch for ch in str(text) if ch not in ": \t").lower()
    if not h:
        return None
    if len(h) != 64 or any(ch not in "0123456789abcdef" for ch in h):
        raise ValueError("a SHA-256 fingerprint is 64 hex digits")
    return h


def short_fingerprint(fp: Optional[str]) -> str:
    """ab:cd:ef:01…  for display."""
    if not fp:
        return "—"
    return ":".join(fp[i:i + 2] for i in range(0, 8, 2)) + "…" + fp[-4:]


@dataclass(frozen=True)
class TlsOptions:
    """How an https:// station's certificate is checked.

    insecure: not checked at all (the operator chose "Ignore certificate").
    pin_sha256: accepted iff the leaf certificate's SHA-256 matches (pairing).
    Otherwise verified normally, against ca_file when given, else the system CAs."""
    insecure: bool = False
    ca_file: Optional[str] = None
    pin_sha256: Optional[str] = None

    @property
    def mode(self) -> str:
        return "insecure" if self.insecure else "pinned" if self.pin_sha256 else "verify"

    def describe(self) -> str:
        if self.insecure:
            return "certificate IGNORED (insecure)"
        if self.pin_sha256:
            return f"pinned certificate SHA-256 {short_fingerprint(self.pin_sha256)}"
        if self.ca_file:
            return f"verified against {Path(self.ca_file).name}"
        return "verified (system CAs)"

    def context(self) -> ssl.SSLContext:
        if self.insecure or self.pin_sha256:
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
            ctx.check_hostname = False
            ctx.verify_mode = ssl.CERT_NONE      # the pin is checked after the handshake
            return ctx
        return ssl.create_default_context(cafile=self.ca_file)


class CertificateMismatch(ssl.SSLCertVerificationError):
    """The station's certificate is not the pinned one."""


class _HttpsConnection(http.client.HTTPSConnection):
    """HTTPSConnection that records the leaf certificate's SHA-256 and, with a
    pin, refuses any other certificate."""

    def __init__(self, host, port=None, *, pin_sha256: Optional[str] = None, **kw) -> None:
        super().__init__(host, port, **kw)
        self._pin = pin_sha256
        self.peer_sha256: Optional[str] = None

    def connect(self) -> None:
        super().connect()
        der = self.sock.getpeercert(binary_form=True) or b""
        self.peer_sha256 = hashlib.sha256(der).hexdigest()
        if self._pin and self.peer_sha256 != self._pin:
            self.sock.close()
            self.sock = None
            raise CertificateMismatch(
                f"the station's certificate SHA-256 {short_fingerprint(self.peer_sha256)} is not the pinned "
                f"{short_fingerprint(self._pin)} (re-pair if the station's certificate changed)")


def tls_error_label(e: BaseException) -> Optional[str]:
    """A short status for a TLS failure, None for other errors."""
    if isinstance(e, CertificateMismatch):
        return "certificate does not match the paired station (re-pair?)"
    if isinstance(e, ssl.SSLCertVerificationError):
        return "certificate not trusted (pair to pin it, give a CA file, or ignore it)"
    if isinstance(e, ssl.SSLError):
        return f"TLS error ({getattr(e, 'reason', None) or type(e).__name__})"
    return None


def retry_after_ms(reply: dict, headers: dict, default: float = 0.0) -> float:
    """retry_after_ms from the reply body, else the Retry-After header (seconds)."""
    v = (reply or {}).get("retry_after_ms")
    if isinstance(v, (int, float)) and not isinstance(v, bool) and v >= 0:
        return float(v)
    h = (headers or {}).get("retry-after")
    if h is not None:
        try:
            return max(0.0, float(h) * 1000.0)
        except ValueError:
            pass
    return default


class _Http:
    """A kept-alive HTTP(S) connection to the GS."""

    def __init__(self, base_url: str, timeout: float = 2.0, tls: Optional[TlsOptions] = None) -> None:
        u = urllib.parse.urlsplit(base_url)
        if u.scheme not in ("http", "https") or not u.hostname:
            raise ValueError(f"GS URL must be http(s)://host[:port]: {base_url!r}")
        self._https = u.scheme == "https"
        self._host = u.hostname
        self._port = u.port
        self._prefix = u.path.rstrip("/")
        self._timeout = timeout
        self.tls = tls or TlsOptions()
        self._ctx: Optional[ssl.SSLContext] = self.tls.context() if self._https else None
        self._conn: Optional[http.client.HTTPConnection] = None
        self.peer_sha256: Optional[str] = None    # the last https peer's leaf certificate

    def request(self, method: str, path: str, token: Optional[str], body: Optional[bytes] = None,
                content_type: Optional[str] = None, timeout: Optional[float] = None) -> tuple[int, bytes, dict]:
        headers = {"Accept": "application/json", "Connection": "keep-alive"}
        if token:
            headers["Authorization"] = f"Bearer {token}"
        if content_type:
            headers["Content-Type"] = content_type
        for attempt in (0, 1):
            if self._conn is None:
                if self._https:
                    self._conn = _HttpsConnection(self._host, self._port, timeout=timeout or self._timeout,
                                                  context=self._ctx, pin_sha256=self.tls.pin_sha256)
                else:
                    self._conn = http.client.HTTPConnection(self._host, self._port,
                                                            timeout=timeout or self._timeout)
            try:
                self._conn.timeout = timeout or self._timeout
                self._conn.request(method, self._prefix + path, body=body, headers=headers)
                if isinstance(self._conn, _HttpsConnection):
                    self.peer_sha256 = self._conn.peer_sha256
                r = self._conn.getresponse()
                data = r.read()
                return r.status, data, {k.lower(): v for k, v in r.getheaders()}
            except ssl.SSLCertVerificationError:
                self.close()        # a certificate does not get better on a retry
                raise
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


@dataclass(frozen=True)
class GsConfig:
    """Everything GsClient needs to reach one station."""
    url: str
    upload_token: Optional[str] = None
    view_token: Optional[str] = None
    tls: TlsOptions = TlsOptions()
    station_name: Optional[str] = None

    def __repr__(self) -> str:      # never the tokens
        return (f"GsConfig(url={self.url!r}, upload_token={'set' if self.upload_token else None}, "
                f"view_token={'set' if self.view_token else None}, tls={self.tls.mode})")


@dataclass
class LiveSample:
    """One live sample. A None or non-finite value is left out of the
    sample; the absent flags say a channel has no value at all (no
    calibration, or in fault) and become the batch's kg50_absent /
    kg1000_absent / pressure_absent."""
    utc_ms: int
    kg1000: Optional[float]
    kg50: Optional[float]   # None: no calibrated 50 kg cell (batch says kg50_absent)
    load_kg: Optional[float]
    pressure_psi: Optional[float]   # the HTFP PT, sent as tank_psi or chamber_psi by its role
    kg1000_absent: bool = False     # ch1 uncalibrated or in fault: no kg1000, no load_kg
    pressure_absent: bool = False   # the PT in fault: no tank_psi / chamber_psi
    kg50_absent: Optional[bool] = None   # None: absent iff kg50 is None

    def absent(self) -> tuple[bool, bool, bool]:
        """(kg50_absent, kg1000_absent, pressure_absent)"""
        k50 = self.kg50 is None if self.kg50_absent is None else self.kg50_absent
        return bool(k50), bool(self.kg1000_absent), bool(self.pressure_absent)


def _finite(v: Optional[float]) -> bool:
    return v is not None and math.isfinite(v)


def nulled_fields(reply: dict) -> list[str]:
    """Fields the station nulled as out of range in this reply: counters
    `<field>_out_of_range` > 0 and `flags` entries `<field>_out_of_range`
    (the aggregate `out_of_range` count is not a field). Unknown flags are
    ignored."""
    names = set()
    for k, v in (reply or {}).items():
        if (k.endswith("_out_of_range") and isinstance(v, (int, float)) and not isinstance(v, bool)
                and v > 0):
            names.add(k[: -len("_out_of_range")])
    flags = (reply or {}).get("flags")
    if isinstance(flags, list):
        for f in flags:
            if isinstance(f, str) and f.endswith("_out_of_range"):
                names.add(f[: -len("_out_of_range")])
    return sorted(n for n in names if n)


class GsClient(threading.Thread):
    def __init__(self, base_url: str, *, upload_token: Optional[str], view_token: Optional[str],
                 on_clock: Callable[[GsClock, dict], None],
                 on_upload: Callable[[dict], None] = lambda d: None,
                 on_status: Callable[[dict], None] = lambda st: None,
                 stream_id: Optional[str] = None, http: Optional[_Http] = None,
                 tls: Optional[TlsOptions] = None,
                 host_ms: Callable[[], float] = lambda: time.time() * 1000.0,
                 sleep: Optional[Callable[[float], None]] = None) -> None:
        super().__init__(daemon=True, name="gs-client")
        self._http = http or _Http(base_url, tls=tls)
        self.tls = self._http.tls
        if self.tls.insecure and base_url.lower().startswith("https:"):
            log.warning("GS link to %s: the station's TLS certificate is NOT checked (insecure)", base_url)
        self._on_status = on_status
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
        # Batch flags for an empty batch (a heartbeat); a batch with samples
        # takes them from its samples (LiveSample.absent()).
        self.kg50_absent = False
        self.kg1000_absent = False
        self.pressure_absent = False
        self._nulled: dict[str, float] = {}     # field -> host ms the station last nulled it
        # What the station accepts (reply `features`): None until a 200 reply
        # (and again after a connection error), then the advertised set (empty
        # for a station that predates it: the old shape only).
        self.features: Optional[frozenset] = None
        self.samples_per_s = SAMPLES_PER_S
        self.batches_per_s = BATCHES_PER_S
        self._tokens = SAMPLES_PER_S * BURST_S
        self._tokens_ms: Optional[float] = None
        self._backoff_ms = 0.0
        self.stream_id = stream_id or f"htfp-{int(host_ms())}"
        self._seq = 0
        self._uploads: deque[tuple[Path, float]] = deque()  # (path, not before host ms)
        self.status: dict = {"ok": False, "label": "connecting"}
        self.tank_pressure_source: Optional[dict] = None
        # dropped: oldest samples lost to a full buffer; not_sent: samples in
        # a shape this station does not take (e.g. no kg1000 on an old station).
        self.totals = {"accepted": 0, "duplicates": 0, "out_of_range": 0, "refused": 0, "dropped": 0,
                       "not_sent": 0}
        self._next_view_clock_ms = 0.0
        self._next_live_ms = 0.0         # not before (host ms): retry_after_ms / stream_conflict
        self._last_samples_ms: Optional[float] = None  # host ms of the last 200 with samples
        self.settle_s = SETTLE_S
        # Set by the worker (time_check.py): the board's time agrees with the
        # station's, so its samples go out as network time.
        self.time_ok = False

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
                if len(self._sample_json(s, self._pressure_role)) == 1:
                    continue                         # nothing but the time: no channel has a value
                if s.utc_ms > self._last_queued_ms:  # strictly increasing ms
                    if len(self._live) == self._live.maxlen:
                        self.totals["dropped"] += 1  # the deque drops the oldest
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
            period = max(BATCH_PERIOD_S, 1.0 / max(self.batches_per_s, 0.1))
            self._sleep(max(0.0, period - (time.monotonic() - started)))
        self._http.close()

    def step(self) -> None:
        if self._upload_token:
            if self._host_ms() >= self._next_live_ms:
                self._post_live()
        elif self._view_token:
            self._poll_view()
        else:
            self._set_status(False, "no token")
        self._do_uploads()

    def _set_status(self, ok: bool, label: str) -> None:
        new = {"ok": ok, "label": label}
        if new != self.status:
            self.status = new
            try:
                self._on_status(dict(new))
            except Exception:
                pass

    def _unreachable(self, e: BaseException) -> None:
        self._set_status(False, tls_error_label(e) or f"unreachable ({type(e).__name__})")

    def _connected_label(self) -> str:
        """Until the board's time agrees with the station's the batches are
        heartbeats only (no fixed wait: time_check.py)."""
        if self.time_ok:
            return "connected"
        return "connected; streaming starts when the board's time agrees with the station"

    def _timed(self, method: str, path: str, token: Optional[str], body: Optional[bytes] = None,
               content_type: Optional[str] = None):
        t0 = self._host_ms()
        status, data, headers = self._http.request(method, path, token, body, content_type)
        return status, data, headers, t0, self._host_ms()

    def _sendable(self, s: LiveSample, feats: frozenset) -> bool:
        """The sample in a shape this station takes. Without kg1000_absent a
        sample needs kg1000 and load_kg; without per_field_validation every
        present channel needs its value (old stations refuse the batch over
        a missing required field, or drop the sample)."""
        d = self._sample_json(s, self._pressure_role)
        if len(d) == 1:
            return False
        kg50_absent, kg1000_absent, _ = s.absent()
        per_field = "per_field_validation" in feats
        if kg1000_absent and "kg1000_absent" not in feats:
            return False
        if not kg1000_absent and not per_field and ("kg1000" not in d or "load_kg" not in d):
            return False
        if not kg50_absent and not per_field and "kg50" not in d:
            return False
        return True

    def _refill(self, now_ms: float) -> None:
        if self._tokens_ms is not None:
            self._tokens += self.samples_per_s * max(0.0, now_ms - self._tokens_ms) / 1000.0
        self._tokens = min(self._tokens, self.samples_per_s * BURST_S)
        self._tokens_ms = now_ms

    def _learn(self, reply: dict) -> None:
        """features and limits from a 200 reply."""
        f = reply.get("features")
        self.features = frozenset(x for x in f if isinstance(x, str)) if isinstance(f, list) else frozenset()
        lim = reply.get("limits")
        sps, bps = SAMPLES_PER_S, BATCHES_PER_S
        if isinstance(lim, dict):
            v = lim.get("samples_per_s")
            if isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0:
                sps = v * LIMIT_MARGIN
            v = lim.get("batches_per_s")
            if isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0:
                bps = min(v * LIMIT_MARGIN, MAX_BATCHES_PER_S)
        self.samples_per_s, self.batches_per_s = float(sps), float(bps)

    def _back_off(self, reply: dict, headers: dict) -> None:
        """429/503: wait retry_after_ms (or Retry-After), else back off
        doubling from BACKOFF_MIN_MS. The buffer is kept."""
        wait = retry_after_ms(reply, headers, -1.0)
        if wait < 0:
            self._backoff_ms = min(max(self._backoff_ms * 2.0, BACKOFF_MIN_MS), BACKOFF_MAX_MS)
            wait = self._backoff_ms
        self._next_live_ms = self._host_ms() + wait

    def _post_live(self) -> None:
        feats = self.features
        self._refill(self._host_ms())
        batch: list[LiveSample] = []
        if self.clock.valid and feats is not None:
            limit = min(MAX_BATCH, int(self._tokens))
            with self._lock:
                # The oldest samples, up to the paced limit. One this station
                # cannot take never will: it is dropped and counted.
                while self._live and len(batch) < limit:
                    smp = self._live.popleft()
                    if self._sendable(smp, feats):
                        batch.append(smp)
                    else:
                        self.totals["not_sent"] += 1
                self._live.extendleft(reversed(batch))
        feats = feats or frozenset()
        # One set of absent flags per batch: a batch ends where a channel's
        # absence changes (the rest goes in the next one).
        if batch:
            flags = batch[0].absent()
            n = next((i for i, s in enumerate(batch) if s.absent() != flags), len(batch))
            batch = batch[:n]
        else:
            flags = (bool(self.kg50_absent), bool(self.kg1000_absent), bool(self.pressure_absent))
        kg50_absent, kg1000_absent, pressure_absent = flags
        self._seq += 1
        body = {"schema": SCHEMA, "source": "HTFP", "stream_id": self.stream_id, "seq": self._seq,
                "tank_pressure_disabled": self.tank_pressure_disabled,
                "kg50_absent": kg50_absent,
                "samples": [self._sample_json(s, self._pressure_role) for s in batch]}
        # Only to a station that advertises them: older ones refuse unknown fields.
        if "kg1000_absent" in feats:
            body["kg1000_absent"] = kg1000_absent
        if "pressure_absent" in feats:
            body["pressure_absent"] = pressure_absent and self._pressure_role != "off"
        self._tokens -= len(batch)
        if self._pressure_role == "chamber":
            # Only when needed: stations before pressure_role refuse unknown
            # fields, and ox_tank / off are the defaults it implies.
            body["pressure_role"] = "chamber"
        try:
            status, data, headers, t_send, t_recv = self._timed(
                "POST", "/api/ingest/live/HTFP", self._upload_token, json.dumps(body).encode(), "application/json")
        except OSError as e:
            self.features = None          # re-learn them from the next reply
            self._unreachable(e)
            return
        if status in (401, 403):
            self._set_status(False, "sign-in needed" if status == 401 else "no permission")
            return
        try:
            reply = json.loads(data.decode("utf-8")) if data else {}
        except ValueError:
            reply = {}
        if not isinstance(reply, dict):
            reply = {}
        if status == 200:
            self._learn(reply)
            self._backoff_ms = 0.0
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
            # The radio delivers blocks in bursts, so a 150 ms post can find
            # nothing new while the stream is fine: hold "streaming" briefly.
            if batch:
                self._last_samples_ms = t_recv
            recent = (self._last_samples_ms is not None
                      and t_recv - self._last_samples_ms <= STREAMING_HOLD_MS)
            for f in nulled_fields(reply):
                self._nulled[f] = t_recv
            self._set_status(True, ("streaming" if recent else self._connected_label()) + self._nulled_note(t_recv))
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
        elif status == 409 and code == "stream_conflict":
            # Only one HTFP streams at a time: keep the buffer, take over once
            # the other has been silent (retry_after_ms, 2 s).
            self._next_live_ms = self._host_ms() + retry_after_ms(reply, headers, STREAM_CONFLICT_RETRY_MS)
            self._set_status(False, "another HTFP is streaming to this station; retrying")
        elif status in (429, 503):
            # Keep the buffer; resend after retry_after_ms (or Retry-After).
            self._back_off(reply, headers)
            self._set_status(True, "GS rate limit; resending" if status == 429 else "GS recorder busy; resending")
        elif status in (400, 413):
            with self._lock:
                self._live.clear()
            self.totals["refused"] += 1
            self._set_status(False, f"refused ({code or status})")
        else:
            self._set_status(False, f"HTTP {status}")

    def _nulled_note(self, now_ms: float) -> str:
        """'; station nulled: KG1000 out of range' while a recent reply said so."""
        names = [f.upper() for f, t in sorted(self._nulled.items()) if now_ms - t <= NULLED_HOLD_MS]
        return f"; station nulled: {', '.join(names)} out of range" if names else ""

    @staticmethod
    def _sample_json(s: LiveSample, role: str = "ox_tank") -> dict:
        """A sample as the contract has it: an absent channel's fields are
        left out, so is any value that is None or not finite."""
        kg50_absent, kg1000_absent, pressure_absent = s.absent()
        d = {"utc_ms": int(s.utc_ms)}
        if not kg1000_absent:
            if _finite(s.kg1000):
                d["kg1000"] = round(s.kg1000, 4)
            if _finite(s.load_kg):
                d["load_kg"] = round(s.load_kg, 4)
        if not kg50_absent and _finite(s.kg50):
            d["kg50"] = round(s.kg50, 4)
        if not pressure_absent and _finite(s.pressure_psi) and role != "off":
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
            self._unreachable(e)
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
            self._retry(path, 10.0, f"{tls_error_label(e) or 'unreachable (' + type(e).__name__ + ')'}; retrying")
            return
        try:
            reply = json.loads(data.decode("utf-8"))
        except ValueError:
            reply = {"message": data.decode("utf-8", "replace")[:200]}
        if not isinstance(reply, dict):
            reply = {"message": str(reply)[:200]}
        if status in (200, 202, 422):
            self._on_upload({"file": path.name, "http": status, **reply})
        elif status in (429, 507) or status >= 500:
            default = 30_000.0 if status == 429 else 10_000.0
            wait = retry_after_ms(reply, headers, default) if status in (429, 503) else default
            self._retry(path, wait / 1000.0, f"HTTP {status}; retrying")
        else:
            self._on_upload({"file": path.name, "http": status, "status": "error",
                             "message": reply.get("message") or f"HTTP {status}"})

    def _retry(self, path: Path, after_s: float, message: str) -> None:
        with self._lock:
            self._uploads.append((path, self._host_ms() + after_s * 1000.0))
        self._on_upload({"file": path.name, "status": "retrying", "message": message})
