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
* Raw volts (feature raw_volts): every sample also carries kg1000_v / kg50_v
  (AD7193 pin volts) and pt_v (PT connector volts), whether or not the
  channel is calibrated; never to a station without the feature.
* Station calibration (feature htfp_calibration): the station owns the
  HTFP's calibration. A reply naming a new htfp_calibration_revision makes
  the client fetch HTFP_CAL_ROUTE and hand it to on_calibration; batches
  computed with it carry calibration_revision (LiveSample.cal_revision).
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
import secrets
import ssl
import threading
import time
import urllib.parse
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

import control

SCHEMA = "gs26.htfp-live.v1"
BATCH_PERIOD_S = 0.15
MAX_BATCH = 1000
# The live buffer holds what the station still takes: samples up to its
# max_late_ms (reply limits; DEFAULT_MAX_LATE_MS without) behind network time,
# so an outage of that long is backfilled in time order once it ends (the
# station drops what it already has). BUFFER_SAMPLES only caps memory (~7 min
# at the HTFP's ~290 samples/s). Older samples are dropped (totals too_late).
DEFAULT_MAX_LATE_MS = 30_000.0
MAX_LATE_MARGIN_MS = 1_000.0
BUFFER_SAMPLES = 120_000
HTTP_TIMEOUT_S = 5.0             # over the station's slow replies (2.1-2.3 s seen, 2026-12-07)
STATS_PERIOD_MS = 10_000.0       # buffer depth and totals to the log this often
CLOCK_MAX_RTT_MS = 200.0
CLOCK_SAMPLES = 10
STREAMING_HOLD_MS = 2000.0        # "streaming" while a batch with samples went out this recently
SETTLE_S = 20.0                  # rows count as network time this long after the clock first synced
STREAM_CONFLICT_RETRY_MS = 2000.0
NULLED_HOLD_MS = 3000.0
# While the station has chosen this HTFP for control (control.py) it pauses a
# fill when the newest sample is 2 s old: every wait is short.
CONTROL_HTTP_TIMEOUT_S = 1.0
CONTROL_RETRY_MS = 250.0         # calibration fetch
CONTROL_BACKOFF_MAX_MS = 500.0   # 429 / 503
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
FEATURES = ("kg1000_absent", "pressure_absent", "per_field_validation", "raw_volts", "htfp_calibration",
            "htfp_calibration_upload", "simulated_flag", "chip_temps", control.FEATURE)
# A simulated board (sim mode, soak runs): every batch says "simulated": true
# to a station listing SIMULATED_FEATURE, so its recordings can never pass for
# a real test; the stream_id also starts with SIM_STREAM_PREFIX for any station.
SIMULATED_FEATURE = "simulated_flag"
SIM_STREAM_PREFIX = "SIM-"
# Raw volts per sample (feature raw_volts): sample field -> LiveSample attribute.
# The cells in AD7193 pin volts, the PT in volts at its connector; sent even
# for a channel without calibration (the station can calibrate it from them).
RAW_FIELDS = (("kg1000_v", "kg1000_v"), ("kg50_v", "kg50_v"), ("pt_v", "pt_v"))
# Chip temperatures per batch (feature chip_temps): batch field = LiveSample
# attribute. The STM32's and the AD7193's own sensors, not the load cells'.
CHIP_TEMPS = ("mcu_temp_c", "adc_temp_c")
CHIP_TEMP_RANGE = (-40.0, 125.0)
# The station-owned HTFP calibration (feature htfp_calibration): every reply's
# HTFP_CAL_REVISION_KEY names its revision; a new one is fetched from here.
HTFP_CAL_ROUTE = "/api/ingest/live/HTFP/calibration"
HTFP_CAL_REVISION_KEY = "htfp_calibration_revision"
# A calibration made on the HTFP is sent to the same route.
HTFP_CAL_UPLOAD_FEATURE = "htfp_calibration_upload"
# Such a station stores nothing (409) when its calibration moved on meanwhile.
HTFP_CAL_STRICT_FEATURE = "htfp_calibration_upload_strict"
FIRE_WINDOW_MS = 20_000.0        # no calibration is sent in the countdown and this long after T0
HTFP_CAL_RETRY_MS = 5000.0           # show "station nulled: …" this long after a reply reported it

log = logging.getLogger("htfp.gs")


@dataclass
class GsClock:
    kind: str                       # idle | t_minus | t_plus
    t0_net_ms: Optional[float]      # T0 on the GS network clock, None when idle


def log_window(reply: dict) -> Optional[dict]:
    """launch_log: the recording window the station gave the DAQ, from the
    accepted Launch on, also when the Valve Board never confirms it: {session,
    t0_utc_ms, end_utc_ms} in network time, or None without a launch."""
    d = reply.get("launch_log")
    if not isinstance(d, dict) or not all(
            isinstance(d.get(k), (int, float)) and not isinstance(d.get(k), bool) and math.isfinite(d[k])
            for k in ("t0_utc_ms", "end_utc_ms")):
        return None
    return {"session": d.get("session"), "t0_utc_ms": float(d["t0_utc_ms"]), "end_utc_ms": float(d["end_utc_ms"])}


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
        self._relearn = False

    def relearn(self) -> None:
        """Forget the stored round trips as soon as a new one is there; until
        then the old offset stays in use."""
        self._relearn = True

    def add(self, t_send_host_ms: float, t_recv_host_ms: float, server_ms: float) -> None:
        rtt = t_recv_host_ms - t_send_host_ms
        if rtt < 0 or rtt > CLOCK_MAX_RTT_MS:
            return
        if self._relearn:
            self._samples.clear()
            self._relearn = False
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

    @property
    def round_trip_ms(self) -> Optional[float]:
        """Round trip of the reply the offset comes from."""
        return min(self._samples)[0] if self._samples else None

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

    def __init__(self, base_url: str, timeout: float = HTTP_TIMEOUT_S, tls: Optional[TlsOptions] = None) -> None:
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
                if self._conn.sock is not None:     # a kept connection has its own
                    self._conn.sock.settimeout(self._conn.timeout)
                self._conn.request(method, self._prefix + path, body=body, headers=headers)
                if isinstance(self._conn, _HttpsConnection):
                    self.peer_sha256 = self._conn.peer_sha256
                r = self._conn.getresponse()
                data = r.read()
                return r.status, data, {k.lower(): v for k, v in r.getheaders()}
            except ssl.SSLCertVerificationError:
                self.close()        # a certificate does not get better on a retry
                raise
            except (http.client.HTTPException, OSError) as e:
                self.close()
                # A dropped kept-alive connection is worth one more try; a
                # station that did not answer in time is not.
                if attempt or (timeout is not None and isinstance(e, TimeoutError)):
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


@dataclass(slots=True)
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
    kg1000_v: Optional[float] = None     # raw: 1000 kg cell, AD7193 pin volts
    kg50_v: Optional[float] = None       # raw: 50 kg cell, AD7193 pin volts
    pt_v: Optional[float] = None         # raw: PT connector volts
    cal_revision: Optional[int] = None   # station calibration revision used (None: local)
    mcu_temp_c: Optional[float] = None   # chip temperatures of the newest STATUS before it
    adc_temp_c: Optional[float] = None
    recv_mono: Optional[float] = None    # monotonic time it came from the board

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
                 on_calibration: Callable[[dict], None] = lambda cal: None,
                 on_calibration_sent: Callable[[dict], None] = lambda d: None,
                 stream_id: Optional[str] = None, http: Optional[_Http] = None,
                 tls: Optional[TlsOptions] = None,
                 host_ms: Callable[[], float] = lambda: time.time() * 1000.0,
                 sleep: Optional[Callable[[float], None]] = None,
                 report: Optional[control.ControlReport] = None) -> None:
        super().__init__(daemon=True, name="gs-client")
        self._http = http or _Http(base_url, tls=tls)
        self.tls = self._http.tls
        self._base_url = base_url
        # The HTFP in place of the DAQ (control.py): what this HTFP reports and
        # what the station answers.
        self.report = report
        self.control = control.StationControl()
        self._uploader: Optional[threading.Thread] = None
        if self.tls.insecure and base_url.lower().startswith("https:"):
            log.warning("GS link to %s: the station's TLS certificate is NOT checked (insecure)", base_url)
        self._on_status = on_status
        self._upload_token = upload_token
        self._view_token = view_token
        self._on_clock = on_clock
        self._on_upload = on_upload
        self._on_calibration = on_calibration
        self._on_calibration_sent = on_calibration_sent
        self._cal_upload: Optional[tuple[dict, int]] = None      # (channels, the revision they replace)
        self._cal_upload_ms = 0.0
        self._fire_window = False
        # The station's HTFP calibration: the revision last fetched (None:
        # none yet) and when a failed fetch may be retried (host ms).
        self.calibration_revision: Optional[int] = None
        self._cal_retry_ms = 0.0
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
        self.simulated = False           # set before start() for a simulated board
        self.stream_id = stream_id or f"htfp-{int(host_ms())}-{secrets.token_hex(4)}"
        self._seq = 0
        self._uploads: deque[tuple[Path, float]] = deque()  # (path, not before host ms)
        self.status: dict = {"ok": False, "label": "connecting"}
        self.tank_pressure_source: Optional[dict] = None
        # dropped: oldest samples lost to a full buffer; not_sent: samples in
        # a shape this station does not take (e.g. no kg1000 on an old station).
        self.max_late_ms = DEFAULT_MAX_LATE_MS     # reply limits.max_late_ms
        self._next_stats_ms = 0.0
        self._too_late_unlogged = 0
        self._next_too_late_log_ms = 0.0
        self.totals = {"accepted": 0, "duplicates": 0, "out_of_range": 0, "refused": 0, "dropped": 0,
                       "too_late": 0,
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
                if len(self._sample_json(s, self._pressure_role, raw=True)) == 1:
                    continue                         # nothing but the time: no channel has a value
                if s.utc_ms > self._last_queued_ms:  # strictly increasing ms
                    if len(self._live) == self._live.maxlen:
                        self.totals["dropped"] += 1  # the deque drops the oldest
                    self._live.append(s)
                    self._last_queued_ms = s.utc_ms

    def queue_calibration(self, channels: Optional[dict], base_revision: int = 0) -> None:
        """Send these channels once, if the station's calibration is still
        base_revision then. None: nothing to send."""
        with self._lock:
            new = None if not channels else (channels, int(base_revision))
            if new != self._cal_upload:
                self._cal_upload, self._cal_upload_ms = new, 0.0

    def _send_calibration(self, reply: dict) -> None:
        with self._lock:
            job = self._cal_upload
        if job is None or HTFP_CAL_UPLOAD_FEATURE not in (self.features or ()) or self._host_ms() < self._cal_upload_ms:
            return
        channels, base = job
        if not (reply.get(HTFP_CAL_REVISION_KEY) == base == self.calibration_revision):
            return                          # changed at the station: it is fetched and compared first
        if self._fire_window or self.control.view().in_use:
            return
        self._cal_upload_ms = self._host_ms() + HTFP_CAL_RETRY_MS
        try:
            status, data, _ = self._http.request(
                "POST", HTFP_CAL_ROUTE, self._upload_token,
                json.dumps({"channels": channels, "base_revision": base,
                            **({"require_base_revision": True} if HTFP_CAL_STRICT_FEATURE in self.features else {})}
                           ).encode(), "application/json",
                timeout=self._quick_timeout())
        except OSError as e:
            # Whether it arrived shows in the next revision.
            log.warning("sending the calibration: %s", tls_error_label(e) or type(e).__name__)
            return
        try:
            d = json.loads(data.decode("utf-8")) if data else {}
        except ValueError:
            d = {}
        d = d if isinstance(d, dict) else {}
        if status == 409 and d.get("code") == "calibration_changed":
            with self._lock:
                if self._cal_upload == job:
                    self._cal_upload = None
            self._follow_calibration({HTFP_CAL_REVISION_KEY: d.get("revision")})     # compared again
            return
        # Refused, also for a cell in use by a fill: shown, and sent again only
        # when the operator says so.
        final = status in (200, 400, 409, 422)
        if final:
            with self._lock:
                if self._cal_upload == job:
                    self._cal_upload = None
        log.info("calibration %s sent on r%s: HTTP %s %s", sorted(channels), base, status,
                 d.get("revision") if status == 200 else d.get("message") or d.get("code") or "")
        self._on_calibration_sent({"ok": status == 200, "final": final, "channels": channels,
                                   "revision": d.get("revision"),
                                   "message": d.get("message") or d.get("code") or f"HTTP {status}"})
        if status == 200:
            self._follow_calibration({HTFP_CAL_REVISION_KEY: d.get("revision")})     # the station's own copy

    def queue_upload(self, path: Path) -> None:
        with self._lock:
            self._uploads.append((Path(path), 0.0))

    # -- thread ------------------------------------------------------------
    def run(self) -> None:
        if self._upload_token:
            self._uploader = threading.Thread(target=self._upload_loop, daemon=True, name="gs-uploads")
            self._uploader.start()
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
        self._log_stats()
        if self._upload_token:
            if self._host_ms() >= self._next_live_ms:
                self._post_live()
        elif self._view_token:
            self._poll_view()
        else:
            self._set_status(False, "no token")
        if self._uploader is None:
            self._do_uploads()

    def _set_status(self, ok: bool, label: str) -> None:
        new = {"ok": ok, "label": label}
        if new != self.status:
            with self._lock:
                depth = len(self._live)
            log.log(logging.INFO if ok else logging.WARNING, "status: %s -> %s (buffer %d samples)",
                    self.status.get("label"), label, depth)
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
               content_type: Optional[str] = None, timeout: Optional[float] = None):
        t0 = self._host_ms()
        status, data, headers = self._http.request(method, path, token, body, content_type, timeout)
        return status, data, headers, t0, self._host_ms()

    def _sendable(self, s: LiveSample, feats: frozenset) -> bool:
        """The sample in a shape this station takes. Without kg1000_absent a
        sample needs kg1000 and load_kg; without per_field_validation every
        present channel needs its value (old stations refuse the batch over
        a missing required field, or drop the sample)."""
        raw = "raw_volts" in feats
        d = self._sample_json(s, self._pressure_role, raw=raw)
        if len(d) == 1:
            return False
        if raw:
            return True                  # a station with raw volts takes any shape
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
            v = lim.get("max_late_ms")
            if isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0:
                self.max_late_ms = float(v)
        self.samples_per_s, self.batches_per_s = float(sps), float(bps)

    def _back_off(self, reply: dict, headers: dict) -> None:
        """429/503: wait retry_after_ms (or Retry-After), else back off
        doubling from BACKOFF_MIN_MS. The buffer is kept."""
        wait = retry_after_ms(reply, headers, -1.0)
        if wait < 0:
            self._backoff_ms = min(max(self._backoff_ms * 2.0, BACKOFF_MIN_MS), BACKOFF_MAX_MS)
            wait = self._backoff_ms
        if self.control.selected:
            wait = min(wait, CONTROL_BACKOFF_MAX_MS)
        self._next_live_ms = self._host_ms() + wait

    def _post_live(self) -> None:
        feats = self.features
        self._refill(self._host_ms())
        batch: list[LiveSample] = []
        self._prune_too_late()
        if self.clock.valid and feats is not None:
            limit = min(MAX_BATCH, int(self._tokens))
            with self._lock:
                # The oldest samples, up to the paced limit. One this station
                # cannot take never will: it is dropped and counted.
                while self._live and len(batch) < limit:
                    smp = self._live.popleft()
                    if self._sendable(smp, feats):
                        batch.append(smp)
                    elif len(self._sample_json(smp, self._pressure_role)) > 1:
                        self.totals["not_sent"] += 1
                    # else raw volts only, for a station that takes none: nothing lost
                self._live.extendleft(reversed(batch))
        feats = feats or frozenset()
        # One set of absent flags per batch: a batch ends where a channel's
        # absence changes (the rest goes in the next one).
        if batch:
            flags, rev = batch[0].absent(), batch[0].cal_revision
            n = next((i for i, s in enumerate(batch) if s.absent() != flags or s.cal_revision != rev),
                     len(batch))
            batch = batch[:n]
        else:
            flags = (bool(self.kg50_absent), bool(self.kg1000_absent), bool(self.pressure_absent))
        kg50_absent, kg1000_absent, pressure_absent = flags
        self._seq += 1
        body = {"schema": SCHEMA, "source": "HTFP", "stream_id": self.stream_id, "seq": self._seq,
                "tank_pressure_disabled": self.tank_pressure_disabled,
                "kg50_absent": kg50_absent,
                "samples": [self._sample_json(s, self._pressure_role, raw="raw_volts" in feats) for s in batch]}
        # Only to a station that advertises them: older ones refuse unknown fields.
        if "kg1000_absent" in feats:
            body["kg1000_absent"] = kg1000_absent
        if "pressure_absent" in feats:
            body["pressure_absent"] = pressure_absent and self._pressure_role != "off"
        if self.simulated and SIMULATED_FEATURE in feats:
            body["simulated"] = True
        if "htfp_calibration" in feats and batch and batch[0].cal_revision is not None:
            body["calibration_revision"] = int(batch[0].cal_revision)
        if "chip_temps" in feats and batch:
            for k in CHIP_TEMPS:
                v = getattr(batch[-1], k)
                if _finite(v) and CHIP_TEMP_RANGE[0] <= v <= CHIP_TEMP_RANGE[1]:
                    body[k] = round(v, 1)
        if control.FEATURE in feats and self.report is not None:
            body["control"] = self.report.body(
                offset_ms=self.clock.offset_ms, round_trip_ms=self.clock.round_trip_ms, echo=self.control.echo,
                newest_received=batch[-1].recv_mono if batch else None)
        self._tokens -= len(batch)
        if self._pressure_role == "chamber":
            # Only when needed: stations before pressure_role refuse unknown
            # fields, and ox_tank / off are the defaults it implies.
            body["pressure_role"] = "chamber"
        try:
            status, data, headers, t_send, t_recv = self._timed(
                "POST", "/api/ingest/live/HTFP", self._upload_token, json.dumps(body).encode(), "application/json",
                timeout=self._quick_timeout())
        except OSError as e:
            self.features = None          # re-learn them from the next reply
            self._unreachable(e)
            return
        if status in (401, 403):
            why = "sign-in needed" if status == 401 else "no permission"
            self.control.reply({"message": why}, status)
            self._set_status(False, why)
            return
        try:
            reply = json.loads(data.decode("utf-8")) if data else {}
        except ValueError:
            reply = {}
        if not isinstance(reply, dict):
            reply = {}
        relearn = self.control.reply(reply, status)
        if status == 200:
            self._learn(reply)
            self._backoff_ms = 0.0
            self._follow_calibration(reply)
        if relearn:
            log.warning("the station reports this HTFP's clock (error %s ms): learning its time again",
                        self.control.view().clock_error_ms)
            self.clock.relearn()
        if isinstance(reply.get("server_utc_ms"), (int, float)):
            self.clock.add(t_send, t_recv, reply["server_utc_ms"])
        if "launch_clock" in reply:
            now_net = self.clock.now_ms() or t_recv
            clk = t0_from_clock(reply.get("launch_clock") or {}, now_net, reply.get("t0_utc_ms"))
            self._fire_window = clk.kind != "idle" and (clk.t0_net_ms is None or now_net - clk.t0_net_ms < FIRE_WINDOW_MS)
            self._on_clock(clk, {"ok": True, **({"launch_log": log_window(reply)} if "launch_log" in reply else {})})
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
            self._send_calibration(reply)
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

    def _prune_too_late(self) -> None:
        """Drop buffered samples the station would refuse as too late (only
        those: the rest of a backlog still goes, in time order)."""
        net = self.clock.now_ms()
        if net is None:
            return
        oldest_ok = net - (self.max_late_ms - MAX_LATE_MARGIN_MS)
        n = 0
        with self._lock:
            while self._live and self._live[0].utc_ms < oldest_ok:
                self._live.popleft()
                n += 1
            self.totals["too_late"] += n
        self._too_late_unlogged += n
        now = self._host_ms()
        if self._too_late_unlogged and now >= self._next_too_late_log_ms:
            log.warning("dropped %d buffered samples older than the station takes (%.0f s; %d in all)",
                        self._too_late_unlogged, self.max_late_ms / 1000.0, self.totals["too_late"])
            self._too_late_unlogged = 0
            self._next_too_late_log_ms = now + STATS_PERIOD_MS

    def _log_stats(self) -> None:
        now = self._host_ms()
        if now < self._next_stats_ms:
            return
        self._next_stats_ms = now + STATS_PERIOD_MS
        with self._lock:
            depth = len(self._live)
            span = (self._live[-1].utc_ms - self._live[0].utc_ms) / 1000.0 if depth > 1 else 0.0
        log.info("status %s; buffer %d samples (%.1f s); time ok %s; totals %s", self.status.get("label"),
                 depth, span, self.time_ok, self.totals)

    def _follow_calibration(self, reply: dict) -> None:
        """Fetch the station's HTFP calibration when the reply names a revision
        not fetched yet (or, the first time, names none). A failed fetch keeps
        the calibration in use and is retried after HTFP_CAL_RETRY_MS; a
        station that drops the feature (or a lost connection) changes
        nothing: the HTFP keeps the station calibration it has."""
        if "htfp_calibration" not in (self.features or ()):
            return
        rev = reply.get(HTFP_CAL_REVISION_KEY)
        if not isinstance(rev, int) or isinstance(rev, bool):
            rev = None
        if self.calibration_revision is not None and (rev is None or rev == self.calibration_revision):
            return
        if self._host_ms() < self._cal_retry_ms:
            return
        try:
            status, data, _ = self._http.request("GET", HTFP_CAL_ROUTE, self._upload_token,
                                                 timeout=self._quick_timeout())
            cal = json.loads(data.decode("utf-8")) if status == 200 else None
        except (OSError, ValueError) as e:
            log.warning("station HTFP calibration: %s", tls_error_label(e) or type(e).__name__)
            cal = None
            status = None
        if not isinstance(cal, dict) or not isinstance(cal.get("channels"), dict):
            if status is not None:
                log.warning("station HTFP calibration: HTTP %s", status)
            self._cal_retry_ms = self._host_ms() + (CONTROL_RETRY_MS if self.control.selected else HTFP_CAL_RETRY_MS)
            return
        got = cal.get("revision")
        self.calibration_revision = got if isinstance(got, int) and not isinstance(got, bool) else (rev or 0)
        try:
            self._on_calibration(cal)
        except Exception:
            log.exception("station HTFP calibration callback")

    @staticmethod
    def _sample_json(s: LiveSample, role: str = "ox_tank", raw: bool = False) -> dict:
        """A sample as the contract has it: an absent channel's fields are
        left out, so is any value that is None or not finite. raw: also the
        raw volts (only to a station listing raw_volts)."""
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
        if raw:
            for field, attr in RAW_FIELDS:
                v = getattr(s, attr)
                if _finite(v):
                    d[field] = float(f"{v:.9g}")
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

    def _quick_timeout(self) -> Optional[float]:
        return CONTROL_HTTP_TIMEOUT_S if self.control.selected else None

    def sync_clock_again(self) -> None:
        """The operator's "Sync clock again"."""
        self.clock.relearn()

    def _upload_loop(self) -> None:
        """Launch files on a connection of their own, and not while the station
        depends on this HTFP: never in the way of a batch."""
        http_ = _Http(self._base_url, tls=self.tls)
        while not self._stop.wait(0.25):
            if self.control.view().in_use:
                continue
            try:
                self._do_uploads(http_)
            except Exception:
                log.exception("launch file upload")
        http_.close()

    def _do_uploads(self, http_: Optional[_Http] = None) -> None:
        http_ = http_ or self._http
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
            status, data, headers = http_.request("POST", f"/api/board_sd/uploads?{q}", self._upload_token,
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
