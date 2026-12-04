"""Pairing the HTFP UI with a ground station (GS), and the stored link setup.

The HTFP is data ingress only into the GS (live ingest and the launch-file
upload), never sequencing or control. Instead of pasting a gsu1 upload token,
the operator pairs: the GS app shows an 8-character code (Settings > Ground
Station > Pair extra hardware, XXXX-XXXX), the operator types it here with
the station's URL, and

    POST /api/pairing/claim   (no auth)
    {"code", "kind": "HTFP", "device_name", "device_id"}
    200 {"token": "gsu1.…", "token_id", "kind", "expires_at_ms", "station_id",
         "station_name", "tls_cert_sha256" (hex or null), "http_port", "https_port"}
    403 {"code": "pairing_code_invalid"}     429 {"retry_after_ms"}

The token, station URL, certificate fingerprint, station name and expiry are
kept in htfp_gs_pairing.json next to this file (0600, in .gitignore) with this
machine's stable device_id and the "ignore certificate" choice. The token is
never logged or shown.

TLS for pairing: an https:// URL before any fingerprint is known needs a CA
file or "ignore certificate". The simple way is to pair over
http://<station>:3000: the station's reply carries its certificate
fingerprint, the link then moves to https:// on the station's https port and
pins that certificate (accepted iff the fingerprint matches).
"""
from __future__ import annotations

import json
import logging
import os
import re
import socket
import time
import urllib.parse
import uuid
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Optional

import gs_link
from gs_link import GsConfig, TlsOptions, normalize_fingerprint

STORE_PATH = Path(__file__).resolve().parent / "htfp_gs_pairing.json"
DEFAULT_PORT = 3000
EXPIRY_WARN_DAYS = 7
KIND = "HTFP"
CODE_ALPHABET_RE = re.compile(r"^[A-Z0-9]{8}$")

log = logging.getLogger("htfp.gs")


def normalize_code(text: str) -> str:
    """The pairing code as XXXX-XXXX: case-insensitive, spaces and dashes ignored."""
    raw = "".join(ch for ch in str(text or "") if ch not in " -\t").upper()
    if not CODE_ALPHABET_RE.match(raw):
        raise ValueError("the pairing code is 8 letters or digits, as XXXX-XXXX")
    return f"{raw[:4]}-{raw[4:]}"


def normalize_station_url(text: str) -> str:
    """http(s)://host[:port] from what the operator typed. A bare host (or
    host:port) is http://, a bare host gets the GS port 3000."""
    t = str(text or "").strip().rstrip("/")
    if not t:
        raise ValueError("enter the station URL, e.g. http://<station>:3000")
    if "://" not in t:
        t = "http://" + t
        u = urllib.parse.urlsplit(t)
        if u.port is None and u.hostname:
            t = f"http://{_host_for_url(u.hostname)}:{DEFAULT_PORT}"
    u = urllib.parse.urlsplit(t)
    if u.scheme not in ("http", "https") or not u.hostname:
        raise ValueError(f"the station URL must be http(s)://host[:port], not {text!r}")
    try:
        u.port
    except ValueError:
        raise ValueError(f"bad port in {text!r}") from None
    return urllib.parse.urlunsplit((u.scheme, u.netloc, u.path.rstrip("/"), "", ""))


def _host_for_url(host: str) -> str:
    return f"[{host}]" if ":" in host else host


def same_station(a: Optional[str], b: Optional[str]) -> bool:
    """Same host (the scheme and port may differ: pairing moves http -> https)."""
    if not a or not b:
        return False
    try:
        return urllib.parse.urlsplit(a).hostname == urllib.parse.urlsplit(b).hostname
    except ValueError:
        return False


@dataclass
class Pairing:
    url: str
    token: str = field(repr=False)
    token_id: Optional[str] = None
    station_id: Optional[str] = None
    station_name: Optional[str] = None
    tls_cert_sha256: Optional[str] = None
    expires_at_ms: Optional[int] = None
    http_port: Optional[int] = None
    https_port: Optional[int] = None
    device_name: Optional[str] = None
    paired_at_ms: Optional[int] = None
    kind: str = KIND

    @classmethod
    def from_json(cls, d: dict) -> Optional["Pairing"]:
        if not isinstance(d, dict) or not d.get("url") or not str(d.get("token") or "").startswith("gsu1."):
            return None
        names = cls.__dataclass_fields__.keys()
        try:
            return cls(**{k: d.get(k) for k in names if k in d})
        except TypeError:
            return None

    def days_left(self, now_ms: Optional[float] = None) -> Optional[float]:
        if self.expires_at_ms is None:
            return None
        now = time.time() * 1000.0 if now_ms is None else now_ms
        return (self.expires_at_ms - now) / 86_400_000.0

    def expired(self, now_ms: Optional[float] = None) -> bool:
        d = self.days_left(now_ms)
        return d is not None and d <= 0

    def expiring_soon(self, now_ms: Optional[float] = None) -> bool:
        d = self.days_left(now_ms)
        return d is not None and d < EXPIRY_WARN_DAYS

    def expiry_text(self, now_ms: Optional[float] = None) -> str:
        d = self.days_left(now_ms)
        if d is None:
            return "token does not expire"
        when = time.strftime("%Y-%m-%d %H:%M", time.localtime(self.expires_at_ms / 1000.0))
        if d <= 0:
            return f"token EXPIRED {when}: re-pair"
        if d < 1:
            return f"token expires {when} (in {d * 24:.0f} h): re-pair soon"
        if d < EXPIRY_WARN_DAYS:
            return f"token expires {when} (in {d:.0f} days): re-pair soon"
        return f"token expires {when} (in {d:.0f} days)"

    def label(self) -> str:
        return f"{self.station_name or self.station_id or 'station'} · {self.url}"


class PairingError(Exception):
    """code: invalid | rate_limited | tls | unreachable | http | bad_reply | input"""

    def __init__(self, code: str, message: str, retry_after_ms: Optional[float] = None) -> None:
        super().__init__(message)
        self.code = code
        self.retry_after_ms = retry_after_ms


class PairingStore:
    """htfp_gs_pairing.json: {"device_id", "tls_insecure", "pairing": {...}}, mode 0600."""

    def __init__(self, path: Path = STORE_PATH) -> None:
        self.path = Path(path)

    def _read(self) -> dict:
        try:
            d = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}
        return d if isinstance(d, dict) else {}

    def _write(self, data: dict) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_name(self.path.name + ".tmp")
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        try:
            os.fchmod(fd, 0o600) if hasattr(os, "fchmod") else None
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                fd = -1
                f.write(json.dumps(data, indent=2, sort_keys=True) + "\n")
        finally:
            if fd >= 0:
                os.close(fd)
        os.replace(tmp, self.path)
        try:
            os.chmod(self.path, 0o600)
        except OSError:
            pass

    def load(self) -> Optional[Pairing]:
        return Pairing.from_json(self._read().get("pairing"))

    def save(self, p: Pairing) -> None:
        data = self._read()
        data["pairing"] = asdict(p)
        self._write(data)

    def forget(self) -> None:
        data = self._read()
        if data.pop("pairing", None) is not None:
            self._write(data)

    def device_id(self) -> str:
        """A stable random UUID for this machine, created on first use."""
        data = self._read()
        did = data.get("device_id")
        if not isinstance(did, str) or not did:
            did = str(uuid.uuid4())
            data["device_id"] = did
            self._write(data)
        return did

    @property
    def tls_insecure(self) -> bool:
        return bool(self._read().get("tls_insecure"))

    @tls_insecure.setter
    def tls_insecure(self, on: bool) -> None:
        data = self._read()
        data["tls_insecure"] = bool(on)
        self._write(data)


def default_device_name() -> str:
    try:
        return socket.gethostname() or "HTFP"
    except OSError:
        return "HTFP"


def claim(url: str, code: str, *, device_name: str, device_id: str, tls: Optional[TlsOptions] = None,
          use_https_after: bool = True, timeout: float = 5.0, http: Optional[object] = None) -> Pairing:
    """POST /api/pairing/claim. Returns the pairing (not yet stored); raises PairingError.

    use_https_after: paired over http:// and the station reports its
    certificate fingerprint and https port -> the pairing's URL is
    https://host:https_port, pinned to that fingerprint."""
    try:
        base = normalize_station_url(url)
        code = normalize_code(code)
    except ValueError as e:
        raise PairingError("input", str(e)) from None
    tls = tls or TlsOptions()
    conn = http or gs_link._Http(base, timeout=timeout, tls=tls)
    body = json.dumps({"code": code, "kind": KIND, "device_name": (device_name or default_device_name())[:64],
                       "device_id": device_id}).encode()
    try:
        status, data, headers = conn.request("POST", "/api/pairing/claim", None, body, "application/json",
                                             timeout=timeout)
    except OSError as e:
        tls_label = gs_link.tls_error_label(e)
        if tls_label:
            raise PairingError("tls", _tls_help(base, e)) from None
        raise PairingError("unreachable", f"cannot reach the station at {base} ({type(e).__name__}: {e})") from None
    finally:
        if http is None:
            conn.close()
    try:
        reply = json.loads(data.decode("utf-8")) if data else {}
    except ValueError:
        reply = {}
    if not isinstance(reply, dict):
        reply = {}
    if status == 403 or reply.get("code") == "pairing_code_invalid":
        raise PairingError("invalid", "the station did not accept that code (wrong, expired or already used): "
                                      "show a new code in the GS app and try again")
    if status == 429:
        wait = gs_link.retry_after_ms(reply, headers, 5000.0)
        raise PairingError("rate_limited", f"too many pairing attempts; try again in {wait / 1000.0:.0f} s",
                           retry_after_ms=wait)
    if status != 200:
        raise PairingError("http", f"the station answered HTTP {status}"
                                   + (f" ({reply.get('code')})" if reply.get("code") else ""))
    token = reply.get("token")
    if not isinstance(token, str) or not token.startswith("gsu1."):
        raise PairingError("bad_reply", "the station's reply has no gsu1 upload token")
    try:
        fp = normalize_fingerprint(reply.get("tls_cert_sha256"))
    except ValueError:
        raise PairingError("bad_reply", "the station's certificate fingerprint is malformed") from None
    u = urllib.parse.urlsplit(base)
    peer = getattr(conn, "peer_sha256", None)
    if u.scheme == "https" and peer:
        if fp and peer != fp:
            raise PairingError("tls", "the certificate this connection used is not the one the station reports "
                                      f"({gs_link.short_fingerprint(peer)} vs {gs_link.short_fingerprint(fp)}): "
                                      "someone may be in between; pair over the station's own network")
        fp = fp or peer       # pin what we paired over
    final_url = base
    https_port = _port(reply.get("https_port"))
    if use_https_after and u.scheme == "http" and fp and https_port:
        final_url = f"https://{_host_for_url(u.hostname)}:{https_port}{u.path}"
    exp = reply.get("expires_at_ms")
    p = Pairing(url=final_url, token=token, token_id=_str(reply.get("token_id")),
                station_id=_str(reply.get("station_id")), station_name=_str(reply.get("station_name")),
                tls_cert_sha256=fp, expires_at_ms=int(exp) if isinstance(exp, (int, float)) else None,
                http_port=_port(reply.get("http_port")), https_port=https_port,
                device_name=device_name, paired_at_ms=int(time.time() * 1000))
    log.info("paired with %s (station %s, token id %s, %s)", p.url, p.station_name or p.station_id,
             p.token_id, p.expiry_text())
    return p


def _tls_help(base: str, e: BaseException) -> str:
    host = urllib.parse.urlsplit(base).hostname or "<station>"
    what = gs_link.tls_error_label(e) or "TLS error"
    return (f"{what}. Pairing over https needs the station's CA file or 'Ignore certificate'. Simplest: "
            f"pair over http://{_host_for_url(host)}:{DEFAULT_PORT}; the station's certificate is then pinned "
            f"for https.")


def _str(v) -> Optional[str]:
    return None if v is None else str(v)


def _port(v) -> Optional[int]:
    return int(v) if isinstance(v, int) and not isinstance(v, bool) and 0 < v < 65536 else None


@dataclass
class GsSetup:
    """The GS link from the command line and the stored pairing.

    URL: --gs (HTFP_GS_URL), else the paired station's. Upload token:
    --gs-upload-token-file / HTFP_GS_UPLOAD_TOKEN (manual), else the pairing's
    when it is for the same station. TLS: ignored when --gs-insecure-tls or the
    stored "ignore certificate" choice; else pinned to the pairing's
    fingerprint for that station; else verified (with --gs-ca-file when given)."""
    url_arg: Optional[str] = None
    upload_token_arg: Optional[str] = field(default=None, repr=False)
    view_token: Optional[str] = field(default=None, repr=False)
    ca_file: Optional[str] = None
    insecure_cli: bool = False
    store: Optional[PairingStore] = None

    def pairing(self) -> Optional[Pairing]:
        return self.store.load() if self.store is not None else None

    @property
    def insecure(self) -> bool:
        return self.insecure_cli or (self.store is not None and self.store.tls_insecure)

    def config(self) -> Optional[GsConfig]:
        p = self.pairing()
        url = self.url_arg or (p.url if p else None)
        if not url:
            return None
        paired = p is not None and (not self.url_arg or same_station(self.url_arg, p.url))
        token = self.upload_token_arg or (p.token if paired else None)
        pin = p.tls_cert_sha256 if paired else None
        tls = TlsOptions(insecure=self.insecure, ca_file=self.ca_file, pin_sha256=None if self.insecure else pin)
        return GsConfig(url=url, upload_token=token, view_token=self.view_token, tls=tls,
                        station_name=(p.station_name if paired else None))

    def token_source(self) -> str:
        if self.upload_token_arg:
            return "manual token"
        cfg = self.config()
        if cfg is not None and cfg.upload_token:
            return "paired"
        return "view token" if self.view_token else "no token"
