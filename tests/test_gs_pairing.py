"""HTFP UI <-> ground station: TLS modes (verify, CA file, pinned, insecure)
and pairing (POST /api/pairing/claim), against a fake station."""
import hashlib
import http.server
import importlib.util
import json
import logging
import os
import shutil
import ssl
import stat
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import gs_link as G  # noqa: E402
import gs_pairing as GP  # noqa: E402

TOKEN = "gsu1.secret-token-value-123"
FIX = ROOT / "tests" / "fixtures" / "gs"


def make_cert(d: Path, name: str = "station") -> tuple[Path, Path, str]:
    """A self-signed certificate for 127.0.0.1/localhost; (cert, key, sha256 hex)."""
    cert, key = d / f"{name}.pem", d / f"{name}.key"
    subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-keyout", str(key),
                    "-out", str(cert), "-days", "2", "-subj", "/CN=localhost",
                    "-addext", "subjectAltName=DNS:localhost,IP:127.0.0.1"],
                   check=True, capture_output=True)
    der = ssl.PEM_cert_to_DER_cert(cert.read_text())
    return cert, key, hashlib.sha256(der).hexdigest()


class Station(http.server.ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, cert=None, key=None):
        super().__init__(("127.0.0.1", 0), StationHandler)
        self.claims, self.batches, self.uploads = [], [], []
        self.claim_reply = None          # (status, body, headers)
        self.https = cert is not None
        if cert is not None:
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(cert, key)
            self.socket = ctx.wrap_socket(self.socket, server_side=True)

    def handle_error(self, request, client_address):
        pass                             # refused handshakes are what some tests expect

    @property
    def url(self):
        return f"{'https' if self.https else 'http'}://127.0.0.1:{self.server_address[1]}"

    def start(self):
        threading.Thread(target=self.serve_forever, daemon=True).start()
        return self

    def stop(self):
        self.shutdown()
        self.server_close()


class StationHandler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, obj, headers=None):
        body = json.dumps(obj).encode()
        self.send_response(code)
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        st = self.server
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        if self.path == "/api/pairing/claim":
            assert "Authorization" not in self.headers
            st.claims.append(json.loads(body))
            code, obj, headers = st.claim_reply
            return self._send(code, obj, headers)
        if self.headers.get("Authorization") != f"Bearer {TOKEN}":
            return self._send(401, {})
        if self.path == "/api/ingest/live/HTFP":
            st.batches.append(json.loads(body))
            return self._send(200, {"status": "ok", "accepted": 0, "duplicates": 0, "out_of_range": 0,
                                    "last_accepted_utc_ms": None, "server_utc_ms": time.time() * 1000,
                                    "launch_clock": {"kind": "idle"}, "t0_utc_ms": None})
        if self.path.startswith("/api/board_sd/uploads?filename="):
            st.uploads.append(body)
            return self._send(202, {"status": "pending", "upload_id": "u1"})
        self._send(404, {})


def ok_reply(fp=None, https_port=3443, expires_in_days=30):
    return (200, {"token": TOKEN, "token_id": "tok-7", "kind": "HTFP",
                  "expires_at_ms": int(time.time() * 1000 + expires_in_days * 86_400_000),
                  "station_id": "gs-main", "station_name": "Main GS", "tls_cert_sha256": fp,
                  "http_port": 3000, "https_port": https_port}, {})


@unittest.skipIf(shutil.which("openssl") is None, "openssl not installed")
class TlsModes(unittest.TestCase):
    """A local https station with a self-signed certificate."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.cert, cls.key, cls.fp = make_cert(Path(cls.tmp.name))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def setUp(self):
        self.st = Station(self.cert, self.key).start()
        self.clients = []

    def tearDown(self):
        for c in self.clients:
            c._http.close()
        self.st.stop()

    def client(self, tls):
        c = G.GsClient(self.st.url, upload_token=TOKEN, view_token=None, on_clock=lambda *a: None,
                       on_upload=self.uploads.append, tls=tls, stream_id="htfp-tls")
        self.clients.append(c)
        return c

    uploads: list = []

    def test_default_verification_refuses_a_self_signed_station(self):
        c = self.client(G.TlsOptions())
        c.step()
        self.assertFalse(c.status["ok"])
        self.assertIn("certificate not trusted", c.status["label"])
        self.assertEqual(self.st.batches, [])

    def test_ca_file_verifies(self):
        c = self.client(G.TlsOptions(ca_file=str(self.cert)))
        c.step()
        self.assertTrue(c.status["ok"], c.status)
        self.assertEqual(len(self.st.batches), 1)

    def test_pinned_matching_fingerprint_is_accepted(self):
        # Colons and upper case as a person would copy it.
        pin = G.normalize_fingerprint(":".join(self.fp[i:i + 2] for i in range(0, 64, 2)).upper())
        c = self.client(G.TlsOptions(pin_sha256=pin))
        c.step()
        self.assertTrue(c.status["ok"], c.status)
        self.assertEqual(len(self.st.batches), 1)

    def test_pinned_mismatch_is_refused_whatever_the_ca(self):
        c = self.client(G.TlsOptions(pin_sha256="ab" * 32, ca_file=str(self.cert)))
        c.step()
        self.assertEqual(c.status, {"ok": False, "label": "certificate does not match the paired station (re-pair?)"})
        self.assertEqual(self.st.batches, [])

    def test_insecure_accepts_and_warns(self):
        with self.assertLogs("htfp.gs", logging.WARNING) as logs:
            c = self.client(G.TlsOptions(insecure=True))
        self.assertIn("NOT checked", "\n".join(logs.output))
        c.step()
        self.assertTrue(c.status["ok"], c.status)
        self.assertEqual(G.TlsOptions(insecure=True).describe(), "certificate IGNORED (insecure)")

    def test_sd_upload_uses_the_same_tls(self):
        self.uploads = []
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "HTFP_LAUNCH_0001.CSV"
            p.write_bytes((FIX / "HTFP_LAUNCH_0001.CSV").read_bytes())
            bad = self.client(G.TlsOptions(pin_sha256="cd" * 32))
            bad.queue_upload(p)
            bad._upload_token, bad._view_token = TOKEN, None
            bad._do_uploads()
            self.assertEqual(self.st.uploads, [])
            self.assertEqual(self.uploads[-1]["status"], "retrying")
            self.assertIn("does not match", self.uploads[-1]["message"])
            good = self.client(G.TlsOptions(pin_sha256=self.fp))
            good.queue_upload(p)
            good._do_uploads()
        self.assertEqual(self.st.uploads, [(FIX / "HTFP_LAUNCH_0001.CSV").read_bytes()])
        self.assertEqual(self.uploads[-1]["http"], 202)

    def test_pairing_over_https_needs_a_ca_or_ignore(self):
        self.st.claim_reply = ok_reply(fp=None)
        with self.assertRaises(GP.PairingError) as e:
            GP.claim(self.st.url, "ABCD-EF12", device_name="htfp", device_id="d1")
        self.assertEqual(e.exception.code, "tls")
        self.assertIn("pair over http://127.0.0.1:3000", str(e.exception))
        # Ignoring the certificate: the one this connection used is pinned.
        p = GP.claim(self.st.url, "ABCD-EF12", device_name="htfp", device_id="d1",
                     tls=G.TlsOptions(insecure=True))
        self.assertEqual((p.url, p.tls_cert_sha256), (self.st.url, self.fp))
        # A CA file works too, and the station's own fingerprint must match.
        self.st.claim_reply = ok_reply(fp=self.fp)
        p = GP.claim(self.st.url, "ABCD-EF12", device_name="htfp", device_id="d1",
                     tls=G.TlsOptions(ca_file=str(self.cert)))
        self.assertEqual(p.tls_cert_sha256, self.fp)

    def test_pairing_refuses_a_certificate_other_than_the_station_reports(self):
        self.st.claim_reply = ok_reply(fp="ef" * 32)
        with self.assertRaises(GP.PairingError) as e:
            GP.claim(self.st.url, "ABCD-EF12", device_name="htfp", device_id="d1", tls=G.TlsOptions(insecure=True))
        self.assertEqual(e.exception.code, "tls")


class Pairing(unittest.TestCase):
    def setUp(self):
        self.st = Station().start()
        self.tmp = tempfile.TemporaryDirectory()
        self.store = GP.PairingStore(Path(self.tmp.name) / "htfp_gs_pairing.json")

    def tearDown(self):
        self.st.stop()
        self.tmp.cleanup()

    def test_code_and_url_normalisation(self):
        for text in ("abcd-ef12", "ABCD EF12", " abcd-ef-12 ", "abcdef12"):
            self.assertEqual(GP.normalize_code(text), "ABCD-EF12")
        for bad in ("ABC", "ABCD-EF12-3", "ABCD_EF12", ""):
            with self.assertRaises(ValueError):
                GP.normalize_code(bad)
        self.assertEqual(GP.normalize_station_url("gs.local"), "http://gs.local:3000")
        self.assertEqual(GP.normalize_station_url("10.0.0.5:8080/"), "http://10.0.0.5:8080")
        self.assertEqual(GP.normalize_station_url("https://gs.local:3443"), "https://gs.local:3443")
        with self.assertRaises(ValueError):
            GP.normalize_station_url("ftp://gs.local")

    def test_pair_ok_stores_0600_and_moves_to_pinned_https(self):
        fp = "0f" * 32
        self.st.claim_reply = ok_reply(fp=fp.upper())
        did = self.store.device_id()
        self.assertEqual(self.store.device_id(), did)                  # stable
        records = []
        handler = logging.Handler()
        handler.emit = lambda r: records.append(r.getMessage())
        lg = logging.getLogger("htfp.gs")
        lg.addHandler(handler)
        old_level = lg.level
        lg.setLevel(logging.DEBUG)
        try:
            p = GP.claim(self.st.url.replace("http://", ""), "abcd ef12", device_name="HTFP stand",
                         device_id=did)
        finally:
            lg.removeHandler(handler)
            lg.setLevel(old_level)
        self.assertEqual(self.st.claims, [{"code": "ABCD-EF12", "kind": "HTFP", "device_name": "HTFP stand",
                                           "device_id": did}])
        self.assertEqual(p.url, "https://127.0.0.1:3443")              # paired over http, then pinned https
        self.assertEqual(p.tls_cert_sha256, fp)
        self.assertEqual((p.station_name, p.token_id, p.http_port, p.https_port), ("Main GS", "tok-7", 3000, 3443))
        self.store.save(p)
        mode = stat.S_IMODE(os.stat(self.store.path).st_mode)
        if os.name == "posix":
            self.assertEqual(mode, 0o600)
        self.assertEqual(self.store.load().token, TOKEN)
        self.assertEqual(self.store.device_id(), did)
        # The token is never logged nor in a repr.
        self.assertTrue(records)
        self.assertFalse(any(TOKEN in r or "secret-token" in r for r in records), records)
        self.assertNotIn(TOKEN, repr(p))
        cfg = GP.GsSetup(store=self.store).config()
        self.assertNotIn(TOKEN, repr(cfg))
        self.assertEqual((cfg.url, cfg.upload_token, cfg.tls.mode, cfg.tls.pin_sha256),
                         ("https://127.0.0.1:3443", TOKEN, "pinned", fp))
        # Forget keeps the device id.
        self.store.forget()
        self.assertIsNone(self.store.load())
        self.assertEqual(self.store.device_id(), did)
        self.assertIsNone(GP.GsSetup(store=self.store).config())

    def test_pair_over_http_can_stay_on_http(self):
        self.st.claim_reply = ok_reply(fp="0f" * 32)
        p = GP.claim(self.st.url, "ABCD-EF12", device_name="x", device_id="d", use_https_after=False)
        self.assertEqual(p.url, self.st.url)
        self.st.claim_reply = ok_reply(fp=None)                         # no https on the station
        p = GP.claim(self.st.url, "ABCD-EF12", device_name="x", device_id="d")
        self.assertEqual((p.url, p.tls_cert_sha256), (self.st.url, None))

    def test_invalid_code(self):
        self.st.claim_reply = (403, {"code": "pairing_code_invalid"}, {})
        with self.assertRaises(GP.PairingError) as e:
            GP.claim(self.st.url, "ABCD-EF12", device_name="x", device_id="d")
        self.assertEqual(e.exception.code, "invalid")
        self.assertIsNone(self.store.load())
        with self.assertRaises(GP.PairingError) as e:
            GP.claim(self.st.url, "ABC", device_name="x", device_id="d")
        self.assertEqual(e.exception.code, "input")
        self.assertEqual(len(self.st.claims), 1)                       # a malformed code is not sent

    def test_rate_limited(self):
        self.st.claim_reply = (429, {"retry_after_ms": 3000}, {})
        with self.assertRaises(GP.PairingError) as e:
            GP.claim(self.st.url, "ABCD-EF12", device_name="x", device_id="d")
        self.assertEqual((e.exception.code, e.exception.retry_after_ms), ("rate_limited", 3000.0))
        self.assertIn("3 s", str(e.exception))
        self.st.claim_reply = (429, {}, {"Retry-After": "7"})
        with self.assertRaises(GP.PairingError) as e:
            GP.claim(self.st.url, "ABCD-EF12", device_name="x", device_id="d")
        self.assertEqual(e.exception.retry_after_ms, 7000.0)

    def test_a_reply_without_a_gsu1_token_is_refused(self):
        self.st.claim_reply = (200, {"token": "nope"}, {})
        with self.assertRaises(GP.PairingError) as e:
            GP.claim(self.st.url, "ABCD-EF12", device_name="x", device_id="d")
        self.assertEqual(e.exception.code, "bad_reply")

    def test_unreachable(self):
        url = self.st.url
        self.st.stop()
        self.st = Station().start()       # tearDown stops this one
        with self.assertRaises(GP.PairingError) as e:
            GP.claim(url, "ABCD-EF12", device_name="x", device_id="d", timeout=1.0)
        self.assertEqual(e.exception.code, "unreachable")

    def test_paired_client_streams_with_the_stored_token(self):
        self.st.claim_reply = ok_reply(fp=None)
        self.store.save(GP.claim(self.st.url, "ABCD-EF12", device_name="x", device_id="d"))
        cfg = GP.GsSetup(store=self.store).config()
        c = G.GsClient(cfg.url, upload_token=cfg.upload_token, view_token=None, tls=cfg.tls,
                       on_clock=lambda *a: None)
        try:
            c.step()
        finally:
            c._http.close()
        self.assertTrue(c.status["ok"], c.status)
        self.assertEqual(len(self.st.batches), 1)

    def test_setup_precedence(self):
        p = GP.Pairing(url="https://gs.local:3443", token=TOKEN, tls_cert_sha256="1a" * 32,
                       expires_at_ms=int(time.time() * 1000 + 3 * 86_400_000), station_name="Main GS")
        self.store.save(p)
        # The manual token wins; the pin follows the station.
        cfg = GP.GsSetup(upload_token_arg="gsu1.manual", store=self.store).config()
        self.assertEqual((cfg.url, cfg.upload_token, cfg.tls.mode), ("https://gs.local:3443", "gsu1.manual", "pinned"))
        # --gs to another station: neither the pairing's token nor its pin.
        cfg = GP.GsSetup(url_arg="http://other:3000", store=self.store).config()
        self.assertEqual((cfg.upload_token, cfg.tls.pin_sha256), (None, None))
        # --gs to the same host over http still uses the pairing's token.
        self.assertEqual(GP.GsSetup(url_arg="http://gs.local:3000", store=self.store).config().upload_token, TOKEN)
        # Ignore certificate: stored, or on the command line.
        self.store.tls_insecure = True
        self.assertEqual(GP.GsSetup(store=self.store).config().tls.mode, "insecure")
        self.store.tls_insecure = False
        self.assertEqual(GP.GsSetup(store=self.store, insecure_cli=True).config().tls.mode, "insecure")
        # Expiry: warn within 7 days.
        self.assertTrue(p.expiring_soon())
        self.assertIn("re-pair soon", p.expiry_text())
        self.assertFalse(GP.Pairing(url="x", token=TOKEN, expires_at_ms=int(time.time() * 1000 + 30 * 86_400_000))
                         .expiring_soon())
        self.assertTrue(GP.Pairing(url="x", token=TOKEN, expires_at_ms=1).expired())

    @unittest.skipIf(importlib.util.find_spec("PyQt6") is None, "PyQt6 not installed (main.py imports it)")
    def test_headless_pair_and_forget(self):
        self.st.claim_reply = ok_reply(fp=None)
        store_path = Path(self.tmp.name) / "cli.json"
        out = subprocess.run([sys.executable, str(ROOT / "ui" / "UI" / "main.py"), "--gs", self.st.url,
                              "--gs-pair", "abcd-ef12", "--gs-device-name", "stand", "--gs-pairing-file",
                              str(store_path)], capture_output=True, text=True, timeout=60,
                             env={**os.environ, "QT_QPA_PLATFORM": "offscreen"})
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertIn("Paired with Main GS", out.stdout)
        self.assertNotIn(TOKEN, out.stdout + out.stderr)
        self.assertEqual(GP.PairingStore(store_path).load().token, TOKEN)
        self.assertEqual(self.st.claims[-1]["device_name"], "stand")
        self.st.claim_reply = (403, {"code": "pairing_code_invalid"}, {})
        out = subprocess.run([sys.executable, str(ROOT / "ui" / "UI" / "main.py"), "--gs", self.st.url,
                              "--gs-pair", "abcd-ef12", "--gs-pairing-file", str(store_path)],
                             capture_output=True, text=True, timeout=60,
                             env={**os.environ, "QT_QPA_PLATFORM": "offscreen"})
        self.assertEqual(out.returncode, 1)
        self.assertIn("did not accept that code", out.stderr)
        out = subprocess.run([sys.executable, str(ROOT / "ui" / "UI" / "main.py"), "--gs-forget",
                              "--gs-pairing-file", str(store_path)], capture_output=True, text=True, timeout=60)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertIsNone(GP.PairingStore(store_path).load())


if __name__ == "__main__":
    unittest.main()
