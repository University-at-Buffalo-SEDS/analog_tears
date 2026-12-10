#!/usr/bin/env python3
"""Simulated HTFP soak against a ground station: dropouts, backfill and the
station-owned calibration, end to end, with injected faults.

The real HTFP worker (ui/UI/main.py RadioWorker) and GS client (gs_link.py)
run headless with the simulated board (~300 samples/s of 1000 kg
conversions, the real rate), stream_id SIM-..., PT role off by default, no
launch-file uploads and their own data folder (never the real HTFP's
Data/, gs_link.log or station calibration cache). The GS client talks to the
station through a local fault proxy (127.0.0.1, plain TCP passthrough, so a
pinned https certificate still matches), so faults never touch the Mac's
network, the VPN or the real HTFP UI.

Faults (--fault, repeatable; times in seconds from the start):
  T:late:DUR:DELAY    the simulated radio delivers DELAY s late for DUR s
  T:outage:DUR        the proxy black-holes the station for DUR s (requests time out)
  T:restart:DUR       the proxy resets every connection and refuses new ones for DUR s
  T:rail50:DUR        the simulated 50 kg cell reads railed (in fault) for DUR s
Default schedule (--minutes 60): 600:late:60:2, 1200:outage:30,
1800:outage:180, 2700:restart:20, 3300:rail50:60.

--walkthrough: the calibration walkthrough instead of the soak. It waits for
the station's HTFP calibration revision to change three times (calibrate
htfp_kg1000; Re-zero; Undo), printing what to do in the GS tab, then rails
the 50 kg cell. Each step is checked from the batches actually sent.

Output (--out, default ui/UI/Data/soak/<stream_id>/):
  per_second.csv   utc second, produced (1000 kg conversions decoded),
                   queued (to the GS client as network time), accepted (acked
                   by the station: newer than the last acked and at or before
                   last_accepted_utc_ms of a 200 / 503 partial reply)
  requests.jsonl   every live POST: time, status, code, samples, duration, accepted,
                   delay_ms (send time, as station time, minus the newest utc_ms)
                   and the ages of the control object
  timeline.jsonl   faults, client status changes, time-check state, buffer
                   depth and totals every 10 s, calibration revisions
  report.json      totals, losses (seconds with queued > accepted), per-fault
                   recovery and backfill, the station's GET status at the end
  Data/gs_link.log the client's own log
For station truth, count the station's HTFP_LIVE rows per second for the
stream_id and compare with per_second.csv.

Usage:
  python3 tools/gs_soak.py --pairing-file F [--minutes 60] [--fault ...]
  python3 tools/gs_soak.py --pairing-file F --walkthrough
  python3 tools/gs_soak.py --local-fake --minutes 3 --scale 0.05   # self-test, no station
"""
from __future__ import annotations

import argparse
import dataclasses
import http.server
import json
import os
import select
import socket
import struct
import sys
import threading
import time
import urllib.parse
from collections import defaultdict, deque
from pathlib import Path
from typing import Optional

ROOT = Path(__file__).resolve().parents[1]
UI = ROOT / "ui" / "UI"
sys.path.insert(0, str(UI))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6 import QtCore  # noqa: E402

import gs_link as G  # noqa: E402
import gs_pairing as GP  # noqa: E402
import main as M  # noqa: E402

DEFAULT_FAULTS = ["600:late:60:2", "1200:outage:30", "1800:outage:180", "2700:restart:20", "3300:rail50:60"]


def utc_iso(t: Optional[float] = None) -> str:
    t = time.time() if t is None else t
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t)) + f".{int(t * 1000) % 1000:03d}Z"


# ---------------------------------------------------------------- fault proxy
class FaultProxy(threading.Thread):
    """127.0.0.1:port -> target, TCP passthrough with three modes:
    pass, blackhole (bytes go nowhere, nothing comes back: a dead route) and
    reset (every connection reset, new ones refused: a station restart)."""

    def __init__(self, host: str, port: int) -> None:
        super().__init__(daemon=True, name="fault-proxy")
        self.target = (host, port)
        self.mode = "pass"
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", 0))
        self._srv.listen(16)
        self.port = self._srv.getsockname()[1]
        self._conns: list[tuple[socket.socket, Optional[socket.socket]]] = []
        self._lock = threading.Lock()

    @staticmethod
    def _rst(s: Optional[socket.socket]) -> None:
        if s is None:
            return
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
        except OSError:
            pass
        try:
            s.close()
        except OSError:
            pass

    def set_mode(self, mode: str) -> None:
        self.mode = mode
        if mode == "reset":
            with self._lock:
                for c, u in self._conns:
                    self._rst(c)
                    self._rst(u)
                self._conns.clear()

    def run(self) -> None:
        while True:
            c, _ = self._srv.accept()
            if self.mode == "reset":
                self._rst(c)
                continue
            threading.Thread(target=self._serve, args=(c,), daemon=True).start()

    def _serve(self, c: socket.socket) -> None:
        u = None
        if self.mode == "pass":
            try:
                u = socket.create_connection(self.target, timeout=5)
            except OSError:
                self._rst(c)
                return
        with self._lock:
            self._conns.append((c, u))
        try:
            while True:
                socks = [c] + ([u] if u is not None and self.mode == "pass" else [])
                r, _, _ = select.select(socks, [], [], 0.2)
                if self.mode == "reset":
                    return
                for s in r:
                    data = s.recv(65536)
                    if not data:
                        return
                    if self.mode == "blackhole":
                        continue                     # swallowed: no reply ever comes
                    if u is None:                    # opened while black-holed: no upstream
                        continue
                    (u if s is c else c).sendall(data)
        except OSError:
            pass
        finally:
            with self._lock:
                self._conns = [x for x in self._conns if x[0] is not c]
            self._rst(c)
            self._rst(u)


# ---------------------------------------------------------------- local fake station
class _FakeStation(http.server.ThreadingHTTPServer):
    """A minimal station for --local-fake self-tests: the live ingest with
    dedup, raw_volts / htfp_calibration features, max_late_ms 300000."""

    def __init__(self) -> None:
        super().__init__(("127.0.0.1", 0), _FakeHandler)
        self.last_ms = -1
        self.rows = 0


class _FakeHandler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, obj):
        b = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_POST(self):  # noqa: N802
        st = self.server
        req = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
        acc = [s for s in req["samples"] if s["utc_ms"] > st.last_ms]
        if acc:
            st.last_ms = acc[-1]["utc_ms"]
            st.rows += len(acc)
        self._send(200, {"status": "ok", "accepted": len(acc), "duplicates": len(req["samples"]) - len(acc),
                         "last_accepted_utc_ms": st.last_ms, "server_utc_ms": time.time() * 1000,
                         "features": ["kg1000_absent", "pressure_absent", "per_field_validation", "raw_volts",
                                      "control_source"],
                         "control": {"token": f"{time.monotonic_ns():x}", "selected": True, "in_use": True,
                                     "stage": "fill", "ready": True, "banner": "Soak test", "conditions": []},
                         "limits": {"batches_per_s": 20, "samples_per_s": 2500, "max_late_ms": 300000},
                         "launch_clock": {"kind": "idle", "anchor_timestamp_ms": None, "duration_ms": 10000}})

    def do_GET(self):  # noqa: N802
        self._send(200, {"connected": True, "rows": self.server.rows, "last_accepted_utc_ms": self.server.last_ms})


# ---------------------------------------------------------------- the harness
class Soak:
    def __init__(self, args) -> None:
        self.args = args
        self.app = QtCore.QCoreApplication.instance() or QtCore.QCoreApplication([])
        self.t_start = time.monotonic()
        self.lock = threading.Lock()
        self.produced: dict[int, int] = defaultdict(int)
        self.queued: dict[int, int] = defaultdict(int)
        self.accepted: dict[int, int] = defaultdict(int)
        self.acked_ms = -1
        self.delays: list[int] = []                             # ms, one per batch with samples
        self.events: list[dict] = []
        self.sent_fields: deque[set] = deque(maxlen=2000)       # field sets of recently sent samples
        self.sent_batches: deque[dict] = deque(maxlen=500)      # batch-level keys of recent sends
        self.station_url, cfg = self._station()
        self.worker = M.RadioWorker(com_port="SIM", calibration_path=Path(args.calibration),
                                    data_dir=self.out / "Data", pt_role=args.pt_role,
                                    gs_setup=GP.GsSetup())        # no GS yet: ours goes through the proxy
        self.worker._gs = self.worker._make_gs(cfg)
        self.gs = self.worker._gs
        self.gs.stream_id = self.stream_id
        self.gs.queue_upload = lambda path: self.event("upload_suppressed", file=str(path))
        self._hook()

    # -- setup -------------------------------------------------------------
    def _station(self):
        a = self.args
        if a.local_fake:
            self.fake = _FakeStation()
            threading.Thread(target=self.fake.serve_forever, daemon=True).start()
            host, port, scheme = "127.0.0.1", self.fake.server_address[1], "http"
            token, tls = "gsu1.local-fake", G.TlsOptions()
        else:
            pairing = GP.PairingStore(Path(a.pairing_file)).load()
            if pairing is None:
                sys.exit(f"no pairing in {a.pairing_file}: pair first (main.py --gs URL --gs-pair CODE "
                         f"--gs-pairing-file {a.pairing_file})")
            u = urllib.parse.urlsplit(pairing.url)
            scheme, host = u.scheme, u.hostname
            port = u.port or (443 if scheme == "https" else 80)
            token = pairing.token
            tls = G.TlsOptions(pin_sha256=pairing.tls_cert_sha256) if scheme == "https" else G.TlsOptions()
        self.proxy = FaultProxy(host, port)
        self.proxy.start()
        self.stream_id = f"{G.SIM_STREAM_PREFIX}soak-{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}"
        self.out = Path(a.out) if a.out else UI / "Data" / "soak" / self.stream_id
        self.out.mkdir(parents=True, exist_ok=True)
        self.station = f"{scheme}://{host}:{port}"
        cfg = G.GsConfig(url=f"{scheme}://127.0.0.1:{self.proxy.port}", upload_token=token, tls=tls)
        return self.station, cfg

    def _hook(self) -> None:
        w, gs = self.worker, self.gs
        orig_handle = w._handle_samples

        def handle(samples, batch, block=None):
            for s in samples:
                if s.channel == 1:
                    self.produced[s.utc_us // 1_000_000] += 1
            return orig_handle(samples, batch, block)
        w._handle_samples = handle

        orig_queue = gs.queue_samples

        def queue(samples):
            for s in samples:
                self.queued[s.utc_ms // 1000] += 1
            return orig_queue(samples)
        gs.queue_samples = queue

        orig_req = gs._http.request
        req_log = open(self.out / "requests.jsonl", "a", encoding="utf-8")

        def request(method, path, token, body=None, content_type=None, timeout=None):
            t0, net0 = time.time(), gs.clock.now_ms()
            err, status, data, headers = None, None, b"", {}
            try:
                status, data, headers = orig_req(method, path, token, body, content_type, timeout=timeout)
                return status, data, headers
            except Exception as e:
                err = f"{type(e).__name__}: {e}"
                raise
            finally:
                if path == "/api/ingest/live/HTFP" and method == "POST":
                    self._account(t0, body, status, data, err, req_log, net0)
        gs._http.request = request

        orig_status = gs._set_status

        def set_status(ok, label):
            if label != gs.status.get("label"):
                self.event("gs_status", ok=ok, label=label)
            return orig_status(ok, label)
        gs._set_status = set_status

        orig_cb = gs._on_calibration

        def on_cal(cal):
            self.event("station_calibration", revision=(cal or {}).get("revision"),
                       owned=[k for k, v in ((cal or {}).get("channels") or {}).items() if v])
            return orig_cb(cal)
        gs._on_calibration = on_cal

        self.input_stopped = False
        self.radio_late_until = 0.0
        self.radio_delay = 0.0
        held: deque[tuple[float, bytes]] = deque()
        orig_read = w.radio.read

        def read():
            if self.input_stopped:
                return b""                       # shutting down: let the client drain
            data = orig_read()
            now = time.monotonic()
            if data:
                if now < self.radio_late_until or held:
                    held.append((now + (self.radio_delay if now < self.radio_late_until else 0.0), data))
                else:
                    return data
            out = bytearray()
            while held and held[0][0] <= now:
                out += held.popleft()[1]
            return bytes(out)
        w.radio.read = read

    def _account(self, t0, body, status, data, err, log, net0=None) -> None:
        try:
            req = json.loads(body) if body else {}
        except ValueError:
            req = {}
        try:
            reply = json.loads(data) if data else {}
        except ValueError:
            reply = {}
        if not isinstance(reply, dict):
            reply = {}
        samples = req.get("samples") or []
        delay = round(net0 - samples[-1]["utc_ms"]) if samples and net0 is not None else None
        ctl = req.get("control") or {}
        accepted = 0
        last = reply.get("last_accepted_utc_ms")
        with self.lock:
            if delay is not None:
                self.delays.append(delay)
            if status in (200, 503) and isinstance(last, (int, float)):
                for s in samples:
                    if self.acked_ms < s["utc_ms"] <= last:
                        self.accepted[s["utc_ms"] // 1000] += 1
                        accepted += 1
                self.acked_ms = max(self.acked_ms, int(last))
            for s in samples[-50:]:
                self.sent_fields.append(set(s))
            self.sent_batches.append({k: v for k, v in req.items() if k != "samples"} | {"n": len(samples)})
        log.write(json.dumps({"t": utc_iso(t0), "ms": round((time.time() - t0) * 1000), "status": status,
                              "code": reply.get("code"), "err": err, "n": len(samples), "accepted": accepted,
                              "server_accepted": reply.get("accepted"), "duplicates": reply.get("duplicates"),
                              "last_accepted": last, "delay_ms": delay,
                              "newest_received_age_ms": ctl.get("newest_received_age_ms"),
                              "input_age_ms": {k: v.get("age_ms") for k, v in (ctl.get("inputs") or {}).items()}})
                  + "\n")
        log.flush()

    def event(self, what: str, **kw) -> None:
        e = {"t": utc_iso(), "s": round(time.monotonic() - self.t_start, 1), "event": what, **kw}
        with self.lock:
            self.events.append(e)
            with open(self.out / "timeline.jsonl", "a", encoding="utf-8") as f:
                f.write(json.dumps(e, default=str) + "\n")
        print(f"[{e['s']:>7.1f} s] {what} {json.dumps(kw, default=str)}", flush=True)

    # -- run ---------------------------------------------------------------
    def pump(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.app.processEvents()
            time.sleep(0.01)
            self._snapshot()

    _next_snap = 0.0

    def _snapshot(self) -> None:
        now = time.monotonic()
        if now < self._next_snap:
            return
        self._next_snap = now + 10.0
        gs, tc = self.gs, self.worker._time_check
        with gs._lock:
            depth = len(gs._live)
        self.event("snapshot", buffer=depth, time_check=tc.state, clock_steady=tc.clock_steady,
                   status=gs.status.get("label"), totals=dict(gs.totals), max_late_ms=gs.max_late_ms,
                   features=sorted(gs.features or []))

    def apply_fault(self, kind: str, dur: float, extra: Optional[float]) -> None:
        sim = self.worker.radio.sim
        if kind == "late":
            self.radio_delay = extra or 2.0
            self.radio_late_until = time.monotonic() + dur
        elif kind in ("outage", "restart"):
            self.proxy.set_mode("blackhole" if kind == "outage" else "reset")
        elif kind == "rail50":
            sim.rail_channel(0, 0)

    def clear_fault(self, kind: str) -> None:
        if kind in ("outage", "restart"):
            self.proxy.set_mode("pass")
        elif kind == "rail50":
            self.worker.radio.sim.rail_channel(0, None)

    def soak(self) -> None:
        a = self.args
        faults = []
        for spec in (a.fault or DEFAULT_FAULTS):
            p = spec.split(":")
            faults.append((float(p[0]) * a.scale, p[1], float(p[2]) * a.scale, float(p[3]) if len(p) > 3 else None))
        faults.sort()
        total = a.minutes * 60.0 * a.scale
        self.event("start", station=self.station, stream_id=self.stream_id, seconds=total, faults=faults,
                   pt_role=a.pt_role)
        self.worker.start()
        active: list[tuple[float, str]] = []
        self.fault_log = []
        while time.monotonic() - self.t_start < total:
            el = time.monotonic() - self.t_start
            while faults and faults[0][0] <= el:
                at, kind, dur, extra = faults.pop(0)
                self.apply_fault(kind, dur, extra)
                active.append((el + dur, kind))
                self.fault_log.append({"kind": kind, "start": utc_iso(), "start_s": round(el, 1), "dur_s": dur,
                                       "delay_s": extra})
                self.event("fault_start", fault=kind, dur_s=dur, delay_s=extra)
            for end, kind in list(active):
                if el >= end:
                    self.clear_fault(kind)
                    active.remove((end, kind))
                    self.event("fault_end", fault=kind)
            self.pump(0.2)
        self.pump(min(30.0, 300.0 * a.scale + 5))   # let the backlog drain
        self.finish()

    # -- walkthrough ---------------------------------------------------------
    def wait_revision(self, prompt: str, timeout_s: float) -> Optional[int]:
        before = self.gs.calibration_revision
        self.event("walkthrough_prompt", prompt=prompt, current_revision=before)
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            self.pump(0.5)
            if self.gs.calibration_revision != before:
                rev = self.gs.calibration_revision
                self.pump(3.0)
                return rev
        return None

    def recent(self, field: str) -> tuple[int, int]:
        with self.lock:
            sets = list(self.sent_fields)[-200:]
        return sum(field in s for s in sets), len(sets)

    def walkthrough(self) -> None:
        a = self.args
        self.event("start", station=self.station, stream_id=self.stream_id, mode="walkthrough", pt_role=a.pt_role)
        self.worker.start()
        steps = {}
        self.pump(45.0)
        feats = sorted(self.gs.features or [])
        n, of = self.recent("kg1000_v")
        steps["1_raw_rows"] = {"ok": "raw_volts" in feats and n > 0, "kg1000_v_in": f"{n}/{of}", "features": feats}
        self.event("step", **steps["1_raw_rows"])
        rev = self.wait_revision("In the GS calibration tab, calibrate the HTFP 1000 kg cell (htfp_kg1000) "
                                 "from the live HTFP_KG1000_V and save.", a.step_timeout)
        batches = [b for b in list(self.sent_batches)[-20:] if b["n"]]
        steps["2_calibrate"] = {"ok": rev is not None and self.worker._cal.sources.get("ch1") == "station"
                                and any(b.get("calibration_revision") == rev for b in batches),
                                "revision": rev, "sources": dict(self.worker._cal.sources),
                                "station_status": self.station_status()}
        self.event("step", **{k: v for k, v in steps["2_calibrate"].items() if k != "station_status"})
        for key, prompt in (("3_rezero", "Re-zero the HTFP 1000 kg channel at the station."),
                            ("4_undo", "Undo that re-zero at the station.")):
            r = self.wait_revision(prompt, a.step_timeout)
            text = (self.out / "Data" / M.GS_LOG_NAME).read_text(errors="replace")
            steps[key] = {"ok": r is not None and f"-> r{r}:" in text, "revision": r}
            self.event("step", **steps[key])
        self.worker.radio.sim.rail_channel(0, 0)
        self.pump(15.0)
        n50, of50 = self.recent("kg50_v")
        n1000, _ = self.recent("kg1000_v")
        self.worker.radio.sim.rail_channel(0, None)
        steps["5_faulted_channel"] = {"ok": n50 == 0 and n1000 > 0, "kg50_v_in": f"{n50}/{of50}",
                                      "kg1000_v_in": f"{n1000}/{of50}"}
        self.event("step", **steps["5_faulted_channel"])
        self.pump(5.0)
        self.walk = steps
        self.finish()

    # -- report --------------------------------------------------------------
    def station_status(self) -> Optional[dict]:
        try:
            st, data, _ = self.gs._http.request("GET", "/api/ingest/live/HTFP", self.gs._upload_token)
            return json.loads(data) if st == 200 else {"http": st}
        except Exception as e:
            return {"error": type(e).__name__}

    def finish(self) -> None:
        w = self.worker
        self.input_stopped = True                # no new samples; the queued ones go out
        end = time.monotonic() + 30.0
        while time.monotonic() < end:
            self.pump(0.5)
            with self.gs._lock:
                if not self.gs._live:
                    break
        self.pump(1.0)
        w.stop()
        w.wait(10_000)
        secs = sorted(set(self.produced) | set(self.queued) | set(self.accepted))
        with open(self.out / "per_second.csv", "w", encoding="utf-8") as f:
            f.write("utc_s,utc_iso,produced,queued,accepted\n")
            for s in secs:
                f.write(f"{s},{utc_iso(s)},{self.produced.get(s, 0)},{self.queued.get(s, 0)},"
                        f"{self.accepted.get(s, 0)}\n")
        losses = [s for s in secs if self.queued.get(s, 0) > self.accepted.get(s, 0)]
        not_queued = [s for s in secs[1:-1] if self.produced.get(s, 0) and not self.queued.get(s, 0)]
        runs = []
        for group in (losses, not_queued):
            r, out = None, []
            for s in group:
                if r and s == r[1] + 1:
                    r[1] = s
                else:
                    r = [s, s]
                    out.append(r)
            runs.append([{"from": utc_iso(a), "to": utc_iso(b + 1), "seconds": b - a + 1} for a, b in out])
        d = sorted(self.delays)
        pick = lambda q: d[min(len(d) - 1, int(q * len(d)))] if d else None  # noqa: E731
        report = {
            "delay_ms": {"batches": len(d), "median": pick(0.5), "p99": pick(0.99), "max": d[-1] if d else None},
            "stream_id": self.stream_id, "station": self.station, "out": str(self.out),
            "seconds": len(secs),
            "produced": sum(self.produced.values()), "queued": sum(self.queued.values()),
            "accepted": sum(self.accepted.values()),
            "lost": sum(max(0, self.queued.get(s, 0) - self.accepted.get(s, 0)) for s in secs),
            "loss_runs": runs[0], "not_queued_runs": runs[1],
            "client_totals": dict(self.gs.totals), "faults": getattr(self, "fault_log", []),
            "walkthrough": getattr(self, "walk", None), "station_status": self.station_status(),
        }
        (self.out / "report.json").write_text(json.dumps(report, indent=1, default=str))
        self.event("done", produced=report["produced"], queued=report["queued"], accepted=report["accepted"],
                   lost=report["lost"], loss_runs=len(report["loss_runs"]),
                   not_queued_runs=len(report["not_queued_runs"]), report=str(self.out / "report.json"))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--pairing-file", help="pairing store for the station (main.py --gs-pairing-file)")
    ap.add_argument("--local-fake", action="store_true", help="self-test against a built-in fake station")
    ap.add_argument("--minutes", type=float, default=60.0)
    ap.add_argument("--scale", type=float, default=1.0, help="multiply every time (0.05: a 60 min plan in 3 min)")
    ap.add_argument("--fault", action="append", help="T:kind:DUR[:DELAY], see the module doc")
    ap.add_argument("--walkthrough", action="store_true")
    ap.add_argument("--step-timeout", type=float, default=900.0, help="walkthrough: seconds to wait per step")
    ap.add_argument("--pt-role", default="off", choices=["off", "ox_tank", "chamber"])
    ap.add_argument("--calibration", default=str(UI / "loadcell_calibration.json"))
    ap.add_argument("--out")
    a = ap.parse_args()
    if not a.local_fake and not a.pairing_file:
        ap.error("--pairing-file (or --local-fake) is required")
    M.save_setting = lambda *x, **k: None       # never touch the operator's UI settings
    s = Soak(a)
    if a.walkthrough:
        s.walkthrough()
    else:
        s.soak()


if __name__ == "__main__":
    main()
