"""HTFP UI <-> ground station, against the GS contract
(GroundStation26 docs/integration/htfp-live-ingest.md and
external-board-sd-format.md; fixtures copied to tests/fixtures/gs/)."""
import csv
import http.server
import json
import struct
import math
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import gs_link as G  # noqa: E402
import gs_sd_export as X  # noqa: E402
import recording as R  # noqa: E402
from thrust_load import ThrustLoad  # noqa: E402

FIX = ROOT / "tests" / "fixtures" / "gs"
# Batch flags newer than the copied GS fixtures (kg1000_absent, pressure_absent).
ABSENT_FLAGS = {"kg1000_absent", "pressure_absent"}


class Clock(unittest.TestCase):
    def test_launch_clock_forms(self):
        now = 1_000_000.0
        self.assertIsNone(G.t0_from_clock({"kind": "idle"}, now).t0_net_ms)
        # A live station: t_minus anchor = countdown start, duration = its length.
        self.assertEqual(G.t0_from_clock({"kind": "t_minus", "anchor_timestamp_ms": 990_000,
                                          "duration_ms": 10_000}, now).t0_net_ms, 1_000_000)
        self.assertEqual(G.t0_from_clock({"kind": "t_plus", "anchor_timestamp_ms": 999_000}, now).t0_net_ms, 999_000)
        # The simulator's anchorless form.
        self.assertEqual(G.t0_from_clock({"kind": "t_minus", "duration_ms": 4000}, now).t0_net_ms, now + 4000)
        self.assertEqual(G.t0_from_clock({"kind": "t_plus", "duration_ms": 3000}, now).t0_net_ms, now - 3000)
        # t0_utc_ms from an ingest reply wins.
        self.assertEqual(G.t0_from_clock({"kind": "t_plus", "anchor_timestamp_ms": 1}, now, 5).t0_net_ms, 5)

    def test_network_clock_takes_the_shortest_round_trip(self):
        host = [10_000.0]
        c = G.NetworkClock(lambda: host[0])
        c.add(1000, 1100, 51_080)   # rtt 100: offset 50_030
        c.add(2000, 2010, 52_015)   # rtt 10: offset 50_010
        c.add(3000, 3500, 99_999)   # rtt 500: ignored
        self.assertEqual(c.offset_ms, 50_010)
        self.assertEqual(c.now_ms(), 60_010)
        self.assertEqual(c.to_host_ms(60_010), 10_000)


class ThrustLoadDefinition(unittest.TestCase):
    """htfp-live-ingest.md section 1, with the 2026-11-16 numbers."""

    def feed(self, tl, t0, t1, kg50, step=10):
        for t in range(t0, t1, step):
            tl.add_kg50(t, kg50(t))

    def test_outside_a_fire_it_is_kg1000_plus_negative_kg50(self):
        tl = ThrustLoad()
        tl.add_kg50(0, 5.65)
        self.assertEqual(tl.load(100, 0.0), 0.0)
        tl.add_kg50(200, -3.0)
        self.assertEqual(tl.load(250, 10.0), 13.0)

    def test_inside_the_window_the_reference_is_the_pre_ignition_median(self):
        tl = ThrustLoad()
        T0 = 100_000
        self.feed(tl, 90_000, T0 - 200, lambda t: 5.65)          # propellant on the hook
        tl.set_t0(T0)
        tl.add_kg50(T0 + 500, -38.23)                            # fully unloaded
        self.assertAlmostEqual(tl.load(T0 + 500, 250.0), 250.0 + 5.65 + 38.23)
        tl.add_kg50(T0 + 1000, 2.0)                              # partly back on the hook
        self.assertAlmostEqual(tl.load(T0 + 1000, 0.0), 3.65)
        tl.add_kg50(T0 + 21_000, -1.0)                           # after T0 + 20 s: the tare again
        self.assertAlmostEqual(tl.load(T0 + 21_000, 0.0), 1.0)

    def test_stale_kg50_makes_the_load_invalid(self):
        tl = ThrustLoad()
        tl.add_kg50(0, 1.0)
        self.assertTrue(math.isnan(tl.load(300, 5.0)))
        self.assertTrue(math.isnan(tl.load(100, float("nan"))))

    def test_few_reference_samples_use_the_newest_before_t0_minus_200ms(self):
        tl = ThrustLoad()
        T0 = 50_000
        tl.add_kg50(T0 - 5000, 7.0)
        tl.add_kg50(T0 - 300, 6.0)
        tl.set_t0(T0)
        tl.add_kg50(T0 + 100, -1.0)
        self.assertAlmostEqual(tl.load(T0 + 100, 0.0), 7.0)


class FakeGs(http.server.ThreadingHTTPServer):
    """The station's HTFP endpoints, enough to exercise the client."""

    def __init__(self):
        super().__init__(("127.0.0.1", 0), Handler)
        self.batches, self.uploads = [], []
        self.last_ms = -1
        self.net_offset_ms = 5_000.0       # GS network clock = host + 5 s
        self.launch_clock = {"kind": "idle", "anchor_timestamp_ms": None, "duration_ms": None}
        self.busy_next = 0
        self.upload_status = 202
        self.next_replies = []             # [(status, body, headers)] for the next ingest POSTs
        self.features = None               # a list: the reply advertises these (a newer station)
        self.limits = None
        # The station-owned HTFP calibration (GET G.HTFP_CAL_ROUTE).
        self.htfp_cal = None               # the body served, or None: 404
        self.cal_gets = 0
        self.cal_status = 200


class Handler(http.server.BaseHTTPRequestHandler):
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
        import time
        gs = self.server
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        if self.headers.get("Authorization") != "Bearer gsu1.test":
            return self._send(401, {})
        now = time.time() * 1000 + gs.net_offset_ms
        if self.path == "/api/ingest/live/HTFP":
            req = json.loads(body)
            assert req["schema"] == "gs26.htfp-live.v1" and req["source"] == "HTFP"
            gs.posts = getattr(gs, "posts", 0) + 1
            if gs.next_replies:
                code, obj, headers = gs.next_replies.pop(0)
                return self._send(code, obj, headers)
            if gs.busy_next:
                gs.busy_next -= 1
                return self._send(503, {"status": "error", "code": "busy", "retry_after_ms": 100,
                                        "server_utc_ms": now, "last_accepted_utc_ms": gs.last_ms,
                                        "launch_clock": gs.launch_clock})
            acc = [s for s in req["samples"] if s["utc_ms"] > gs.last_ms]
            if acc:
                gs.last_ms = acc[-1]["utc_ms"]
            gs.batches.append(req)
            lc = gs.launch_clock
            t0 = None if lc["kind"] == "idle" else lc["anchor_timestamp_ms"] + (lc["duration_ms"] or 0)
            return self._send(200, {"status": "ok", "seq": req.get("seq"), "accepted": len(acc),
                                    "duplicates": len(req["samples"]) - len(acc), "out_of_range": 0,
                                    "last_accepted_utc_ms": gs.last_ms, "server_utc_ms": now,
                                    "launch_clock": lc, "t0_utc_ms": t0,
                                    "tank_pressure_source": {"source": "valve_board", "reason": "healthy"},
                                    **({"features": gs.features} if gs.features is not None else {}),
                                    **({"limits": gs.limits} if gs.limits is not None else {}),
                                    **getattr(gs, "extra_reply", {})})
        if self.path == G.HTFP_CAL_ROUTE:
            req = json.loads(body)
            gs.cal_posts = getattr(gs, "cal_posts", []) + [req]
            if getattr(gs, "cal_post_reply", None):
                return self._send(*gs.cal_post_reply)
            f32 = lambda v: (struct.unpack("<f", struct.pack("<f", v))[0] if isinstance(v, float) else  # noqa: E731
                             {k: f32(x) for k, x in v.items()} if isinstance(v, dict) else
                             [f32(x) for x in v] if isinstance(v, list) else v)
            cal = gs.htfp_cal or {"revision": 0, "channels": {}}
            if getattr(gs, "change_before_post", None):        # saved at the station in the same moment
                cal = gs.htfp_cal = gs.change_before_post
                gs.change_before_post = None
                gs.extra_reply[G.HTFP_CAL_REVISION_KEY] = cal["revision"]
            if req.get("require_base_revision") and req["base_revision"] != cal["revision"]:
                return self._send(409, {"status": "error", "code": "calibration_changed", "message": "changed",
                                        "revision": cal["revision"]})
            gs.htfp_cal = {"revision": cal["revision"] + 1, "channels": {**cal["channels"], **f32(req["channels"])}}
            gs.extra_reply[G.HTFP_CAL_REVISION_KEY] = gs.htfp_cal["revision"]
            return self._send(200, {"revision": gs.htfp_cal["revision"]})
        if self.path.startswith("/api/board_sd/uploads?filename="):
            assert self.headers.get("Content-Type") == "text/csv"
            gs.uploads.append((self.path.split("=", 1)[1], body))
            return self._send(gs.upload_status, {"status": "pending" if gs.upload_status == 202 else "matched",
                                                 "upload_id": "x", "file": self.path.split("=", 1)[1]})
        self._send(404, {})


def _do_get(self):
    gs = self.server
    if self.headers.get("Authorization") != "Bearer gsu1.test":
        return self._send(401, {})
    if self.path == G.HTFP_CAL_ROUTE:
        gs.cal_gets += 1
        if gs.htfp_cal is None or gs.cal_status != 200:
            return self._send(gs.cal_status if gs.htfp_cal is not None else 404, {"status": "error"})
        return self._send(200, gs.htfp_cal)
    self._send(404, {})


Handler.do_GET = _do_get

RAW = dict(kg1000_v=0.00123, kg50_v=-0.000456, pt_v=2.5)
STATION_CAL = {"revision": 7, "channels": {
    "htfp_kg1000": {"linear": {"m": 150000.0, "b": 0.0}, "zero_raw": 0.0001, "points": [], "fit": None},
    "htfp_kg50": None,
    "htfp_pt": {"linear": {"m": 200.0, "b": 0.0}, "zero_raw": None, "points": [], "fit": None}}}


class Client(unittest.TestCase):
    def setUp(self):
        self.gs = FakeGs()
        threading.Thread(target=self.gs.serve_forever, daemon=True).start()
        self.clocks, self.uploads, self.cals_received = [], [], []
        self.c = G.GsClient(f"http://127.0.0.1:{self.gs.server_address[1]}", upload_token="gsu1.test",
                            view_token=None, on_clock=lambda c, s: self.clocks.append(c),
                            on_upload=self.uploads.append, stream_id="htfp-test",
                            on_calibration=self.cals_received.append)

    def tearDown(self):
        self.c._http.close()
        self.gs.shutdown()
        self.gs.server_close()

    def test_heartbeat_syncs_the_clock_and_reads_the_launch_clock(self):
        self.c.step()
        self.assertTrue(self.c.clock.valid)
        self.assertAlmostEqual(self.c.clock.offset_ms, 5000, delta=50)
        # Heartbeats only until the board's time agrees with the station's
        # (the worker sets time_ok): the UI says so.
        self.assertEqual(self.c.status["label"],
                         "connected; streaming starts when the board's time agrees with the station")
        now = self.c.clock.now_ms()
        self.gs.launch_clock = {"kind": "t_minus", "anchor_timestamp_ms": now - 2000, "duration_ms": 10_000}
        self.c.step()
        self.assertEqual(self.clocks[-1].kind, "t_minus")
        self.assertAlmostEqual(self.clocks[-1].t0_net_ms, now + 8000, delta=1)

    def test_samples_stream_and_resend_after_busy(self):
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t + i, 1.0, 5.0, 1.0, 600.0) for i in range(5)])
        self.c.queue_samples([G.LiveSample(t + 2, 9.0, 9.0, 9.0, None)])  # not increasing: dropped
        self.gs.busy_next = 1
        self.c.step()                       # 503: kept
        self.assertEqual(self.c.status["label"], "GS recorder busy; resending")
        self.c.step()                       # within retry_after_ms (100): not sent yet
        self.assertEqual(self.gs.batches, [b for b in self.gs.batches if not b["samples"]])
        time.sleep(0.12)
        self.c.step()                       # sent
        sent = [s for b in self.gs.batches for s in b["samples"]]
        self.assertEqual([s["utc_ms"] for s in sent], [t + i for i in range(5)])
        self.assertEqual(sent[0], {"utc_ms": t, "kg1000": 1.0, "kg50": 5.0, "load_kg": 1.0, "tank_psi": 600.0})
        self.c.step()
        self.assertEqual(len([s for b in self.gs.batches for s in b["samples"]]), 5)  # acked: not resent
        self.c.pressure_role = "off"
        self.c.queue_samples([G.LiveSample(t + 10, 1.0, 5.0, 1.0, 600.0)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertTrue(b["tank_pressure_disabled"])
        self.assertNotIn("pressure_role", b)           # off is what tank_pressure_disabled implies
        self.assertNotIn("tank_psi", b["samples"][0])

    def test_chamber_role_sends_chamber_psi(self):
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.0, 600.0)])
        self.c.pressure_role = "chamber"                # queued under ox_tank: pressure dropped
        self.c.queue_samples([G.LiveSample(t + 1, 1.0, 5.0, 1.0, 310.0)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertEqual((b["pressure_role"], b["tank_pressure_disabled"]), ("chamber", True))
        self.assertEqual([s.get("chamber_psi") for s in b["samples"]], [None, 310.0])
        self.assertFalse(any("tank_psi" in s for s in b["samples"]))

    def test_without_a_calibrated_kg50_the_batch_says_kg50_absent(self):
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.kg50_absent = True
        self.c.queue_samples([G.LiveSample(t, 12.0, None, 12.0, None)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertTrue(b["kg50_absent"])
        self.assertEqual(b["samples"], [{"utc_ms": t, "kg1000": 12.0, "load_kg": 12.0}])

    def test_kg1000_absent_batches_carry_no_kg1000_or_load(self):
        self.gs.features = list(G.FEATURES)
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t + i, None, 5.0, None, 600.0, kg1000_absent=True) for i in range(3)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertTrue(b["kg1000_absent"])
        self.assertFalse(b["kg50_absent"])
        self.assertFalse(b["pressure_absent"])
        self.assertEqual(b["samples"], [{"utc_ms": t + i, "kg50": 5.0, "tank_psi": 600.0} for i in range(3)])
        # Even a value handed in anyway is not sent for an absent channel.
        self.c.queue_samples([G.LiveSample(t + 5, 4075.0, 5.0, 4075.0, 600.0, kg1000_absent=True)])
        self.c.step()
        self.assertEqual(self.gs.batches[-1]["samples"], [{"utc_ms": t + 5, "kg50": 5.0, "tank_psi": 600.0}])

    def test_both_cells_absent_is_a_pt_only_stream(self):
        self.gs.features = list(G.FEATURES)
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.pressure_role = "chamber"
        self.c.queue_samples([G.LiveSample(t, None, None, None, 14.2, kg1000_absent=True)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertEqual((b["kg50_absent"], b["kg1000_absent"], b["pressure_absent"]), (True, True, False))
        self.assertEqual(b["samples"], [{"utc_ms": t, "chamber_psi": 14.2}])
        # Nothing but the time (PT off): not queued at all.
        self.c.pressure_role = "off"
        self.c.queue_samples([G.LiveSample(t + 1, None, None, None, None, kg1000_absent=True)])
        self.c.step()
        self.assertEqual(self.gs.batches[-1]["samples"], [])

    def test_pressure_absent_and_normal_batches(self):
        self.gs.features = list(G.FEATURES)
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.5, None, pressure_absent=True)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertEqual((b["kg50_absent"], b["kg1000_absent"], b["pressure_absent"]), (False, False, True))
        self.assertEqual(b["samples"], [{"utc_ms": t, "kg1000": 1.0, "kg50": 5.0, "load_kg": 1.5}])
        self.c.queue_samples([G.LiveSample(t + 1, 1.0, 5.0, 1.5, 600.0)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertEqual((b["kg50_absent"], b["kg1000_absent"], b["pressure_absent"]), (False, False, False))
        self.assertEqual(b["samples"], [{"utc_ms": t + 1, "kg1000": 1.0, "kg50": 5.0, "load_kg": 1.5,
                                         "tank_psi": 600.0}])

    def test_a_bad_value_drops_only_that_field(self):
        self.gs.features = list(G.FEATURES)
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t, float("nan"), 5.0, float("nan"), 600.0),
                              G.LiveSample(t + 1, 1.0, None, 1.0, float("inf"), kg50_absent=False)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertEqual(b["samples"], [{"utc_ms": t, "kg50": 5.0, "tank_psi": 600.0},
                                        {"utc_ms": t + 1, "kg1000": 1.0, "load_kg": 1.0}])
        self.assertFalse(b["kg1000_absent"])

    def test_a_batch_ends_where_a_channel_goes_absent(self):
        self.gs.features = list(G.FEATURES)
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.0, 600.0),
                              G.LiveSample(t + 1, 2.0, 5.0, 2.0, 600.0),
                              G.LiveSample(t + 2, None, 5.0, None, 600.0, kg1000_absent=True)])
        self.c.step()
        self.c.step()
        b1, b2 = self.gs.batches[-2:]
        self.assertEqual((b1["kg1000_absent"], [s["utc_ms"] for s in b1["samples"]]), (False, [t, t + 1]))
        self.assertEqual((b2["kg1000_absent"], [s["utc_ms"] for s in b2["samples"]]), (True, [t + 2]))
        # A heartbeat takes the flags the worker set.
        self.c.kg1000_absent = True
        self.c.pressure_absent = True
        self.c.step()
        b = self.gs.batches[-1]
        self.assertEqual((b["samples"], b["kg1000_absent"], b["pressure_absent"]), ([], True, True))

    def test_station_nulled_fields_show_in_the_status(self):
        self.assertEqual(G.nulled_fields({"out_of_range": 3, "kg1000_out_of_range": 3, "kg50_out_of_range": 0,
                                          "flags": ["psi_out_of_range", "something_new", 7]}), ["kg1000", "psi"])
        self.assertEqual(G.nulled_fields({"flags": None, "kg1000_out_of_range": True}), [])
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.gs.extra_reply = {"kg1000_out_of_range": 1, "flags": ["kg1000_out_of_range", "brand_new_flag"]}
        self.c.queue_samples([G.LiveSample(t, 4075.0, 5.0, 4075.0, 600.0)])
        self.c.step()
        self.assertEqual(self.c.status["label"], "streaming; station nulled: KG1000 out of range")
        self.gs.extra_reply = {}
        self.c._nulled = {k: v - G.NULLED_HOLD_MS - 1 for k, v in self.c._nulled.items()}
        self.c.step()
        self.assertEqual(self.c.status["label"], "streaming")

    def test_an_old_station_gets_only_the_old_shape(self):
        """No `features` in the reply: a station that predates the absent
        flags (deny_unknown_fields, kg1000 / load_kg required)."""
        self.c.step()
        self.assertEqual(self.c.features, frozenset())
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.0, 600.0),
                              G.LiveSample(t + 1, None, 5.0, None, 600.0, kg1000_absent=True),   # ch1 faulted
                              G.LiveSample(t + 2, float("nan"), 5.0, float("nan"), 600.0),     # one railed reading
                              G.LiveSample(t + 3, 1.0, float("nan"), float("nan"), 600.0),     # stale kg50
                              G.LiveSample(t + 4, 1.0, 5.0, 1.0, None, pressure_absent=True),  # PT faulted
                              G.LiveSample(t + 5, 2.0, None, 2.0, 600.0, kg50_absent=True)])
        for _ in range(4):
            self.c.step()
        bodies = [b for b in self.gs.batches if b["samples"]]
        for b in self.gs.batches:
            self.assertNotIn("kg1000_absent", b)
            self.assertNotIn("pressure_absent", b)
        sent = [smp for b in bodies for smp in b["samples"]]
        self.assertEqual([smp["utc_ms"] for smp in sent], [t, t + 4, t + 5])
        for smp in sent:
            self.assertIn("kg1000", smp)
            self.assertIn("load_kg", smp)
        self.assertNotIn("tank_psi", sent[1])        # a faulted PT: the old station counts it missing
        self.assertEqual(self.c.totals["not_sent"], 3)

    # ---- raw volts and the station-owned calibration --------------------
    def test_raw_volts_go_only_to_a_station_that_takes_them(self):
        t = None
        for feats in (None, ["kg1000_absent", "pressure_absent", "per_field_validation"],
                      ["kg1000_absent", "pressure_absent", "per_field_validation", "raw_volts"]):
            self.gs.features = feats
            self.c.step()
            t = int(self.c.clock.now_ms()) if t is None else t + 10
            self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.0, 600.0, **RAW)])
            self.c.step()
            smp = self.gs.batches[-1]["samples"][0]
            if feats and "raw_volts" in feats:
                self.assertEqual((smp["kg1000_v"], smp["kg50_v"], smp["pt_v"]), (0.00123, -0.000456, 2.5))
            else:
                self.assertFalse({"kg1000_v", "kg50_v", "pt_v"} & set(smp))
                self.assertEqual(smp["kg1000"], 1.0)

    def test_chip_temperatures_go_only_to_a_station_that_takes_them(self):
        base = ["kg1000_absent", "pressure_absent", "per_field_validation", "raw_volts"]
        self.gs.features = base
        self.c.step()
        t = int(self.c.clock.now_ms())

        def send(i, *temps):
            self.c.queue_samples([G.LiveSample(t + 10 * i + j, 1.0, 5.0, 1.0, 600.0, mcu_temp_c=m, adc_temp_c=a)
                                  for j, (m, a) in enumerate(temps)])
            self.c.step()
            b = self.gs.batches[-1]
            self.assertEqual(len(b["samples"]), len(temps))
            return {k: b[k] for k in ("mcu_temp_c", "adc_temp_c") if k in b}

        self.assertEqual(send(0, (31.44, 29.8)), {})
        self.gs.features = base + ["chip_temps"]
        self.c.step()
        self.assertNotIn("mcu_temp_c", self.gs.batches[-1])              # a heartbeat carries none
        # One pair per batch, of its newest sample; unknown or impossible ones are left out.
        self.assertEqual(send(1, (31.0, 29.0), (31.44, 29.8)), {"mcu_temp_c": 31.4, "adc_temp_c": 29.8})
        self.assertEqual(send(2, (None, -12.0)), {"adc_temp_c": -12.0})
        self.assertEqual(send(3, (float("nan"), 400.0)), {})

    def test_raw_volts_stream_for_channels_without_calibration(self):
        """Nothing calibrated: only raw volts, which a raw_volts station takes
        (it can calibrate from them) and an older one never sees, uncounted."""
        none = dict(kg1000_absent=True, pressure_absent=True, kg50_absent=True)
        self.gs.features = ["kg1000_absent", "pressure_absent", "per_field_validation"]
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t, None, None, None, None, **none, **RAW)])
        self.c.step()
        self.assertEqual(self.gs.batches[-1]["samples"], [])
        self.assertEqual(self.c.totals["not_sent"], 0)
        self.gs.features.append("raw_volts")
        self.c.step()
        self.c.queue_samples([G.LiveSample(t + 1, None, None, None, None, **none, **RAW)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertTrue(b["kg1000_absent"] and b["kg50_absent"] and b["pressure_absent"])
        self.assertEqual(b["samples"], [{"utc_ms": t + 1, "kg1000_v": 0.00123, "kg50_v": -0.000456, "pt_v": 2.5}])

    def test_station_calibration_is_fetched_per_revision(self):
        self.gs.htfp_cal = STATION_CAL
        self.c.step()                                   # features unknown: nothing fetched
        self.assertEqual(self.gs.cal_gets, 0)
        self.gs.features = ["htfp_calibration"]
        self.gs.extra_reply = {G.HTFP_CAL_REVISION_KEY: 7}
        self.c.step()
        self.assertEqual((self.gs.cal_gets, self.cals_received), (1, [STATION_CAL]))
        self.assertEqual(self.c.calibration_revision, 7)
        self.c.step()
        self.c.step()
        self.assertEqual(self.gs.cal_gets, 1)           # same revision: not again
        new = {**STATION_CAL, "revision": 8}
        self.gs.htfp_cal = new
        self.gs.extra_reply = {G.HTFP_CAL_REVISION_KEY: 8}
        self.c.step()
        self.assertEqual((self.gs.cal_gets, self.cals_received[-1]), (2, new))

    def test_a_failed_fetch_keeps_the_calibration_and_retries_later(self):
        host = [1_000_000.0]
        self.c._host_ms = lambda: host[0]
        self.gs.net_offset_ms = 5_000.0 + time.time() * 1000 - host[0]
        self.gs.features = ["htfp_calibration"]
        self.gs.htfp_cal = STATION_CAL
        self.gs.cal_status = 500
        self.gs.extra_reply = {G.HTFP_CAL_REVISION_KEY: 7}
        self.c.step()
        self.c.step()
        self.assertEqual((self.gs.cal_gets, self.cals_received), (1, []))   # no retry storm
        host[0] += G.HTFP_CAL_RETRY_MS
        self.gs.cal_status = 200
        self.c.step()
        self.assertEqual((self.gs.cal_gets, self.cals_received), (2, [STATION_CAL]))
        # The feature gone (an older station, a lost link): the calibration stays.
        self.gs.features = []
        self.c.step()
        self.assertEqual(self.cals_received, [STATION_CAL])

    def test_batches_say_which_station_revision_their_values_follow(self):
        self.gs.features = ["kg1000_absent", "pressure_absent", "per_field_validation", "htfp_calibration"]
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.0, 600.0),
                              G.LiveSample(t + 1, 1.0, 5.0, 1.0, 600.0, cal_revision=7),
                              G.LiveSample(t + 2, 1.0, 5.0, 1.0, 600.0, cal_revision=7)])
        for _ in range(3):
            self.c.step()
        bodies = [b for b in self.gs.batches if b["samples"]]
        self.assertEqual([(b.get("calibration_revision"), len(b["samples"])) for b in bodies], [(None, 1), (7, 2)])

    # ---- outages: buffer, backfill, the station's lateness limit --------
    def outage(self, seconds, max_late_ms=None, rate=290):
        """Stream, lose the station for `seconds` while samples keep coming,
        then reconnect: returns (queued utc list, accepted utc list)."""
        host = [time.time() * 1000.0]
        self.c._host_ms = lambda: host[0]
        self.c.clock.host_ms = lambda: host[0]
        self.gs.net_offset_ms = 5_000.0 + time.time() * 1000 - host[0]
        self.gs.limits = {"batches_per_s": 20, "samples_per_s": 2500,
                          **({"max_late_ms": max_late_ms} if max_late_ms else {})}
        self.c.step()
        real = self.c._http.request
        queued, t = [], int(self.c.clock.now_ms())

        def tick(dt_ms, up):
            nonlocal t
            n = int(rate * dt_ms / 1000.0)
            batch = [G.LiveSample(t + i * 1000 // rate, 1.0, 5.0, 1.0, 600.0) for i in range(n)]
            t += n * 1000 // rate
            queued.extend(x.utc_ms for x in batch)
            self.c.queue_samples(batch)
            host[0] += dt_ms
            self.c._http.request = real if up else fail
            self.c._next_live_ms = 0.0
            self.c.step()

        def fail(*a, **k):
            raise TimeoutError("timed out")
        for _ in range(10):
            tick(150, True)
        for _ in range(int(seconds * 1000 / 150)):
            tick(150, False)
        for _ in range(400):
            tick(150, True)
        self.c._http.request = real
        got = [smp["utc_ms"] for b in self.gs.batches for smp in b["samples"]]
        return queued, got

    def test_a_two_minute_outage_is_backfilled_in_time_order(self):
        queued, got = self.outage(120, max_late_ms=300_000)
        self.assertEqual(self.c.max_late_ms, 300_000)
        self.assertEqual(got, sorted(got))
        self.assertEqual(set(got), set(queued))           # nothing lost
        self.assertEqual(self.c.totals["too_late"] + self.c.totals["dropped"], 0)

    def test_without_a_station_limit_only_what_it_takes_is_kept(self):
        queued, got = self.outage(60)
        self.assertEqual(self.c.max_late_ms, G.DEFAULT_MAX_LATE_MS)
        self.assertGreater(self.c.totals["too_late"], 0)  # older than 30 s: dropped and counted
        self.assertEqual(self.c.totals["refused"], 0)     # never sent to be refused
        lost = set(queued) - set(got)
        self.assertTrue(lost and max(lost) < max(got))
        # The newest ~29 s of the outage arrived late, in order.
        self.assertGreater(len(set(got) & set(queued[-int(290 * 40):])), 290 * 25)

    def test_raw_batches_match_the_station_fixture(self):
        """GS dev f2f67bf fixtures: the raw-volts request, its reply, the calibration."""
        fx = json.loads((FIX / "htfp-live-request-raw.json").read_text())
        reply = json.loads((FIX / "htfp-live-reply-raw.json").read_text())
        self.gs.features = reply["features"]
        self.gs.extra_reply = {G.HTFP_CAL_REVISION_KEY: reply[G.HTFP_CAL_REVISION_KEY]}
        self.gs.htfp_cal = json.loads((FIX / "htfp-calibration.json").read_text())
        self.c.pressure_role = "off"
        self.c.step()
        for f in ("raw_volts", "htfp_calibration"):
            self.assertIn(f, self.c.features)
        self.assertEqual(self.cals_received, [self.gs.htfp_cal])
        t = int(self.c.clock.now_ms())
        none = dict(kg1000_absent=True, pressure_absent=True, kg50_absent=True)
        self.c.queue_samples([G.LiveSample(t + i, None, None, None, None, **none, kg1000_v=s["kg1000_v"],
                                           kg50_v=s["kg50_v"], pt_v=s["pt_v"], cal_revision=1)
                              for i, s in enumerate(fx["samples"])])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertLessEqual(set(b) - {"samples"}, set(fx) | {"tank_pressure_disabled"})
        self.assertEqual(b["calibration_revision"], fx["calibration_revision"])
        for sent, want in zip(b["samples"], fx["samples"]):
            self.assertLessEqual(set(sent), set(want))
            for k in ("kg1000_v", "kg50_v", "pt_v"):
                self.assertAlmostEqual(sent[k], want[k], places=12)

    def test_the_station_calibration_fixture_evaluates(self):
        import calibration as C
        cal = C.Calibration(None, json.loads((FIX / "htfp-calibration.json").read_text()))
        self.assertEqual(cal.sources, {"ch1": "station", "ch0": "local", "iadc": "local"})
        self.assertEqual(cal.station_revision, 1)
        z = 0.0004925000248476863
        self.assertAlmostEqual(cal.ch1(z), 0.0, places=9)                    # its zero reads 0
        self.assertAlmostEqual(cal.ch1(0.01054260041564703), 24875.5 * (0.01054260041564703 - z), places=6)

    def test_a_simulated_stream_says_so_where_the_station_takes_it(self):
        self.c.simulated = True
        t = None
        for feats, flagged in ((["kg1000_absent"], False), (["kg1000_absent", G.SIMULATED_FEATURE], True)):
            self.gs.features = feats
            self.c.step()
            t = int(self.c.clock.now_ms()) if t is None else t + 10
            self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.0, 600.0)])
            self.c.step()
            b = self.gs.batches[-1]
            self.assertEqual(b.get("simulated"), True if flagged else None)
        self.c.simulated = False
        self.c.step()
        self.assertNotIn("simulated", self.gs.batches[-1])

    def test_the_http_timeout_outlasts_the_stations_slow_replies(self):
        self.assertGreaterEqual(self.c._http._timeout, 5.0)

    def test_features_are_relearned_after_a_connection_error(self):
        self.gs.features = ["kg1000_absent"]
        self.c.step()
        self.assertNotIn("kg1000_absent", self.gs.batches[-1])   # unknown until the first reply
        self.assertEqual(self.c.features, frozenset({"kg1000_absent"}))
        self.c.step()
        self.assertIn("kg1000_absent", self.gs.batches[-1])
        self.assertNotIn("pressure_absent", self.gs.batches[-1])      # not advertised: not sent
        real = self.c._http.request

        def fail(*a, **k):
            raise ConnectionRefusedError()
        self.c._http.request = fail
        self.c.step()
        self.assertIsNone(self.c.features)
        self.c._http.request = real
        self.gs.features = None                     # the station was replaced by an older one
        self.c.step()
        self.assertEqual(self.c.features, frozenset())
        self.assertNotIn("kg1000_absent", self.gs.batches[-1])

    def test_pacing_stays_under_the_station_limits(self):
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t + i, 1.0, 5.0, 1.0, 600.0) for i in range(3000)])
        self.c.step()
        first = len(self.gs.batches[-1]["samples"])
        self.assertLessEqual(first, G.SAMPLES_PER_S * G.BURST_S)            # 400, not MAX_BATCH
        self.assertGreater(first, 0)
        # Over any second: at most SAMPLES_PER_S * (1 + BURST_S) = 2400 < 2500.
        n0 = len(self.gs.batches)
        start = time.monotonic()
        while time.monotonic() - start < 1.0:
            self.c.step()
            time.sleep(0.02)
        elapsed = time.monotonic() - start
        total = sum(len(b["samples"]) for b in self.gs.batches[n0:])
        self.assertLessEqual(total, G.SAMPLES_PER_S * (elapsed + G.BURST_S))
        self.assertGreater(total, 1200)
        self.assertLessEqual(G.BATCHES_PER_S, 10)

    def test_advertised_limits_replace_the_defaults(self):
        self.gs.limits = {"batches_per_s": 5, "samples_per_s": 500}
        self.c.step()
        self.assertEqual((self.c.batches_per_s, self.c.samples_per_s), (4.0, 400.0))
        self.gs.limits = {"batches_per_s": 100, "samples_per_s": "x"}
        self.c.step()
        self.assertEqual((self.c.batches_per_s, self.c.samples_per_s), (10.0, G.SAMPLES_PER_S))

    def test_backoff_without_retry_after_doubles_and_keeps_the_buffer(self):
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t + i, 1.0, 5.0, 1.0, 600.0) for i in range(5)])
        self.gs.next_replies += [(503, {"status": "error", "code": "busy"}, {})] * 2
        self.c.step()
        self.assertEqual(self.c._backoff_ms, G.BACKOFF_MIN_MS)
        self.assertGreater(self.c._next_live_ms, self.c._host_ms())
        self.c._next_live_ms = 0
        self.c.step()
        self.assertEqual(self.c._backoff_ms, 2 * G.BACKOFF_MIN_MS)
        self.assertEqual(len(self.c._live), 5)
        self.c._next_live_ms = 0
        self.c.step()
        self.assertEqual(self.c._backoff_ms, 0.0)
        self.assertEqual(len([s for b in self.gs.batches for s in b["samples"]]), 5)

    def test_a_full_buffer_drops_the_oldest_and_counts_it(self):
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t + i, 1.0, 5.0, 1.0, 600.0) for i in range(G.BUFFER_SAMPLES + 7)])
        self.assertEqual(self.c.totals["dropped"], 7)
        self.assertEqual(self.c._live[0].utc_ms, t + 7)

    def test_request_uses_only_contract_fields(self):
        fx = json.loads((FIX / "htfp-live-request.json").read_text())
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.0, 600.0)])
        self.c.step()
        b = self.gs.batches[-1]
        self.assertLessEqual(set(b) - {"samples"} - ABSENT_FLAGS, set(fx))   # ox_tank: no pressure_role
        self.assertLessEqual(set(b["samples"][0]), set(fx["samples"][0]) | {"tank_psi", "kg50"})

    def test_chamber_and_off_batches_match_the_gs_fixtures(self):
        self.c.step()
        base = int(self.c.clock.now_ms())
        for i, role in enumerate(("chamber", "off")):
            fx = json.loads((FIX / f"htfp-live-request-{role}.json").read_text())
            self.c.pressure_role = role
            t = base + 10 * (i + 1)
            self.c.queue_samples([G.LiveSample(t, 0.42, 7.95, 0.42, 14.2)])
            self.c.step()
            b = self.gs.batches[-1]
            self.assertEqual(set(b) - ABSENT_FLAGS, set(fx) - ABSENT_FLAGS, role)
            for k in ("pressure_role", "tank_pressure_disabled", "kg50_absent", "schema", "source"):
                self.assertEqual(b.get(k), fx.get(k), (role, k))
            self.assertEqual(set(b["samples"][0]), set(fx["samples"][0]), role)

    def test_upload_posts_the_raw_file(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "HTFP_LAUNCH_0001.CSV"
            p.write_bytes((FIX / "HTFP_LAUNCH_0001.CSV").read_bytes())
            self.c.queue_upload(p)
            self.c.step()
        self.assertEqual(self.gs.uploads[0][0], "HTFP_LAUNCH_0001.CSV")
        self.assertEqual(self.gs.uploads[0][1], (FIX / "HTFP_LAUNCH_0001.CSV").read_bytes())
        self.assertEqual((self.uploads[-1]["http"], self.uploads[-1]["status"]), (202, "pending"))

    def test_stream_conflict_keeps_the_buffer_and_waits_retry_after(self):
        shift = [0.0]
        self.c._http.close()
        self.c = G.GsClient(f"http://127.0.0.1:{self.gs.server_address[1]}", upload_token="gsu1.test",
                            view_token=None, on_clock=lambda c, s: None, stream_id="htfp-test",
                            host_ms=lambda: time.time() * 1000.0 + shift[0])
        self.c.step()
        t = int(self.c.clock.now_ms())
        self.c.queue_samples([G.LiveSample(t + i, 1.0, 5.0, 1.0, 600.0) for i in range(3)])
        fx = json.loads((FIX / "htfp-live-reply-stream-conflict.json").read_text())
        self.gs.next_replies.append((409, fx, {}))
        self.c.step()
        self.assertEqual(self.c.status, {"ok": False,
                                         "label": "another HTFP is streaming to this station; retrying"})
        self.assertEqual(len(self.c._live), 3)                  # kept
        posts = self.gs.posts
        self.c.step()                                            # within retry_after_ms 2000: nothing sent
        self.assertEqual(self.gs.posts, posts)
        shift[0] += 2100
        self.c.step()
        self.assertEqual([s["utc_ms"] for s in self.gs.batches[-1]["samples"]], [t, t + 1, t + 2])
        self.assertEqual(self.c.status["label"], "streaming")

    def test_busy_honours_the_retry_after_header(self):
        shift = [0.0]
        self.c._http.close()
        self.c = G.GsClient(f"http://127.0.0.1:{self.gs.server_address[1]}", upload_token="gsu1.test",
                            view_token=None, on_clock=lambda c, s: None, stream_id="htfp-test",
                            host_ms=lambda: time.time() * 1000.0 + shift[0])
        self.gs.next_replies.append((429, {"status": "error", "code": "rate_limited"}, {"Retry-After": "1"}))
        self.c.step()
        self.assertEqual(self.c.status["label"], "GS rate limit; resending")
        posts = self.gs.posts
        shift[0] += 900
        self.c.step()
        self.assertEqual(self.gs.posts, posts)
        shift[0] += 200
        self.c.step()
        self.assertEqual(self.gs.posts, posts + 1)

    def test_gs_reply_fixtures_decode(self):
        """Every reply fixture of the GS contract, through the client."""
        self.c.step()
        t = int(self.c.clock.now_ms())
        chamber = json.loads((FIX / "htfp-live-reply-chamber.json").read_text())
        self.c.pressure_role = "chamber"
        self.c.queue_samples([G.LiveSample(t, 1.0, 5.0, 1.0, 300.0)])
        self.gs.next_replies.append((200, chamber, {}))
        self.c.step()
        self.assertEqual(self.c.status, {"ok": True, "label": "streaming"})
        self.assertEqual(self.c.tank_pressure_source["htfp"], "disabled_at_source")
        self.assertEqual(self.c.totals["accepted"], chamber["accepted"])
        for name, code in (("htfp-live-reply-invalid.json", "invalid_json"),
                           ("htfp-live-reply-role-contradiction.json", "pressure_role")):
            fx = json.loads((FIX / name).read_text())
            self.assertEqual(fx["code"], code)
            self.c.queue_samples([G.LiveSample(t + 10, 1.0, 5.0, 1.0, 300.0)])
            self.gs.next_replies.append((400, fx, {}))
            self.c.step()
            self.assertEqual(self.c.status, {"ok": False, "label": f"refused ({code})"}, name)
            self.assertEqual(len(self.c._live), 0, name)          # a 400 is not resent
            t += 100
        conflict = json.loads((FIX / "htfp-live-reply-stream-conflict.json").read_text())
        self.assertEqual((conflict["code"], conflict["retry_after_ms"], conflict["last_accepted_utc_ms"]),
                         ("stream_conflict", 2000, None))
        self.assertEqual(G.retry_after_ms(conflict, {}), 2000.0)
        st = json.loads((FIX / "htfp-live-status.json").read_text())
        for k in ("connected", "stream_id", "pressure_role", "kg50_absent", "tank_pressure_disabled",
                  "tank_pressure_source", "chamber_pressure_source", "totals", "refused", "batches"):
            self.assertIn(k, st)
        self.assertEqual(st["source"], "HTFP")

    def test_bad_token_is_reported_not_logged(self):
        c = G.GsClient(f"http://127.0.0.1:{self.gs.server_address[1]}", upload_token="wrong",
                       view_token=None, on_clock=lambda *a: None)
        c.step()
        self.assertEqual(c.status, {"ok": False, "label": "sign-in needed"})
        self.assertNotIn("wrong", json.dumps(c.status))


class SdExport(unittest.TestCase):
    """The UI launch CSV -> the GS external-board SD format."""

    def make_launch_csv(self, d: Path, network=True, tank=True):
        rows = R.RowBuilder()
        lines = [R.CSV_HEADER_LINE]

        class S:
            pass
        for i in range(6):
            s = S()
            s.utc_us = 1_800_000_000_000_000 + i * 1000
            s.synced, s.board_us, s.block_seq = True, 50_000_000 + i * 1000, 3
            s.channel = i % 2
            s.volts = 0.01 if s.channel else -0.001
            s.iadc = 2048 if tank else None
            kg1000, kg50 = (223.0, -0.5)
            load = kg1000 + 0.5
            lines.append(rows.line(s, load, 600.0 if tank else float("nan"), 2, 3, kg1000, kg50,
                                   "network" if network else "local"))
        p = d / "HTF_LAUNCH_20270115_080000_001.csv"
        p.write_text("".join(lines))
        return p

    def test_format_matches_the_contract(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            out = X.export(self.make_launch_csv(d), firmware="htfp-2.0")
            self.assertEqual(out.name, "HTFP_LAUNCH_0001.CSV")
            text = out.read_text().splitlines()
            example = (FIX / "HTFP_LAUNCH_0001.CSV").read_text().splitlines()
            self.assertEqual(text[0], example[0])                       # the column header, exactly
            fmt = next(l for l in text[:17] if l.startswith("# seds-sd,"))
            self.assertIn("format=external,version=1,board=HTFP", fmt)
            data = list(csv.reader([l for l in text if not l.startswith("#")][1:]))
            self.assertTrue(all(len(r) == 13 for r in data))
            sensors = [r[2] for r in data]
            self.assertEqual(set(sensors), {"kg1000_v", "kg50_v", "tank_pressure_v", "load_kg"})
            self.assertTrue(all(r[7] == "network" for r in data))
            self.assertEqual([int(r[12]) for r in data], list(range(len(data))))
            first = next(r for r in data if r[2] == "kg1000_v")
            self.assertEqual(first[0], "1800000000001")
            self.assertEqual(float(first[3]), 223.0)
            # A second export gets the next number.
            self.assertEqual(X.export(self.make_launch_csv(d)).name, "HTFP_LAUNCH_0002.CSV")

    def test_a_channel_without_a_fit_never_stops_the_export(self):
        import calibration as C
        cfg = C.default_calibration()
        C.set_manual_linear(cfg, "ch1", 158000.0, 0.0)
        cfg["extra_channels"]["ch0"] = {**C.empty_channel(), "zero_raw": 1e-4}      # a zero, no points
        cfg["extra_channels"]["iadc"] = C.empty_channel()                           # reset and saved
        with tempfile.TemporaryDirectory() as d:
            for kw in ({"cal_cfg": cfg}, {"cal": C.Calibration(cfg)}):
                line = next(l for l in X.export(self.make_launch_csv(Path(d)), **kw).read_text().splitlines()
                            if l.startswith("# calibration"))
                self.assertIn("kg1000_slope=158000", line)
                self.assertNotIn("kg50_slope", line)

    def test_withheld_pressure_goes_raw_with_the_calibration_used(self):
        import calibration as C
        cfg = C.default_calibration()
        C.set_manual_linear(cfg, "ch1", 158000.0, 0.0)
        C.set_manual_linear(cfg, "iadc", 0.5, 0.0)                                  # the file's PT: never applied
        pt = {"linear": {"m": 210.0, "b": 1.5}, "zero_raw": 0.01, "points": [], "fit": None}
        kg = {"linear": {"m": 150000.0, "b": 0.0}, "zero_raw": None, "points": [], "fit": None}
        station = {"revision": 3, "channels": {"htfp_kg1000": kg, "htfp_kg50": None, "htfp_pt": pt}}
        with tempfile.TemporaryDirectory() as d:
            src = self.make_launch_csv(Path(d))
            rows = src.read_text().splitlines()
            col = rows[0].split(",").index("pressure_psi")
            r = rows[4].split(",")                                                  # one ch1 row, i = 3
            r[col] = ""
            src.write_text("\n".join(rows[:4] + [",".join(r)] + rows[5:]) + "\n")
            text = X.export(src, cal=C.Calibration(cfg), pressure_role="chamber").read_text().splitlines()
            got = [l.split(",") for l in text if ",chamber_pressure_v," in l and not l.startswith("#")]
            self.assertEqual([x[3] == "" for x in got], [False, True, False])
            self.assertEqual((got[1][6], got[1][4]), ("", "2048"))
            self.assertAlmostEqual(float(got[1][5]), 2048 * C.PT_V_PER_COUNT, places=6)
            self.assertIn("# pt-calibration,sensor=chamber_pressure_v,input=connector_volts,source=default,"
                          "fit=linear,m=200,b=0", text)
            self.assertFalse(any("slope_psi_per_code" in l for l in text))
            text = X.export(src, cal=C.Calibration(cfg, station), pressure_role="chamber").read_text()
            self.assertIn("source=station,revision=3,fit=linear,m=210,b=1.5,zero_raw=0.01", text)
            self.assertIn("kg1000_slope=150000", text)                              # the station's, as applied

    def test_each_calibration_of_a_file_is_named_with_its_first_row(self):
        import calibration as C
        pt = lambda m: {"linear": {"m": m, "b": 0.0}, "zero_raw": None, "points": [], "fit": None}  # noqa: E731
        cal = lambda rev, m: C.Calibration(None, {"revision": rev, "channels": {  # noqa: E731
            "htfp_kg1000": pt(1000.0 + rev), "htfp_kg50": None, "htfp_pt": pt(m)}})
        a, b, c = cal(1, 200.0), cal(2, 212.0), cal(3, 220.0)
        with tempfile.TemporaryDirectory() as d:
            src = self.make_launch_csv(Path(d))                  # board_us 50_000_000 .. 50_005_000
            lines = lambda p: [l for l in X.export(src, cal=p, pressure_role="chamber").read_text().splitlines()  # noqa: E731
                               if l.startswith(("# pt-cal", "# calibration"))]
            got = lines([(1_000_000, a), (50_003_000, b), (60_000_000, c)])
            self.assertEqual([l.split(",from_uptime_ticks=")[-1] for l in got],
                             ["50000000", "50003000", "50000000", "50003000"])
            self.assertIn("kg1000_slope=1001,", got[0])
            self.assertIn("m=200,", got[2])
            self.assertIn("revision=2,fit=linear,m=212,", got[3])
            # Only one applies to the rows: as before.
            self.assertEqual(lines([(1_000_000, a), (60_000_000, c)]), lines(a))
            self.assertFalse(any("from_uptime_ticks" in l for l in lines(a)))

    def test_tank_off_and_unsynced(self):
        with tempfile.TemporaryDirectory() as d:
            out = X.export(self.make_launch_csv(Path(d), network=False, tank=False), tank_pressure_disabled=True)
            text = out.read_text()
            self.assertIn("tank_pressure_disabled=1", text.splitlines()[1])
            self.assertNotIn("tank_pressure_v,", text.split("# channel=load_kg")[1])
            self.assertIn(",local,", text)


    def test_chamber_role_writes_chamber_pressure_v(self):
        with tempfile.TemporaryDirectory() as d:
            out = X.export(self.make_launch_csv(Path(d)), pressure_role="chamber")
            lines = out.read_text().splitlines()
            self.assertIn("tank_pressure_disabled=1", lines[1])
            self.assertIn("pressure_role=chamber", lines[1])
            self.assertIn("chamber_pressure_v:v=psig", lines[2])
            self.assertTrue(any(l.startswith("# channel=chamber_pressure_v,") for l in lines))
            body = [l for l in lines if not l.startswith("#")][1:]
            self.assertTrue(any(",chamber_pressure_v," in l for l in body))
            self.assertFalse(any("tank_pressure_v" in l for l in lines))


    def test_chamber_export_has_the_gs_example_header(self):
        ex = (FIX / "chamber" / "HTFP_LAUNCH_0001.CSV").read_text().splitlines()
        with tempfile.TemporaryDirectory() as d:
            mine = X.export(self.make_launch_csv(Path(d)), pressure_role="chamber").read_text().splitlines()
        self.assertEqual(mine[0], ex[0])
        flags = lambda line: {kv for kv in line.split(",")[1:] if not kv.startswith(("firmware=", "tick_hz="))}
        self.assertEqual(flags(mine[1]), flags(ex[1]))
        self.assertEqual(mine[2], ex[2])
        chan = lambda lines: [l.split(",sample_rate_hz")[0] for l in lines if l.startswith("# channel=")]
        self.assertEqual(chan(mine), chan(ex))
        self.assertEqual({l.split(",")[2] for l in mine if not l.startswith("#")} - {"sensor"},
                         {l.split(",")[2] for l in ex if not l.startswith("#")} - {"sensor"})

    def make_no_kg50_csv(self, d: Path):
        rows = R.RowBuilder()
        lines = [R.CSV_HEADER_LINE]

        class S:
            pass
        for i in range(6):
            s = S()
            s.utc_us = 1_800_000_000_000_000 + i * 1000
            s.synced, s.board_us, s.block_seq = True, 50_000_000 + i * 1000, 3
            s.channel = i % 2
            s.volts = 0.01 if s.channel else -0.001
            s.iadc = 2048
            lines.append(rows.line(s, 223.0, 600.0, 2, 3, 223.0, float("nan"), "network"))
        p = d / "HTF_LAUNCH_20270115_080000_002.csv"
        p.write_text("".join(lines))
        return p

    def check_kg50_absent(self, out):
        lines = out.read_text().splitlines()
        fmt = lines[1]
        self.assertTrue(fmt.startswith("# seds-sd,format=external,version=1,board=HTFP"))
        self.assertIn(",kg50_absent=1", fmt)
        records = next(l for l in lines if l.startswith("# seds-sd-records,"))
        self.assertNotIn("kg50_v", records)
        self.assertIn("kg1000_v:v=kg", records)
        self.assertFalse(any(l.startswith("# channel=kg50_v") for l in lines))
        body = [l for l in lines if not l.startswith("#")][1:]
        self.assertFalse(any(",kg50_v," in l for l in body))
        self.assertTrue(any(",kg1000_v," in l for l in body))

    def test_without_kg50_the_file_says_kg50_absent(self):
        with tempfile.TemporaryDirectory() as d:
            self.check_kg50_absent(X.export(self.make_no_kg50_csv(Path(d))))          # decided from the rows
            self.check_kg50_absent(X.export(self.make_launch_csv(Path(d)), kg50_absent=True))  # told
            # With a calibrated KG50 nothing changes.
            lines = X.export(self.make_launch_csv(Path(d))).read_text().splitlines()
            self.assertNotIn("kg50_absent", lines[1])
            self.assertTrue(any(l.startswith("# channel=kg50_v") for l in lines))


class GsWindow(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.TemporaryDirectory()
        self.mono = [1000.0]
        self.utc = [1_764_000_000.0]
        self.events = []
        self.rec = R.LaunchRecorder(Path(self.d.name), clock=lambda: self.mono[0], utc_now=lambda: self.utc[0],
                                    on_event=lambda k, m, e: self.events.append((k, e.get("reason"))))
        self.board_us = 0

    def tearDown(self):
        self.rec.close()
        self.d.cleanup()

    def advance(self, s, state=0):
        for _ in range(int(s * 10)):
            self.mono[0] += 0.1
            self.utc[0] += 0.1
            self.board_us += 100_000
            self.rec.add_lines([(self.board_us, f"row {self.board_us}\n")])
            self.rec.on_state(state)
            self.rec.tick()

    def test_gs_launch_without_a_local_fire_uses_the_daq_window(self):
        self.advance(20)
        t0 = self.utc[0] + 30
        self.rec.gs_clock(t0)
        self.assertEqual(self.rec.phase, R.ARMED)
        self.advance(16)
        self.rec.gs_clock(t0)
        self.assertEqual(self.rec.phase, R.OPEN)
        self.advance(33)
        self.assertEqual(self.rec.phase, R.OPEN)
        self.advance(2)
        self.assertEqual(self.events[-1], ("launch_file_close", "GS launch window ended"))
        self.assertGreater(len(self.rec.path.read_text().splitlines()), 340)

    def test_the_station_lost_in_a_long_countdown_changes_nothing(self):
        self.advance(20)
        self.rec.gs_clock(self.utc[0] + 60)      # the only reply with the T0
        self.utc[0] += 3600                      # and this computer's clock is set
        self.advance(44)
        self.assertEqual(self.rec.phase, R.ARMED)
        self.advance(2)
        self.assertEqual((self.rec.phase, self.events[-1]), (R.OPEN, ("launch_file_open", "GS launch")))
        self.advance(33)
        self.assertEqual(self.rec.phase, R.OPEN)
        self.advance(3)
        self.assertEqual(self.events[-1], ("launch_file_close", "GS launch window ended"))
        self.advance(60)
        self.assertEqual(len(self.events), 2)    # once

    def test_a_countdown_stopped_before_the_window_opens_no_file(self):
        self.rec.gs_clock(self.utc[0] + 60)
        self.advance(10)
        self.rec.gs_clock(None)
        self.advance(100)
        self.assertEqual(self.events, [])

    def test_a_local_fire_inside_the_gs_window_keeps_it_open_until_its_own_end(self):
        self.rec.gs_clock(self.utc[0] + 5)
        self.advance(5)
        self.advance(12, state=1)
        self.advance(10, state=2)
        self.advance(1, state=0)
        self.assertEqual(self.rec.phase, R.DRAINING)
        self.advance(21)
        self.assertEqual(self.events[-1], ("launch_file_close", "window ended"))

    def test_a_gs_clock_reset_keeps_the_window_and_t0_can_move_earlier(self):
        t0 = self.utc[0] + 10
        self.rec.gs_clock(t0)
        self.advance(3)
        self.rec.gs_clock(None)              # abort: clock reset to idle
        self.assertEqual(self.rec.phase, R.OPEN)
        self.rec.gs_clock(t0 - 4)            # t_plus anchored earlier
        self.advance(24)                     # past (t0 - 4) + 20
        self.assertEqual(self.events[-1], ("launch_file_close", "GS launch window ended"))


if __name__ == "__main__":
    unittest.main()
