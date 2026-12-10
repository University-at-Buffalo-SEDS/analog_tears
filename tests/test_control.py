"""The HTFP in place of the DAQ (htfp-app-contract.md, section 8)."""
import json
import os
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ui" / "UI"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import calibration  # noqa: E402
import control as K  # noqa: E402
import gs_link as G  # noqa: E402
import test_gs_link as TG  # noqa: E402
import test_station_calibration as TS  # noqa: E402

try:
    import test_gui as TU  # noqa: E402
    from PyQt6 import QtWidgets  # noqa: E402
except ImportError:
    TU = None


def ctl(**kw):
    return {"token": "t1", "selected": True, "in_use": True, "stage": "fill", "ready": True,
            "banner": "Do not close the app.", "conditions": [], "zero": {"state": "none"}, **kw}


class Mono:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class Report(unittest.TestCase):
    def body(self, r, echo=(None, None), newest=None):
        return r.body(offset_ms=-1240.4, round_trip_ms=18.2, echo=echo, newest_received=newest)

    def test_ages_are_worked_out_at_sending_and_keep_growing(self):
        m = Mono()
        r = K.ControlReport(m)
        b = self.body(r)
        self.assertEqual((b["protocol"], b["app_version"], b["firmware"]), (1, K.APP_VERSION, None))
        self.assertIsNone(b["inputs"]["kg50"]["age_ms"])
        r.conversions({"kg1000", "kg50", "pt"})
        r.board_sync(4000)
        r.firmware("2.4")
        m.t += 1.0
        r.conversions({"kg1000"})                # channel 0 and the PT stopped
        m.t += 0.25
        with mock.patch("time.time", return_value=0.0):      # the laptop's clock was set
            b = self.body(r, echo=("abc", m.t - 0.131), newest=m.t - 9.0)
        self.assertEqual({k: v["age_ms"] for k, v in b["inputs"].items()}, {"kg1000": 250, "kg50": 1250, "pt": 1250})
        self.assertEqual(b["clock"], {"state": "not_synced", "offset_ms": -1240, "round_trip_ms": 18,
                                      "board_sync_age_ms": 5250})
        self.assertEqual(b["echo"], {"token": "abc", "age_ms": 131})
        self.assertEqual(b["newest_received_age_ms"], 9000)
        self.assertEqual(b["firmware"], "2.4")


class Station(unittest.TestCase):
    def test_lost_replies_keep_in_use_and_raise_the_alarm(self):
        m = Mono()
        s = K.StationControl(m)
        self.assertFalse(s.view().shown)
        s.reply({"control": ctl()}, 200)
        self.assertEqual(s.view().headline, "Do not close the app.")
        m.t += 3.0
        self.assertTrue(s.view().link_lost)
        self.assertEqual(s.view().headline, "Station cannot see this HTFP")
        s.reply({}, 200)                          # replies again, without control
        m.t += 2.0 - 0.01
        self.assertTrue(s.view().known)
        m.t += 0.1
        s.reply({}, 200)
        v = s.view()
        self.assertEqual((v.known, v.ready, v.in_use, v.headline), (False, False, True, "Station state unknown"))
        s.reply({"control": ctl(in_use=False, selected=False)}, 200)
        self.assertFalse(s.view().shown)

    def test_unknown_stage_is_hold_and_malformed_parts_do_not_raise(self):
        s = K.StationControl(Mono())
        s.reply({"control": ctl(stage="later", conditions=[1, {"label": "KG50", "ok": "yes"}], zero=3,
                                clock_error_ms="x")}, 200)
        self.assertEqual((s.view().stage, s.view().conditions), ("hold", (("KG50", False, None),)))
        s.reply({"control": ctl(stage="fire")}, 200)
        self.assertIn("burn is being recorded", s.view().closing_text)

    def test_refusal_stays_until_accepted(self):
        s = K.StationControl(Mono())
        s.reply({"control": ctl(), "code": "fill_cell_in_use", "message": "In use by the fill"}, 409)
        self.assertEqual(s.view().refusal, "In use by the fill")
        s.reply({"control": ctl()}, 200)
        self.assertIsNone(s.view().refusal)

    def test_clock_condition_relearns_at_once_then_every_10_s(self):
        m = Mono()
        s = K.StationControl(m)
        bad = {"control": ctl(conditions=[{"id": "clock", "label": "Clock", "ok": False, "reason": "Ahead"}])}
        self.assertTrue(s.reply(bad, 200))
        m.t += 9.0
        self.assertFalse(s.reply(bad, 200))
        m.t += 1.0
        self.assertTrue(s.reply(bad, 200))


class Client(unittest.TestCase):
    """Against the fake station of test_gs_link."""
    tearDown = TG.Client.tearDown

    def setUp(self):
        TG.Client.setUp(self)
        self.c.report = K.ControlReport()
        self.gs.features = list(G.FEATURES)
        self.gs.extra_reply = {"control": ctl()}

    def sample(self, dt=0, **kw):
        return G.LiveSample(int(self.c.clock.now_ms()) + dt, 1.0, 5.0, 1.0, None, recv_mono=time.monotonic(), **kw)

    def test_old_station_gets_no_control(self):
        self.gs.features = [f for f in G.FEATURES if f != K.FEATURE]
        self.c.step()
        self.c.queue_samples([self.sample()])
        self.c.step()
        self.assertTrue(self.gs.batches[-1]["samples"])
        self.assertFalse(any("control" in b for b in self.gs.batches))

    def test_heartbeats_and_resends_carry_it_with_the_echo(self):
        self.c.step()
        self.assertNotIn("control", self.gs.batches[0])       # features not known yet
        self.c.step()
        c = self.gs.batches[-1]["control"]
        self.assertEqual((c["echo"]["token"], c["newest_received_age_ms"]), ("t1", None))
        s = self.sample()
        self.c.queue_samples([s])
        self.gs.busy_next = 1
        self.c.step()                                          # 503
        time.sleep(0.3)
        self.c.step()
        b = self.gs.batches[-1]
        self.assertEqual([x["utc_ms"] for x in b["samples"]], [s.utc_ms])
        self.assertGreaterEqual(b["control"]["newest_received_age_ms"], 300)
        seqs = [x["seq"] for x in self.gs.batches]
        self.assertEqual(seqs, sorted(set(seqs)))

    def test_busy_waits_at_most_half_a_second(self):
        self.c.step()
        self.gs.next_replies = [(503, {"code": "busy", "retry_after_ms": 4000}, {})]
        self.c.step()
        self.assertLessEqual(self.c._next_live_ms - self.c._host_ms(), 500)

    def test_hanging_station_gives_up_after_one_second_and_keeps_the_samples(self):
        self.c.step()
        s = self.sample()
        self.c.queue_samples([s])
        hang = threading.Event()
        orig = TG.Handler.do_POST
        with mock.patch.object(TG.Handler, "do_POST", lambda h: (hang.wait(5), orig(h))):
            t = time.monotonic()
            self.c.step()
            took = time.monotonic() - t
        hang.set()
        self.assertTrue(0.8 < took < 1.6, took)
        self.assertEqual([x.utc_ms for x in self.c._live], [s.utc_ms])

    def test_new_revision_same_step_and_quick_retry(self):
        self.gs.htfp_cal = {"revision": 11, "channels": {}}
        self.gs.extra_reply = {"control": ctl(), G.HTFP_CAL_REVISION_KEY: 11}
        self.c.step()
        self.assertEqual(self.c.calibration_revision, 11)
        self.c.queue_samples([self.sample(cal_revision=11)])
        self.gs.htfp_cal = {"revision": 12, "channels": {}}
        self.gs.extra_reply[G.HTFP_CAL_REVISION_KEY] = 12
        self.gs.cal_status = 500
        self.c.step()
        self.assertEqual(self.gs.batches[-1]["calibration_revision"], 11)
        self.assertEqual(self.c.calibration_revision, 11)
        self.gs.cal_status = 200
        time.sleep(0.26)
        self.c.step()
        self.assertEqual(self.c.calibration_revision, 12)

    def test_clock_relearn_replaces_the_offset_and_keeps_queued_times(self):
        for _ in range(3):
            self.c.step()
        s = self.sample()
        self.gs.net_offset_ms = 9000.0
        self.gs.extra_reply = {"control": ctl(clock_error_ms=400, conditions=[
            {"id": "clock", "label": "Clock", "ok": False, "reason": "Ahead"}])}
        self.c.time_ok = False
        self.c.queue_samples([s])
        self.c.step()
        self.assertAlmostEqual(self.c.clock.offset_ms, 9000, delta=60)
        self.assertEqual([x["utc_ms"] for b in self.gs.batches for x in b["samples"]], [s.utc_ms])

    def test_sign_in_refusal_is_shown(self):
        self.c.step()
        self.gs.next_replies = [(401, {}, {})]
        self.c.step()
        self.assertEqual(self.c.control.view().refusal, "sign-in needed")

    def test_uploads_have_their_own_thread_and_wait_while_in_use(self):
        started, release = threading.Event(), threading.Event()

        def slow(http_=None):
            self.assertIsNot(http_, self.c._http)
            started.set()
            release.wait(5)
        self.c._do_uploads = slow
        self.c.start()
        try:
            time.sleep(0.8)
            self.assertFalse(started.is_set())                 # held back while in use
            self.gs.extra_reply = {"control": ctl(in_use=False)}
            self.assertTrue(started.wait(3))
            n = len(self.gs.batches)
            time.sleep(1.0)
            self.assertGreaterEqual(len(self.gs.batches) - n, 4)
        finally:
            release.set()
            self.c.stop()
            self.c.join(5)

    def test_stream_ids_are_random(self):
        a, b = (G.GsClient("http://127.0.0.1:1", upload_token="x", view_token=None,
                           on_clock=lambda *a: None, host_ms=lambda: 1.0) for _ in range(2))
        self.assertNotEqual(a.stream_id, b.stream_id)


@unittest.skipIf(TS.M is None, "PyQt6 not installed")
class Worker(unittest.TestCase):
    setUp = TS.WorkerFollowsTheStation.setUp
    make_worker = TS.WorkerFollowsTheStation.make_worker
    run_for = TS.WorkerFollowsTheStation.run_for

    def test_uncalibrated_kg50_sends_volts_and_says_so(self):
        w = self.make_worker()
        w._station_cal = None
        cfg = calibration.Calibration.load(self.cal).cfg
        cfg = {**cfg, "extra_channels": {k: v for k, v in cfg["extra_channels"].items() if k != "ch0"}}
        p = self.data.parent / "cal.json"
        p.write_text(json.dumps(cfg))
        w._calibration_path = p
        w.start()
        try:
            self.run_for(w, 15, until=lambda: len(w._gs.samples) > 300)
            b = w._report.body(offset_ms=0, round_trip_ms=1, echo=(None, None), newest_received=None)
            self.assertTrue(w._gs.samples)
            self.assertIsNotNone(w._gs.samples[-1].kg50_v)
            self.assertIsNotNone(w._gs.samples[-1].recv_mono)
            self.assertEqual((b["inputs"]["kg50"]["calibrated"], b["inputs"]["kg50"]["fault"]), (False, None))
            self.assertLess(b["inputs"]["kg50"]["age_ms"], 1000)
            self.assertEqual(b["clock"]["state"], "good")
            self.assertRegex(b["firmware"], r"^\d+\.\d+$")
        finally:
            w.stop()
            w.wait(5000)


@unittest.skipIf(TU is None, "PyQt6 not installed")
class Window(unittest.TestCase):
    def setUp(self):
        self.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        import gui
        from calibration_gui import CalibrationWindow
        self.gui, self.Cal = gui, CalibrationWindow
        p = mock.patch.object(gui.control_panel.Power, "update")
        p.start()
        self.addCleanup(p.stop)
        self.view = K.ControlView(known=True, selected=True, in_use=True, stage="fill", banner="In use")
        self.win = gui.MainWindow()
        self.win.worker = mock.Mock(pt_role="chamber", control_view=lambda: self.view)
        self.win.gs_section.setup = mock.Mock()
        self.ask = mock.patch.object(gui.control_panel, "ask_keep_running", return_value=False)
        self.asked = self.ask.start()
        self.addCleanup(self.ask.stop)

    def tearDown(self):
        self.view = K.ControlView()
        self.win._close_ok = True
        self.win.close()

    def test_closing_role_unpairing_and_filter_ask_first(self):
        w = self.win
        w.show()
        self.assertFalse(w.close())
        self.assertTrue(w.isVisible())
        w.pt_role_combo.setCurrentIndex(w.pt_role_combo.findData("off"))
        self.assertEqual(w.pt_role_combo.currentData(), "chamber")
        w.worker.set_pt_role.assert_not_called()
        w._on_apply_fs()
        w.worker.send_config.assert_not_called()
        w.gs_section.forget()
        w.gs_section.setup.store.forget.assert_not_called()
        self.assertIsNone(w.gs_section.open_pair_dialog())
        self.assertEqual(self.asked.call_count, 5)
        self.asked.return_value = True
        self.assertTrue(w.close())

    def test_not_in_use_asks_nothing(self):
        self.view = K.ControlView(known=True, selected=True)
        self.win._on_apply_fs()
        self.win.worker.send_config.assert_called_once()
        self.asked.assert_not_called()

    def test_banner_shows_the_stations_words_and_missing_calibrations(self):
        self.view = K.ControlView(known=True, selected=True, in_use=True, banner="<b>Fill</b>", refusal="No",
                                  conditions=(("KG50 reading", True, None), ("Clock", False, "Ahead")),
                                  clock_failed=True, clock_error_ms=400.0)
        self.win._cal_valid = {"ch1": True, "ch0": False, "iadc": True}
        self.win.refresh_control()
        b = self.win.control_banner
        self.assertFalse(b.isHidden())
        self.assertEqual(b.headline.text(), "<b>Fill</b>")
        self.assertEqual(b.conditions.text(), "✗ Clock: Ahead\n✓ KG50 reading")
        self.assertIn("KG50: no calibration", b.notes.text())
        self.assertIn("No", b.refusal.text())
        b.sync_btn.click()
        self.win.worker.sync_clock_again.assert_called_once()
        self.view = K.ControlView()
        self.win.refresh_control()
        self.assertTrue(b.isHidden())

    def test_calibration_window_is_locked(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            c = self.Cal(Path(d) / "cal.json")
            c.dirty_channels.add(c.key)
            c.set_control(self.view)
            for b in (c.save_btn, c.capture_zero_btn, c.new_seq_btn, c.add_point_btn, c.reload_btn):
                self.assertFalse(b.isEnabled())
            c._save()
            self.assertFalse((Path(d) / "cal.json").exists())
            self.assertFalse(c.banner.isHidden())
            c.set_control(K.ControlView())
            self.assertTrue(c.save_btn.isEnabled())
            c.close()


if __name__ == "__main__":
    unittest.main()
