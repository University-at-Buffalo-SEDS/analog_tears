"""One load cell calibration on the HTFP and the station, whichever side it was
made on, without a restart of either."""
import json
import os
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ui" / "UI"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import calibration as C  # noqa: E402
import control as K  # noqa: E402
import gs_link as G  # noqa: E402
import test_gs_link as TG  # noqa: E402

try:
    import main as M
    import calibration_gui as CG
    from PyQt6 import QtWidgets
except ImportError:
    M = None


def cell(m, zero=0.0001234567):
    return {"linear": {"m": m, "b": 0.0}, "zero_raw": zero, "points": [{"expected": 20.4, "raw": 20.4 / m + zero}],
            "fit": {"type": "linear", "a": None, "b": None, "c": None, "d": None, "e": None, "x0": None}}


def station(rev, kg1000=None, kg50=None):
    return {"revision": rev, "channels": {"htfp_kg1000": kg1000, "htfp_kg50": kg50, "htfp_pt": None}}


class Files(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.path = Path(d.name) / "cal.json"

    def save(self, key, ch, st=None):
        cfg = C.load_file(self.path)
        rev = cfg["revision"]
        cfg["extra_channels"][key] = ch
        return C.save_channel(self.path, cfg, key, rev, st)

    def state(self, st):
        return C.sync_state(C.load_file(self.path), st)

    def test_states(self):
        self.save("ch0", cell(2000.0))
        self.assertEqual(self.state(station(3)), {"ch0": C.SEND})
        self.assertEqual(self.state(station(4, kg50=cell(2000.0000001))), {"ch0": C.CONFIRMED})
        self.assertEqual(self.state(station(4, kg50=cell(2100.0))), {"ch0": C.CONFLICT})

    def test_an_edit_of_the_stations_own_calibration_is_sent(self):
        old = station(4, kg1000=cell(150000.0))
        self.save("ch1", cell(151000.0), old)
        self.assertEqual(self.state(old), {"ch1": C.SEND})
        # Saved again before it was sent: still the same start.
        self.save("ch1", cell(152000.0), old)
        self.assertEqual(self.state(old), {"ch1": C.SEND})
        # A re-zero at the station meanwhile: both changed.
        self.assertEqual(self.state(station(5, kg1000=cell(150000.0, 0.0002))), {"ch1": C.CONFLICT})

    def test_what_applies(self):
        st = station(4, kg1000=cell(150000.0))
        self.save("ch1", cell(151000.0), st)
        cal = C.Calibration.load(self.path, st)
        self.assertEqual((cal.sources["ch1"], cal.station_revision), ("local", None))   # never a wrong revision
        cal = C.Calibration.load(self.path, station(5, kg1000=cell(149000.0)))
        self.assertEqual((cal.sources["ch1"], cal.station_revision, cal.sync), ("station", 5, {"ch1": C.CONFLICT}))

    def test_a_newer_save_keeps_its_mark(self):
        first = self.save("ch0", cell(2000.0))[C.SYNC_KEY]["ch0"]["saved_at_ms"]
        time.sleep(0.002)
        self.save("ch0", cell(2001.0))
        self.assertFalse(C.mark_sync(self.path, "ch0", None, first))
        self.assertIn("ch0", C.pending_sync(C.load_file(self.path)))

    def test_re_zero_moves_the_whole_curve(self):
        poly = {"linear": {"m": None, "b": None}, "zero_raw": 1e-4, "points": [{"expected": 5.0, "raw": 2.6e-3}],
                "fit": {"type": "poly2", "a": 40000.0, "b": 1900.0, "c": 0.3, "d": None, "e": None, "x0": 5e-5}}
        no_zero = {**cell(2000.0), "zero_raw": None, "linear": {"m": 2000.0, "b": -0.7}}
        for name, ch in (("linear", cell(2000.0)), ("curved", poly), ("never zeroed", no_zero),
                         ("curved, never zeroed", {**poly, "zero_raw": None})):
            with self.subTest(name):
                was = json.dumps(ch)
                new = C.rezeroed(ch, 7e-4)
                self.assertEqual(json.dumps(ch), was)
                self.assertAlmostEqual(C.evaluate(new, 7e-4), 0.0, places=9)
                d = new["points"][0]["raw"] - ch["points"][0]["raw"]
                for v in (0.0, 1e-3, 5e-3, 2e-2):                # the same volts above zero, the same kg
                    old_zero = 7e-4 - d
                    self.assertAlmostEqual(C.evaluate(new, 7e-4 + v),
                                           C.evaluate(ch, old_zero + v) - C.evaluate(ch, old_zero), places=6)
        # A fit made again after it keeps the slope.
        cfg = C.default_calibration()
        cfg["extra_channels"]["ch0"] = {**cell(2000.0), "points": [{"expected": k, "raw": k / 2000 + 1e-4}
                                                                   for k in (10.0, 20.0, 40.0)], "zero_raw": 1e-4}
        C.refresh_fit(cfg, "ch0", "linear")
        cfg["extra_channels"]["ch0"] = C.rezeroed(cfg["extra_channels"]["ch0"], 9e-4)
        C.refresh_fit(cfg, "ch0", "linear")
        self.assertAlmostEqual(cfg["extra_channels"]["ch0"]["linear"]["m"], 2000.0, places=4)
        self.assertAlmostEqual(C.evaluate(cfg["extra_channels"]["ch0"], 9e-4), 0.0, places=6)

    def test_the_pt_and_older_files_are_never_sent(self):
        self.save("iadc", cell(0.5, 380.0))
        self.assertEqual(self.state(station(1)), {})
        self.path.write_text((Path(__file__).parent / "fixtures" / "loadcell_calibration.json").read_text())
        self.assertEqual(self.state(station(1)), {})


@unittest.skipIf(M is None, "PyQt6 not installed")
class EndToEnd(unittest.TestCase):
    """The real worker and GS client against the fake station (f32 store)."""

    def setUp(self):
        type(self).app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = Path(d.name)
        self.path = self.dir / "cal.json"
        self.path.write_text(json.dumps(C.default_calibration()))
        self.gs = TG.FakeGs()
        self.gs.features = list(G.FEATURES)
        self.gs.htfp_cal = station(7)
        self.gs.extra_reply = {G.HTFP_CAL_REVISION_KEY: 7}
        threading.Thread(target=self.gs.serve_forever, daemon=True).start()
        self.addCleanup(self.gs.server_close)
        self.addCleanup(self.gs.shutdown)
        self.w = M.RadioWorker(com_port="SIM", calibration_path=self.path, data_dir=self.dir / "Data", sim_rate_hz=600)
        self.w.sync_calibration = True
        self.info = []
        self.w.calibration_channels.connect(self.info.append)
        self.w.start()
        self.addCleanup(lambda: (self.w.stop(), self.w._gs and self.w._gs.stop(), self.w.wait(5000)))

    def connect(self):
        url = f"http://127.0.0.1:{self.gs.server_address[1]}"
        self.w._inbox.put(("gs_config", G.GsConfig(url, upload_token="gsu1.test")))

    def until(self, cond, seconds=8.0):
        end = time.time() + seconds
        while time.time() < end:
            self.app.processEvents()
            if cond():
                return
            time.sleep(0.01)
        self.fail("timed out")

    def window(self):
        win = CG.CalibrationWindow(self.path)
        self.addCleanup(win.close)
        win.saved.connect(self.w.reload_calibration)
        self.w.calibration_channels.connect(lambda v: win.set_station(v["station"]))
        win._select_sensor(C.SENSOR_BY_CHANNEL["ch0"])
        return win

    def edit(self, win, m):
        win.cfg["extra_channels"]["ch0"] = cell(m)
        win._mark_dirty()
        win._save()

    def posts(self):
        return getattr(self.gs, "cal_posts", [])

    def test_calibrated_here_first_then_connected_then_both_ways(self):
        win = self.window()
        self.edit(win, 2000.0)                                   # no station yet
        self.until(lambda: self.w._cal.ch0.valid)
        self.assertEqual(self.posts(), [])
        self.connect()
        self.until(lambda: self.w._cal.station_revision == 8)
        self.assertEqual([(list(p["channels"]), p["base_revision"]) for p in self.posts()], [(["htfp_kg50"], 7)])
        self.assertAlmostEqual(self.gs.htfp_cal["channels"]["htfp_kg50"]["linear"]["m"], 2000.0)
        self.until(lambda: C.pending_sync(C.load_file(self.path)) == {})
        # Changed at the station: here at once, window included.
        self.gs.htfp_cal = station(9, kg50=cell(2050.0))
        self.gs.extra_reply[G.HTFP_CAL_REVISION_KEY] = 9
        self.until(lambda: self.w._cal.station_revision == 9)
        self.until(lambda: C.get_channel(win.cfg, "ch0")["linear"]["m"] == 2050.0)
        # And back again, while connected.
        self.edit(win, 2075.0)
        self.until(lambda: self.w._cal.station_revision == 10)
        self.assertAlmostEqual(self.gs.htfp_cal["channels"]["htfp_kg50"]["linear"]["m"], 2075.0)
        time.sleep(0.5)
        self.assertEqual(len(self.posts()), 2)                   # no echo

    def conflict(self):
        self.gs.htfp_cal = station(7, kg50=cell(1900.0))
        self.edit(self.window(), 2000.0)
        self.connect()
        self.until(lambda: self.info and self.info[-1]["sync"] == {"ch0": C.CONFLICT})
        time.sleep(0.5)
        self.assertEqual(self.posts(), [])
        self.assertEqual(self.w._cal.sources["ch0"], "station")

    def test_changed_on_both_sides_asks_and_takes_the_htfps(self):
        self.conflict()
        self.w.resolve_calibration("ch0", "htfp")
        self.until(lambda: self.w._cal.station_revision == 8)
        self.assertAlmostEqual(self.gs.htfp_cal["channels"]["htfp_kg50"]["linear"]["m"], 2000.0)

    def test_changed_on_both_sides_asks_and_takes_the_stations(self):
        self.conflict()
        self.w.resolve_calibration("ch0", "station")
        self.until(lambda: self.info[-1]["sync"] == {})
        time.sleep(0.3)
        self.assertEqual(self.posts(), [])
        self.assertAlmostEqual(self.w._cal.ch0(0.0101234567), 19.0, places=3)

    def test_a_refusal_is_shown_and_not_repeated(self):
        self.gs.cal_post_reply = (400, {"code": "invalid_calibration", "message": "no"})
        self.edit(self.window(), 2000.0)
        self.connect()
        self.until(lambda: self.info and self.info[-1]["refused"] == "no")
        time.sleep(0.6)
        self.assertEqual(len(self.posts()), 1)
        self.assertEqual(self.w._cal.sources["ch0"], "local")
        self.gs.cal_post_reply = None
        self.edit(self.window(), 2001.0)                         # a new save is sent again
        self.until(lambda: self.w._cal.station_revision == 8)

    def test_saved_at_the_station_in_the_same_moment(self):
        self.gs.features.append(G.HTFP_CAL_STRICT_FEATURE)
        self.gs.change_before_post = station(8, kg50=cell(1800.0))
        self.edit(self.window(), 2000.0)
        self.connect()
        self.until(lambda: self.info and self.info[-1]["sync"] == {"ch0": C.CONFLICT})
        self.assertTrue(self.posts()[0]["require_base_revision"])
        self.assertAlmostEqual(self.gs.htfp_cal["channels"]["htfp_kg50"]["linear"]["m"], 1800.0)

    def test_a_cell_in_use_is_sent_again_only_on_request(self):
        self.gs.cal_post_reply = (409, {"code": "fill_cell_in_use", "message": "The tank may be loaded"})
        self.edit(self.window(), 2000.0)
        self.connect()
        self.until(lambda: self.info and self.info[-1]["refused"] == "The tank may be loaded")
        self.gs.cal_post_reply = None
        time.sleep(0.6)
        self.assertEqual(len(self.posts()), 1)
        self.assertNotIn("require_base_revision", self.posts()[0])     # this station does not list it
        self.w.resolve_calibration("ch0", "htfp")
        self.until(lambda: self.w._cal.station_revision == 8)

    def test_nothing_is_sent_in_the_countdown_or_while_in_use(self):
        self.gs.launch_clock = {"kind": "t_minus", "anchor_timestamp_ms": time.time() * 1000 + 5000, "duration_ms": 60000}
        self.edit(self.window(), 2000.0)
        self.connect()
        self.until(lambda: self.w._gs is not None and self.w._gs.calibration_revision == 7)
        time.sleep(0.8)
        self.assertEqual(self.posts(), [])
        self.gs.extra_reply["control"] = {"selected": True, "in_use": True}
        self.gs.launch_clock = {"kind": "idle", "anchor_timestamp_ms": None, "duration_ms": None}
        time.sleep(0.8)
        self.assertEqual(self.posts(), [])
        self.gs.extra_reply["control"] = {"selected": False, "in_use": False}
        self.until(lambda: self.w._cal.station_revision == 8)

    def rezero(self, win, volts, yes=True, during=None):
        """Press Re-zero with `volts` on the 50 kg cell and answer the question."""
        asked = []

        def confirm(_parent, _title, text):
            asked.append(text)
            if during:
                during()
            return yes
        with mock.patch.object(CG, "_confirm", confirm):
            win.rezero_btn.click()
            self._us = getattr(self, "_us", 0)
            for _ in range(400):
                if not win.capture_busy:
                    break
                n = 50
                t = [self._us + i * 1000 for i in range(n)]
                self._us += n * 1000
                win.on_samples({"board_us": t, "channel": [0] * n, "volts": [volts] * n, "iadc": [0] * n})
        return asked

    def test_re_zero_moves_only_the_zero_on_both_sides_and_can_be_undone(self):
        win = self.window()
        self.assertFalse(win.rezero_btn.isEnabled())             # nothing to re-zero yet
        self.assertIn("Calibrate this cell first", win.rezero_lbl.text())
        self.edit(win, 2000.0)
        self.connect()
        self.until(lambda: self.w._cal.station_revision == 8)
        before = C.get_channel(win.cfg, "ch0")
        asked = self.rezero(win, before["zero_raw"] + 0.0002)    # 0.4 kg of drift
        self.assertIn("+0.400 kg", asked[0])
        self.until(lambda: self.w._cal.station_revision == 9)
        there = self.gs.htfp_cal["channels"]["htfp_kg50"]
        self.assertAlmostEqual(there["zero_raw"], before["zero_raw"] + 0.0002, places=9)
        self.assertAlmostEqual(there["linear"]["m"], before["linear"]["m"])
        self.assertAlmostEqual(there["points"][0]["raw"], before["points"][0]["raw"] + 0.0002, places=8)
        self.assertAlmostEqual(self.w._cal.ch0(before["zero_raw"] + 0.0002), 0.0, places=3)
        self.until(lambda: not win.undo_zero_btn.isHidden())
        win.undo_zero_btn.click()
        self.until(lambda: self.w._cal.station_revision == 10)
        self.assertAlmostEqual(self.gs.htfp_cal["channels"]["htfp_kg50"]["zero_raw"], before["zero_raw"], places=9)
        self.assertTrue(win.undo_zero_btn.isHidden())

    def test_re_zero_changes_nothing_when_declined_unsaved_in_use_or_changed_meanwhile(self):
        win = self.window()
        self.edit(win, 2000.0)
        rev = C.load_file(self.path)["revision"]
        self.assertEqual(len(self.rezero(win, 0.0004, yes=False)), 1)
        self.rezero(win, 0.0004, during=lambda: win.cfg["extra_channels"].update(ch0=cell(2100.0)))
        self.assertIn("changed meanwhile", win.status.text())
        win._load()
        self.assertEqual(C.load_file(self.path)["revision"], rev)
        win.cfg["extra_channels"]["ch0"] = cell(2001.0)
        win._mark_dirty()
        self.assertFalse(win.rezero_btn.isEnabled())
        self.assertIn("Save or discard", win.rezero_lbl.text())
        win._save()
        self.assertTrue(win.rezero_btn.isEnabled())
        win.set_control(K.ControlView(known=True, selected=True, in_use=True))
        self.assertFalse(win.rezero_btn.isEnabled())
        win.set_control(K.ControlView())
        win._select_sensor(C.SENSOR_BY_CHANNEL["iadc"])          # the PT: at the station
        self.assertTrue(win.rezero_btn.isHidden())

    def test_a_refused_re_zero_leaves_the_calibration_as_it_was(self):
        win = self.window()
        self.edit(win, 2000.0)
        cfg = json.loads(self.path.read_text())                  # somebody else saved the file
        cfg["revision"] += 1
        self.path.write_text(json.dumps(cfg))
        zero = C.get_channel(win.cfg, "ch0")["zero_raw"]
        self.rezero(win, zero + 0.0002)
        self.assertIn("changed since it was loaded", win.status.text())
        self.assertEqual((win.dirty_channels, C.get_channel(win.cfg, "ch0")["zero_raw"]), (set(), zero))
        self.assertTrue(win.undo_zero_btn.isHidden())

    def test_a_simulated_board_sends_nothing(self):
        self.w.sync_calibration = False
        self.edit(self.window(), 2000.0)
        self.connect()
        self.until(lambda: self.w._gs is not None and self.w._gs.calibration_revision == 7)
        time.sleep(0.5)
        self.assertEqual(self.posts(), [])


if __name__ == "__main__":
    unittest.main()
