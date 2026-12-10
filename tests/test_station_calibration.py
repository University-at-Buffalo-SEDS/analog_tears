"""The HTFP worker streams raw volts with every live sample and follows the
ground station's HTFP calibration (htfp-live-ingest.md; gs_link.py), with
the simulated board."""
import json
import logging
import math
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
UI = Path(__file__).resolve().parents[1] / "ui" / "UI"
sys.path.insert(0, str(UI))

try:
    import main as M  # noqa: E402
except ImportError:  # no PyQt6
    M = None
import calibration as C  # noqa: E402
import gs_link as G  # noqa: E402

URL = "http://station.test:3000"
STATION = {"revision": 12, "channels": {
    "htfp_kg1000": {"linear": {"m": 1000.0, "b": 0.0}, "zero_raw": None, "points": [], "fit": None},
    "htfp_kg50": None,
    "htfp_pt": {"linear": {"m": 100.0, "b": 0.0}, "zero_raw": None, "points": [], "fit": None}}}


class StubGs:
    """The parts of gs_link.GsClient the worker uses; samples are kept."""

    def __init__(self):
        self.clock = G.NetworkClock()
        now = time.time() * 1000.0
        for _ in range(3):
            self.clock.add(now, now, now)            # network time = host time
        self.samples, self.status, self.tank_pressure_source = [], {"ok": True, "label": "stub"}, None
        self.tls, self._upload_token = G.TlsOptions(), "gsu1.stub"
        self.kg50_absent = self.kg1000_absent = self.pressure_absent = self.time_ok = False
        self.pressure_role = "ox_tank"
        self.max_late_ms = G.DEFAULT_MAX_LATE_MS

    def queue_samples(self, samples):
        self.samples.extend(samples)

    def start(self):
        pass

    def stop(self):
        pass


@unittest.skipIf(M is None, "PyQt6 not installed")
class WorkerFollowsTheStation(unittest.TestCase):
    def setUp(self):
        from PyQt6 import QtWidgets
        self.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.data = Path(d.name) / "Data"
        self.cal = Path(__file__).resolve().parent / "fixtures" / "loadcell_calibration.json"
        M.save_setting = lambda *a, **k: None

    def make_worker(self):
        w = M.RadioWorker(com_port="SIM", calibration_path=self.cal, data_dir=self.data, sim_rate_hz=600)
        w._gs, w._gs_cfg = StubGs(), G.GsConfig(URL, upload_token="gsu1.stub")
        return w

    def run_for(self, w, seconds, until=lambda: False):
        end = time.time() + seconds
        while time.time() < end and not until():
            self.app.processEvents()
            time.sleep(0.01)

    def test_raw_volts_ride_along_and_the_station_calibration_applies(self):
        w = self.make_worker()
        w.start()
        self.addCleanup(lambda: (w.stop(), w.wait(5000)))
        gs = w._gs
        self.run_for(w, 15, lambda: len(gs.samples) > 200)
        self.assertGreater(len(gs.samples), 200, "no live samples reached the station")
        local = [s for s in gs.samples if s.kg1000_v is not None]
        self.assertTrue(local)
        s = local[-1]
        self.assertIsNone(s.cal_revision)
        self.assertAlmostEqual(s.adc_temp_c, 27.0)                          # the board's STATUS
        self.assertAlmostEqual(s.mcu_temp_c, 31.5, delta=0.3)
        self.assertTrue(math.isfinite(s.kg1000_v) and math.isfinite(s.pt_v))
        self.assertAlmostEqual(s.kg1000, w._cal.ch1(s.kg1000_v), places=6)   # the local file
        # Every time-check change is in the always-on GS link log, with its lateness.
        for h in logging.getLogger("htfp.gs").handlers:
            h.flush()
        text = (self.data / M.GS_LOG_NAME).read_text()
        self.assertRegex(text, r"time check settling -> good: block late -?\d+ ms")

        # The station's calibration arrives (from another station: ignored first).
        w._inbox.put(("gs_calibration", STATION, "http://other:3000"))
        self.run_for(w, 0.5)
        self.assertIsNone(w._station_cal)
        w._inbox.put(("gs_calibration", STATION, URL))
        n = len(gs.samples)
        self.run_for(w, 10, lambda: any(x.cal_revision == 12 for x in gs.samples[n:]))
        st = [x for x in gs.samples[n:] if x.cal_revision == 12]
        self.assertTrue(st, "samples never followed the station calibration")
        x = st[-1]
        self.assertAlmostEqual(x.kg1000, 1000.0 * x.kg1000_v, places=6)
        self.assertAlmostEqual(x.pressure_psi, 100.0 * x.pt_v, places=3)
        self.assertEqual(w._cal.sources, {"ch1": "station", "ch0": "local", "iadc": "station"})
        cached = json.loads((self.data / "station_calibration.json").read_text())
        self.assertEqual((cached["url"], cached["calibration"]), (URL, STATION))

    def test_the_cached_calibration_applies_at_start_for_the_same_station_only(self):
        self.data.mkdir(parents=True)
        (self.data / "station_calibration.json").write_text(json.dumps({"url": URL, "calibration": STATION}))
        w = M.RadioWorker(com_port="SIM", calibration_path=self.cal, data_dir=self.data, sim_rate_hz=600)
        self.assertIsNone(w._station_cal)                 # no station configured: not used
        w._load_station_cal(URL)
        self.assertEqual(w._load_station_cal(URL), STATION)
        self.assertIsNone(w._load_station_cal("http://other:3000"))
        w._gs_cfg = G.GsConfig(URL, upload_token="gsu1.stub")
        w._on_station_calibration(w._load_station_cal(URL), persist=False)
        self.assertEqual(w._cal.station_revision, 12)
        self.assertIsInstance(w._cal.iadc, C.StationChannelPtEval)


    def test_the_launch_file_knows_when_the_calibration_changed(self):
        w = M.RadioWorker(com_port="SIM", calibration_path=self.cal, data_dir=self.data, sim_rate_hz=600)
        w._reload_calibration()
        a, b = w._cal, C.Calibration(w._cal.cfg, STATION)
        w._note_calibration(a, 1_000_000, 1_020_000)
        w._note_calibration(C.Calibration(a.cfg), 2_000_000, 2_020_000)        # reloaded, the same
        w._note_calibration(b, 3_000_000, 3_020_000)
        self.assertEqual([t for t, _ in w._cal_periods], [1_000_000, 3_000_000])
        w._note_calibration(a, 900_000_000, 900_020_000)                       # long after: only what a file can need
        self.assertEqual([t for t, _ in w._cal_periods], [3_000_000, 900_000_000])
        w._note_calibration(a, 5_000, 25_000)                                  # the board restarted
        self.assertEqual([t for t, _ in w._cal_periods], [5_000])

    def test_a_station_re_zero_applies_at_once_and_is_logged(self):
        w = M.RadioWorker(com_port="SIM", calibration_path=self.cal, data_dir=self.data, sim_rate_hz=600)
        w._gs_cfg = G.GsConfig(URL, upload_token="gsu1.stub")
        w._on_station_calibration(STATION)
        before = w._cal.ch1(0.002)
        rezeroed = json.loads(json.dumps(STATION))
        rezeroed["revision"] = 13
        rezeroed["channels"]["htfp_kg1000"]["zero_raw"] = 0.001
        w._on_station_calibration(rezeroed)
        self.assertAlmostEqual(w._cal.ch1(0.002), before - 1000.0 * 0.001, places=9)   # only the zero moved
        self.assertEqual(w._cal.station_revision, 13)
        for h in logging.getLogger("htfp.gs").handlers:
            h.flush()
        text = (self.data / M.GS_LOG_NAME).read_text()
        self.assertIn("station calibration r12 -> r13: 1000 kg re-zeroed (zero_raw None -> 0.001)", text)


@unittest.skipIf(M is None, "PyQt6 not installed")
class CalibrationWindowDefersToTheStation(unittest.TestCase):
    def test_a_station_owned_channel_has_no_local_zero_or_capture(self):
        from PyQt6 import QtWidgets
        import calibration_gui as CG
        # On the class: the window is deleted in a cleanup, after this method returns.
        type(self).app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        path = Path(d.name) / "cal.json"
        path.write_text((Path(__file__).resolve().parent / "fixtures" / "loadcell_calibration.json").read_text())
        win = CG.CalibrationWindow(path)
        self.addCleanup(win.deleteLater)
        win.set_station(STATION)                         # owns ch1 (1000 kg) and the PT, not ch0
        win._select_sensor(C.SENSOR_BY_CHANNEL["iadc"])  # the PT is calibrated only at the station
        self.assertTrue(win.station_owned)
        self.assertIn("revision 12", win.station_lbl.text())
        for b in (win.capture_zero_btn, win.remove_zero_btn, win.new_seq_btn, win.add_point_btn, win.reset_btn):
            self.assertFalse(b.isEnabled(), b.text())
        self.assertTrue(win.pt_zero_btn.isHidden())
        win._select_sensor(C.SENSOR_BY_CHANNEL["ch1"])   # a load cell: shown, and editable here too
        self.assertFalse(win.station_owned)
        self.assertIn("goes to the station too", win.station_lbl.text())
        self.assertTrue(win.capture_zero_btn.isEnabled())
        self.assertEqual(C.get_channel(win.cfg, "ch1")["linear"]["m"], 1000.0)
        win._live["ch1"].extend([0.002] * 5)
        win._refresh_live()
        self.assertEqual(win.m_cal.title.text(), "CALIBRATED (STATION)")
        self.assertIn(f"{1000.0 * 0.002:.3f} kg", win.m_cal.value.text())
        win._select_sensor(C.SENSOR_BY_CHANNEL["ch0"])   # the station has none
        self.assertTrue(win.station_lbl.isHidden())
        self.assertTrue(win.capture_zero_btn.isEnabled())
        win.set_station(None)                            # another station or none: the file again
        self.assertNotEqual(C.get_channel(win.cfg, "ch1")["linear"]["m"], 1000.0)
        self.app.processEvents()


if __name__ == "__main__":
    unittest.main()
