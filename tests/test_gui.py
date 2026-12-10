"""Offscreen end-to-end checks: sim board -> worker -> main window / calibration
window. Skipped when PyQt6/pyqtgraph are not installed."""
import json
import os
import shutil
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))
sys.path.insert(1, str(ROOT / "tests"))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

try:
    from PyQt6 import QtCore, QtTest, QtWidgets
    import pyqtgraph  # noqa: F401
except ImportError:  # pragma: no cover
    QtWidgets = None


@unittest.skipIf(QtWidgets is None, "PyQt6/pyqtgraph not installed")
class EndToEnd(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import theme
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([sys.argv[0]])
        theme.apply(cls.app)

    def setUp(self):
        from gui import MainWindow
        from main import RadioWorker
        self.dir = tempfile.TemporaryDirectory()
        d = Path(self.dir.name)
        self.cal_path = d / "loadcell_calibration.json"
        # A fixed file, not the operator's working calibration (which may be mid-edit).
        shutil.copy(ROOT / "tests" / "fixtures" / "loadcell_calibration.json", self.cal_path)
        self.data = d / "Data"
        self.worker = RadioWorker(com_port="dummy", calibration_path=self.cal_path, data_dir=self.data)
        self.win = MainWindow(worker=self.worker, port_label="SIM")
        self.win.set_filename(str(self.data / "HTF_Data.csv"))
        self.win.set_calibration_filename(str(self.cal_path))
        self.win.resize(1500, 950)
        self.win.show()
        self.worker.start()

    def test_a_station_launch_starts_saving_once(self):
        import gs_link as G

        class Gs:
            clock = G.NetworkClock()
            control = G.control.StationControl()
            status, tank_pressure_source, tls, calibration_revision = {"ok": True, "label": ""}, None, G.TlsOptions(), None
        now = time.time() * 1000
        for _ in range(5):
            Gs.clock.add(now, now, now)
        w = self.worker
        w.stop()
        w.wait(5000)
        w._gs = Gs()
        old = G.GsClock("t_plus", now - 60_000)              # connected long after a launch
        w._on_gs_clock(old)
        self.pump(0.1)
        self.assertFalse(self.win._saving_active)
        w._on_gs_clock(G.GsClock("idle", None))
        w._on_gs_clock(G.GsClock("t_minus", now + 10_000))
        self.pump(0.1)
        self.assertTrue(self.win._saving_active)
        self.assertEqual(w.launch.phase, "open")
        self.win._saving_active = False                      # stopped by hand in the countdown: stays off
        w._on_gs_clock(G.GsClock("t_minus", now + 10_000))
        self.pump(0.1)
        self.assertFalse(self.win._saving_active)
        w._on_gs_clock(G.GsClock("idle", None))
        w._on_gs_clock(G.GsClock("t_minus", now + 12_000))   # the next launch
        self.pump(0.1)
        self.assertTrue(self.win._saving_active)
        w.launch.close()
        # launch_log, what the DAQ was given: it starts without a launch clock
        # (the Valve Board never confirmed), and nothing else does then.
        idle = G.GsClock("idle", None)
        log = lambda s, t: {"launch_log": G.log_window({"launch_log": {  # noqa: E731
            "session": s, "t0_utc_ms": t, "end_utc_ms": t + 20_000}})}
        self.win._saving_active = False
        w._on_gs_clock(idle, {"launch_log": None})
        self.assertEqual(w.launch.phase, "armed")
        w._on_gs_clock(G.GsClock("t_minus", now + 10_000), {"launch_log": None})
        self.assertEqual(w.launch.phase, "armed")
        w._on_gs_clock(idle, log(7, now - 60_000))            # an old window
        self.assertEqual(w.launch.phase, "armed")
        w._on_gs_clock(idle, log(8, now + 10_000))
        self.pump(0.1)
        self.assertEqual((w.launch.phase, self.win._saving_active), ("open", True))
        self.win._saving_active = False
        w._on_gs_clock(idle, log(8, now + 9_000))             # corrected: the same launch
        self.pump(0.1)
        self.assertFalse(self.win._saving_active)
        w._on_gs_clock(idle, log(9, now + 14_000))            # a new one
        self.pump(0.1)
        self.assertTrue(self.win._saving_active)
        self.assertIsNone(G.log_window({"launch_log": {"t0_utc_ms": "x"}}))
        w.launch.close()
        w._gs = None

    def tearDown(self):
        if self.win._cal_window is not None:
            self.win._cal_window.close()
        self.win.close()
        self.worker.stop()
        self.worker.wait(5000)
        self.pump(0.1)
        self.dir.cleanup()

    def pump(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.app.processEvents()
            if until is not None and until():
                return True
            time.sleep(0.01)
        return until() if until is not None else True

    def test_live_link_commands_recording_and_launch_file(self):
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        self.assertTrue(self.pump(3, lambda: win.metrics["sync"].value.text() == "synced"))
        self.assertTrue(self.pump(3, lambda: win._series["load"].n > 300 and win._series["psi"].n > 600))
        self.assertEqual(win.metrics["fw"].value.text()[:2], "v2")
        self.assertIn(win.state_badge.text(), ("IDLE",))
        self.assertTrue(win.fs_apply_btn.isEnabled())
        load_kg = float(win.load_cur.value.text())
        self.assertLess(abs(load_kg), 3.0)  # sim zero sits at the calibration's tare

        # tanks ON: solicited ACK, read-back pill
        win._do_send_command("T", True)
        self.assertTrue(self.pump(2, lambda: win.cmd_status_lbl.text().startswith("ACK: T ON")))
        self.assertTrue(self.pump(1, lambda: win.output_pills["T"].property("badge") == "on"))

        # session recording
        win._on_start_saving()
        self.pump(1.0)
        # igniter (the password dialog is the GUI's job; drive the worker directly)
        self.worker.send_command("I", True)
        self.assertTrue(self.pump(3, lambda: win.launch_badge.text() == "OPEN"))
        self.assertTrue(self.pump(3, lambda: win.state_badge.text() == "FIRING"))
        self.assertFalse(win.fs_apply_btn.isEnabled())  # CONFIG only while Idle
        win._saving_active = False
        win.stop_saving.emit()
        win._sync_saving_ui()
        self.pump(1.5)
        csv_path = Path(win.filename_edit.text())
        lines = csv_path.read_text().splitlines()
        self.assertEqual(lines[0].split(","), ["utc_iso", "utc_epoch_s", "time_synced", "time_source", "board_us", "block_seq",
                                              "ad_channel", "ch0_v", "ch1_v", "kg1000_kg", "kg50_kg", "load_kg", "pressure_raw",
                                              "pressure_psi", "state", "outputs", "mcu_temp_c", "adc_temp_c"])
        self.assertGreater(len(lines), 500)
        last = dict(zip(lines[0].split(","), lines[-1].split(",")))
        self.assertEqual(last["state"], "1")
        events = [json.loads(x)["event"] for x in Path(str(csv_path) + ".events.log").read_text().splitlines()]
        self.assertIn("launch_file_open", events)
        launch = list((self.data / "LAUNCH").glob("HTF_LAUNCH_*.csv"))
        self.assertEqual(len(launch), 1)
        # abort the sequence: board back to Idle, file drains
        self.worker.send_command("I", False)
        self.assertTrue(self.pump(2, lambda: win.launch_badge.text() == "DRAINING"))

    def test_pt_role_selector_relabels_and_streams_off(self):
        import main
        saved = []
        orig, main.save_setting = main.save_setting, lambda k, v, *a: saved.append((k, v))  # not the operator's file
        try:
            combo = self.win.pt_role_combo
            self.assertEqual(combo.currentData(), "ox_tank")
            combo.setCurrentIndex(combo.findData("chamber"))
            self.assertTrue(self.pump(2, lambda: self.worker.pt_role == "chamber"))
            self.assertIn(">Chamber Pressure<", self.win.p_psi.titleLabel.text)
            combo.setCurrentIndex(combo.findData("off"))
            self.assertTrue(self.pump(2, lambda: self.worker.pt_role == "off"))
            self.assertFalse(self.worker._tank_pt)
            self.assertEqual(saved, [("pt_role", "chamber"), ("pt_role", "off")])
        finally:
            main.save_setting = orig

    def test_ground_station_pairing_dialog_and_certificate_choice(self):
        import gs_pairing as GP
        from test_gs_pairing import TOKEN, Station, ok_reply
        st = Station().start()
        try:
            st.claim_reply = ok_reply(fp=None, expires_in_days=3)
            store = GP.PairingStore(Path(self.dir.name) / "pairing.json")
            sec = self.win.gs_section
            self.worker.gs_setup = sec.setup = GP.GsSetup(store=store)
            sec.refresh()
            self.assertEqual(sec.pair_btn.text(), "Pair with station…")
            self.assertFalse(sec.forget_btn.isVisible())
            dlg = sec.open_pair_dialog()
            dlg.url_edit.setText(st.url)
            dlg.code_edit.setText("abcd ef12")
            dlg.name_edit.setText("Stand HTFP")
            dlg.pair_btn.click()
            self.assertTrue(self.pump(5, lambda: dlg.result() == QtWidgets.QDialog.DialogCode.Accepted))
            self.assertEqual(st.claims[-1]["code"], "ABCD-EF12")
            self.assertEqual(store.load().token, TOKEN)
            self.assertIn("Main GS", sec.station_lbl.text())
            self.assertIn("re-pair soon", sec.expiry_lbl.text())           # 3 days left: warned
            self.assertEqual(sec.expiry_lbl.property("notice"), "warn")
            self.assertEqual(sec.pair_btn.text(), "Re-pair…")
            self.assertNotIn(TOKEN, sec.station_lbl.text() + sec.cert_lbl.text() + sec.expiry_lbl.text())
            # The worker reconnects with the pairing and streams to the station.
            self.assertTrue(self.pump(5, lambda: self.worker.gs_config is not None and len(st.batches) > 0))
            self.assertEqual(self.worker.gs_config.upload_token, TOKEN)
            self.assertTrue(self.pump(3, lambda: "agrees with the station" in sec.status_lbl.text()
                                      or "streaming" in sec.status_lbl.text()))
            # Ignore certificate: confirmed, stored, warned.
            self.win._confirm = lambda *a: True
            sec._confirm = self.win._confirm
            sec.insecure_box.setChecked(True)
            self.assertTrue(store.tls_insecure)
            self.assertFalse(sec.insecure_warn.isHidden())
            sec.insecure_box.setChecked(False)
            self.assertTrue(sec.insecure_warn.isHidden())
            # A wrong code keeps the dialog open with the reason.
            st.claim_reply = (403, {"code": "pairing_code_invalid"}, {})
            dlg = sec.open_pair_dialog()
            dlg.code_edit.setText("ZZZZ-ZZZZ")
            dlg.pair_btn.click()
            self.assertTrue(self.pump(5, lambda: "did not accept" in dlg.msg.text()))
            dlg.reject()
            sec.forget()
            self.assertIsNone(store.load())
            self.assertTrue(self.pump(3, lambda: self.worker.gs_config is None))
            self.assertEqual(sec.badge.text(), "OFF")
        finally:
            st.stop()

    def test_calibration_window_capture_and_save(self):
        import calibration as C
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        win.open_calibration_window()
        cw = win._cal_window
        self.assertIsNotNone(cw)
        self.assertEqual(C.fit_mode_of(C.get_channel(cw.cfg, "ch1")), "linear_zero")
        cw.samples_spin.setValue(60)
        result = {}
        self.assertTrue(cw.start_capture(lambda n, t: None, lambda s, e: result.update(s=s, e=e)))
        self.assertTrue(self.pump(3, lambda: "s" in result))
        self.assertIsNone(result["e"])
        self.assertEqual(result["s"].total, 60)
        cw.apply_sequence(C.SEQUENCE_POINT, 150.0, result["s"].mean + 150 / 154745.0, False)
        self.assertIn("ch1", cw.dirty_channels)
        self.assertTrue(C.draft_path(self.cal_path).exists())
        cw._save()
        saved = json.loads(self.cal_path.read_text())
        self.assertEqual(saved["revision"], 1)
        self.assertEqual(len(saved["extra_channels"]["ch1"]["points"]), 7)
        self.assertFalse(C.draft_path(self.cal_path).exists())
        self.assertEqual(len(list((self.cal_path.parent / "calibration_backups").glob("*.json"))), 1)
        # tank pressure: switching sensors keeps the capture on that channel
        cw._select_sensor(C.SENSOR_BY_CHANNEL["iadc"])
        result.clear()
        cw.samples_spin.setValue(30)
        cw.start_capture(lambda n, t: None, lambda s, e: result.update(s=s, e=e))
        self.assertTrue(self.pump(3, lambda: "s" in result))
        self.assertAlmostEqual(result["s"].mean, 1600, delta=10)

    def test_capture_aborts_when_samples_stop(self):
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        win.open_calibration_window()
        cw = win._cal_window
        win._cal_window = None  # stop forwarding samples
        result = {}
        cw.start_capture(lambda n, t: None, lambda s, e: result.update(s=s, e=e))
        self.assertTrue(self.pump(4, lambda: "e" in result))
        self.assertIn("No new samples", result["e"])
        cw.close()

    # -- live plots: 50 kg, 1000 kg and PT -----------------------------------
    def calibrate_kg50(self):
        """Give the loaded file a 50 kg (ch0) calibration and reload it."""
        import calibration as C
        cfg = C.load_file(self.cal_path)
        C.set_manual_linear(cfg, "ch0", 7600.0, 0.0)
        C.set_zero_raw(cfg, "ch0", 0.00031, False)
        self.cal_path.write_text(json.dumps(cfg))
        self.win._reload_calibration_from_file()
        self.assertTrue(self.pump(3, lambda: not self.win._kg50_absent))

    def test_three_x_linked_plots_with_own_readouts(self):
        import pyqtgraph as pg
        win = self.win
        self.assertEqual(win.plots, (win.p_kg50, win.p_load, win.p_psi))
        for p in (win.p_kg50, win.p_load):
            self.assertIs(p.vb.linkedView(pg.ViewBox.XAxis), win.p_psi.vb)
        self.assertIn(">50kg Load Cell<", win.p_kg50.titleLabel.text)
        self.assertIn(">1000kg Load Cell: Weight / Thrust<", win.p_load.titleLabel.text)
        self.assertIn(">Tank Pressure<", win.p_psi.titleLabel.text)
        self.assertIs(win.c_ch0.getViewBox(), win.p_kg50.vb)   # the 50 kg curve is no longer on the 1000 kg plot
        self.assertIs(win.c_load.getViewBox(), win.p_load.vb)
        # Panning one plot in time moves the others.
        win.p_kg50.setXRange(100, 110, padding=0)
        self.app.processEvents()
        self.assertAlmostEqual(win.p_load.viewRange()[0][0], 100, places=3)
        self.assertAlmostEqual(win.p_psi.viewRange()[0][0], 100, places=3)

        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        self.calibrate_kg50()
        self.assertTrue(self.pump(3, lambda: win._series["ch0"].n > 300 and win.kg50_cur.value.text() != "—"))
        self.pump(0.2)
        self.assertFalse(win.kg50_overlay.isVisible())
        self.assertTrue(win.c_ch0.isVisible())
        self.assertEqual(win.calib_channels_lbl.text(), "1000 kg: calibrated · 50 kg: calibrated · PT: calibrated")
        for g, unit in ((win.readout_groups["kg50"], "KG"), (win.readout_groups["kg1000"], "KG"),
                        (win.readout_groups["psi"], "PSI")):
            self.assertEqual(g["cur"].title.text(), f"NOW ({unit})")
            cur, hi, lo = (float(g[k].value.text()) for k in ("cur", "max", "min"))
            self.assertLessEqual(lo, cur)
            self.assertLessEqual(cur, hi)
            # The PT uses the station's PX309 calibration (no zero needed).
            self.assertEqual(g["badge"].text(), "OK")
        self.assertLess(abs(float(win.kg50_cur.value.text())), 0.5)   # sim ch0 sits at its tare
        self.assertGreater(float(win.psi_cur.value.text()), 300)       # not the load cells' numbers
        # Each load plot scales its own y range around its own data.
        span50 = win.p_kg50.viewRange()[1]
        span1000 = win.p_load.viewRange()[1]
        self.assertNotEqual(span50, span1000)

    def live_curves(self):
        import pyqtgraph as pg
        return [item for p in self.win.plots for item in p.listDataItems()
                if isinstance(item, pg.PlotDataItem)]

    def test_live_curves_use_thin_pens(self):
        """Wide antialiased pens cost ~80 ms per curve per frame at 1200 Hz (GUI at
        ~1 fps); width 1 draws in under a millisecond. No live curve may go wider,
        in either display mode."""
        curves = self.live_curves()
        self.assertGreaterEqual(len(curves), 3)
        for raw in (False, True, False):
            if self.win.raw_values_btn.isChecked() != raw:
                self.win.raw_values_btn.click()
                self.app.processEvents()
            for c in self.live_curves():
                pen = c.opts["pen"]
                pen = pen if hasattr(pen, "widthF") else __import__("pyqtgraph").mkPen(pen)
                self.assertLessEqual(pen.widthF(), 1.0, f"{c.name() or c} pen is {pen.widthF()} wide (raw={raw})")

    def test_live_pens_redraw_a_full_window_fast(self):
        """Render smoke with the window's own live-curve pens: three plots each
        holding a full 10 s window at 2400 Hz must repaint well inside a frame.
        Fixed data in a separate widget, so the running sim can't swap in short
        live data. Width-2 antialiased pens take ~0.5 s here; width 1 ~6 ms."""
        import numpy as np
        import pyqtgraph as pg
        n = 24_000
        t = np.linspace(-10.0, 0.0, n)
        y = np.sin(t * 37.0) + np.random.default_rng(1).normal(0, 0.2, n)
        widget = pg.GraphicsLayoutWidget()
        widget.resize(1000, 600)
        widget.show()
        try:
            for row, live in enumerate((self.win.c_ch0, self.win.c_load, self.win.c_psi)):
                plot = widget.addPlot(row=row, col=0)
                curve = plot.plot(t, y, pen=live.opts["pen"])
                curve.setDownsampling(auto=True, method="peak")
                curve.setClipToView(True)
            self.app.processEvents()
            widget.grab()   # warm caches
            best = min(self._timed_grab(widget) for _ in range(3))
        finally:
            widget.close()
        self.assertLess(best, 0.15, f"live curves took {best * 1000:.0f} ms to repaint")

    def _timed_grab(self, widget):
        start = time.perf_counter()
        widget.grab()
        return time.perf_counter() - start

    def test_raw_toggle_maps_each_plot_to_its_own_channel(self):
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        self.calibrate_kg50()
        self.assertTrue(self.pump(3, lambda: win._series["ch0_raw"].n > 300 and win._series["load_raw"].n > 300))
        win.raw_values_btn.setChecked(True)
        self.pump(0.3)
        win._redraw()
        self.assertEqual(win.raw_values_btn.text(), "Show calibrated")
        self.assertIn(">50kg Load Cell: raw ch0<", win.p_kg50.titleLabel.text)
        self.assertIn(">1000kg Load Cell: raw ch1<", win.p_load.titleLabel.text)
        self.assertIn(">Tank Pressure: raw<", win.p_psi.titleLabel.text)
        for p, unit in ((win.p_kg50, "mV"), (win.p_load, "mV"), (win.p_psi, "counts")):
            self.assertIn(f">{unit}<", p.getAxis("left").labelText)
        # Sim: ch0 sits near +0.31 mV, ch1 near -0.125 mV (its zero).
        y50, y1000 = win.c_ch0.yData, win.c_load.yData
        self.assertAlmostEqual(float(y50[-1]), win._series["ch0_raw"].last()[1] * 1e3, places=6)
        self.assertAlmostEqual(float(y1000[-1]), win._series["load_raw"].last()[1] * 1e3, places=6)
        self.assertAlmostEqual(float(y50.mean()), 0.31, delta=0.02)
        self.assertAlmostEqual(float(y1000.mean()), -0.125, delta=0.02)
        self.assertEqual(win.kg50_cur.title.text(), "NOW (MV)")
        self.assertEqual(win.load_cur.title.text(), "NOW (MV)")
        self.assertEqual(win.psi_cur.title.text(), "NOW (V)")         # PT volts at the connector
        self.assertAlmostEqual(float(win.kg50_cur.value.text()), 0.31, delta=0.02)
        self.assertAlmostEqual(float(win.load_cur.value.text()), -0.125, delta=0.02)
        win.raw_values_btn.setChecked(False)
        self.pump(0.2)
        self.assertIn(">50kg Load Cell<", win.p_kg50.titleLabel.text)
        self.assertIn(">kg<", win.p_kg50.getAxis("left").labelText)
        self.assertEqual(win.kg50_cur.title.text(), "NOW (KG)")

    def test_kg50_absent_shows_not_calibrated(self):
        win = self.win
        # The fixture calibration has no ch0: the GS stream would say kg50_absent.
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        self.assertFalse(self.worker._cal.ch0.valid)
        self.assertTrue(self.pump(3, lambda: win._kg50_absent and win._series["ch0_raw"].n > 100))
        self.pump(0.2)
        self.assertTrue(win.kg50_overlay.isVisible())
        self.assertIn("50 kg cell not calibrated", win.kg50_overlay_text.toPlainText())
        self.assertFalse(win.c_ch0.isVisible())
        self.assertEqual(len(win.c_ch0.yData if win.c_ch0.yData is not None else []), 0)
        for m in (win.kg50_cur, win.kg50_max, win.kg50_min):
            self.assertEqual(m.value.text(), "—")
        self.assertEqual(win.kg50_badge.text(), "NOT CALIBRATED")
        self.assertEqual(win.load_badge.text(), "OK")             # the 1000 kg cell is unaffected
        self.assertNotEqual(win.load_cur.value.text(), "—")
        self.assertIn("50 kg: none", win.calib_channels_lbl.text())
        # The box sits inside the 50 kg plot area.
        vb = win.p_kg50.vb.sceneBoundingRect()
        box = win.kg50_overlay.sceneBoundingRect()
        self.assertTrue(vb.contains(box), (vb, box))
        # Show raw still plots ch0 volts (to check a fitted, uncalibrated cell).
        win.raw_values_btn.setChecked(True)
        self.pump(0.2)
        self.assertFalse(win.kg50_overlay.isVisible())
        self.assertGreater(len(win.c_ch0.yData), 0)
        self.assertIn("raw ch0 (not calibrated)", win.p_kg50.titleLabel.text)
        win.raw_values_btn.setChecked(False)
        # Calibrating the 50 kg cell clears the state.
        self.calibrate_kg50()
        self.pump(0.2)
        self.assertFalse(win.kg50_overlay.isVisible())
        self.assertTrue(win.c_ch0.isVisible())

    def test_railed_ch1_shows_no_sensor_fault_and_recovers(self):
        """The bench fault: ch1 pinned at code 0 (+25.78 mV) with the AD7193
        ERR bit on every block (sim injection)."""
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        self.calibrate_kg50()
        self.pump(1.5)                                         # clean for over a second first
        self.worker.radio.sim.rail_channel(1, 0)
        self.assertTrue(self.pump(4, lambda: win.overlays["kg1000"].isVisible()))
        msg = win.overlays["kg1000"].message
        self.assertEqual(msg.title, "1000 kg cell: no sensor / fault")
        self.assertIn("full scale", msg.detail)
        self.assertEqual(win.load_badge.text(), "RAILED")
        self.assertFalse(win.c_load.isVisible())
        for m in (win.load_cur, win.load_max, win.load_min):
            self.assertEqual(m.value.text(), "—")
        self.assertEqual(win.kg50_badge.text(), "OK")          # the other cell is unaffected
        self.assertFalse(win.kg50_overlay.isVisible())
        box, vb = win.overlays["kg1000"].sceneBoundingRect(), win.p_load.vb.sceneBoundingRect()
        self.assertTrue(vb.contains(box), (vb, box))
        # Show raw still plots ch1, pinned at the rail, to check the wiring.
        win.raw_values_btn.setChecked(True)
        self.pump(0.2)
        self.assertFalse(win.overlays["kg1000"].isVisible())
        self.assertTrue(win.c_load.isVisible())
        self.assertAlmostEqual(float(win.c_load.yData[-1]), 25.78125, places=3)
        self.assertEqual(win.load_badge.text(), "RAILED")
        win.raw_values_btn.setChecked(False)
        # Released: clean for 1 s clears it.
        self.worker.radio.sim.rail_channel(1, None)
        self.assertTrue(self.pump(4, lambda: not win.overlays["kg1000"].isVisible()))
        # The break stays on the badge until it is clicked; the readings are back.
        self.assertTrue(self.pump(2, lambda: win.load_badge.text() == "BREAK ×1"))
        self.assertNotEqual(win.load_cur.value.text(), "—")
        self.pump(0.5)
        self.assertEqual(win.load_badge.text(), "BREAK ×1")
        self.assertEqual(win.kg50_badge.text(), "OK")
        QtTest.QTest.mouseClick(win.load_badge, QtCore.Qt.MouseButton.LeftButton)
        self.assertEqual(win.load_badge.text(), "OK")

    def test_floating_pt_shows_no_sensor_fault(self):
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        self.worker.radio.sim.pt_floating = True
        self.assertTrue(self.pump(4, lambda: win.overlays["psi"].isVisible()))
        self.assertEqual(win.overlays["psi"].message.title, "Tank Pressure: no sensor / fault")
        self.assertIn("noisier", win.overlays["psi"].message.detail)
        self.assertEqual(win.psi_badge.text(), "FAULT")
        self.assertEqual(win.psi_cur.value.text(), "—")
        win.raw_values_btn.setChecked(True)          # counts still plotted
        self.pump(0.2)
        self.assertFalse(win.overlays["psi"].isVisible())
        self.assertGreater(len(win.c_psi.yData), 0)
        win.raw_values_btn.setChecked(False)
        self.worker.radio.sim.pt_floating = False
        self.assertTrue(self.pump(4, lambda: not win.overlays["psi"].isVisible()))

    def test_uncalibrated_ch1_and_unzeroed_pt_are_flagged(self):
        import calibration as C
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        # The PT runs on the station's PX309 calibration: no "needs a zero"
        # warning, here or in the calibration window.
        self.assertFalse(win._pt_needs_zero)
        self.assertFalse(win.pt_zero_warn_lbl.isVisible())
        win.open_calibration_window()
        cw = win._cal_window
        cw.sensor_btns["iadc"].click()
        self.app.processEvents()
        self.assertFalse(cw.pt_zero_lbl.isVisible())
        cw.close()
        cfg = C.load_file(self.cal_path)
        C.reset_channel(cfg, "ch1")
        self.cal_path.write_text(json.dumps(cfg))
        win._reload_calibration_from_file()
        self.assertTrue(self.pump(3, lambda: win.overlays["kg1000"].isVisible()))
        self.assertEqual(win.overlays["kg1000"].message.title, "1000 kg cell not calibrated")
        self.assertEqual(win.load_badge.text(), "NOT CALIBRATED")

    def test_ambient_zero_keeps_the_pt_slope(self):
        import calibration as C
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        win.open_calibration_window()
        cw = win._cal_window
        cw.sensor_btns["iadc"].click()
        cw.samples_spin.setValue(60)
        import htfp_sim
        saved, htfp_sim.SIM_TANK_RAW = htfp_sim.SIM_TANK_RAW, 385     # vented: a 0.5 V PT output
        try:
            self.pump(0.3)
            cw._capture_ambient_zero()
            self.assertTrue(self.pump(4, lambda: not cw.capture_busy))
        finally:
            htfp_sim.SIM_TANK_RAW = saved
        self.assertAlmostEqual(C.get_channel(cw.cfg, "iadc")["zero_raw"], 385, delta=3)
        ch = C.get_channel(cw.cfg, "iadc")
        ev = C.ChannelEval(ch)
        self.assertAlmostEqual(ev(ch["zero_raw"]), 0.0, places=6)        # ambient reads 0 psi
        self.assertAlmostEqual(ev(ch["zero_raw"] + 178.0), 100.0, places=3)  # slope unchanged
        self.assertFalse(cw.pt_zero_lbl.isVisible())

    def test_no_overlap_at_stand_window_sizes(self):
        """main.py opens 1500x940 (then maximised); 1440x900 is the smallest
        laptop screen it must fit. Readouts, titles and axes must not overlap
        and readout values must not be clipped, in both modes."""
        win = self.win
        self.assertTrue(self.pump(5, lambda: win.link_badge.text() == "LIVE"))
        self.calibrate_kg50()
        worst = {False: ("-1234.56", "-1234.56", "-12345.6"), True: ("-25.8000", "-25.8000", "4095")}
        for w, h in ((1500, 940), (1440, 900)):
            for raw in (False, True):
                with self.subTest(size=(w, h), raw=raw):
                    win.raw_values_btn.setChecked(raw)
                    win.resize(w, h)
                    self.pump(0.3)
                    win._frame_timer.stop()   # keep the worst-case texts below on screen
                    self.assertEqual((win.width(), win.height()), (w, h))   # nothing forces it wider
                    for key, text in zip(("kg50", "kg1000", "psi"), worst[raw]):
                        win.readout_groups[key]["cur"].set(text)
                    self.app.processEvents()
                    self.assert_no_overlap()
                    win._frame_timer.start()

    def assert_no_overlap(self):
        from PyQt6 import QtCore
        win = self.win

        def rect(wd):
            return QtCore.QRect(wd.mapTo(win, QtCore.QPoint(0, 0)), wd.size())
        boxes = []
        for g in win.readout_groups.values():
            for k in ("name", "badge", "cur", "max", "min"):
                wd = g[k]
                boxes.append((k, rect(wd)))
                lbls = [wd] if k in ("name", "badge") else [wd.title, wd.value]
                for lab in lbls:
                    need = lab.fontMetrics().horizontalAdvance(lab.text())
                    self.assertLessEqual(need, lab.contentsRect().width() + 1, f"clipped: {lab.text()!r}")
        for i, (a, ra) in enumerate(boxes):
            for b, rb in boxes[i + 1:]:
                self.assertFalse(ra.intersects(rb), f"{a} {ra} overlaps {b} {rb}")
        # Readouts above the plots, plots above the controls.
        pw = rect(win.plot_widget)
        self.assertLessEqual(max(r.bottom() for _, r in boxes), pw.top())
        self.assertLessEqual(pw.bottom(), rect(win.pause_btn).top())
        def area(item):  # layout rect in the scene (an axis's bounding rect also spans its grid lines)
            return item.mapRectToScene(item.rect())
        items = []
        for name, p in zip(("kg50", "kg1000", "psi"), win.plots):
            vb = area(p.vb)
            self.assertGreaterEqual(vb.height(), 50, f"{name} plot too short")
            items += [(f"{name} title", area(p.titleLabel)), (f"{name} view", vb),
                      (f"{name} left axis", area(p.getAxis("left")))]
        items.append(("time axis", area(win.p_psi.getAxis("bottom"))))
        for i, (a, ra) in enumerate(items):
            for b, rb in items[i + 1:]:
                inter = ra.intersected(rb)
                # Neighbouring items may share an edge pixel; nothing more.
                self.assertTrue(inter.width() <= 1 or inter.height() <= 1, f"{a} {ra} overlaps {b} {rb}")
        lefts = {round(p.vb.sceneBoundingRect().left()) for p in win.plots}
        self.assertEqual(len(lefts), 1, "time axes not aligned")


if __name__ == "__main__":
    unittest.main()
