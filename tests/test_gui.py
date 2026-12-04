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
    from PyQt6 import QtWidgets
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
                                              "pressure_psi", "state", "outputs"])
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
            self.assertTrue(self.pump(3, lambda: "settled" in sec.status_lbl.text()))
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


if __name__ == "__main__":
    unittest.main()
