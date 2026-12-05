"""The HTFP UI reopens its radio port when the board falls silent because
the port went away or was replaced (a USB radio pulled and plugged back in:
macOS keeps the old handle open and it just reads nothing)."""
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
UI = Path(__file__).resolve().parents[1] / "ui" / "UI"
sys.path.insert(0, str(UI))

import main as M  # noqa: E402
import radio as R  # noqa: E402


class _FakeSerial:
    is_open = True

    def close(self):
        self.is_open = False


class PortReplaced(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.port = os.path.join(self.dir.name, "cu.usbserial-TEST")
        Path(self.port).write_text("")

    def tearDown(self):
        self.dir.cleanup()

    def opened(self):
        r = R.Radio(self.port, 115200)
        r.ser = _FakeSerial()
        r._port_ident = r._ident()
        return r

    def test_same_node_is_not_replaced(self):
        self.assertFalse(self.opened().port_replaced())

    def test_gone_or_recreated_node_is_replaced(self):
        r = self.opened()
        os.remove(self.port)
        self.assertTrue(r.port_replaced())
        keep = Path(self.port + ".keep")
        keep.write_text("")  # holds the old inode number so the new file gets another
        Path(self.port).write_text("")
        self.assertTrue(r.port_replaced())


class SilenceCheck(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.port = os.path.join(self.dir.name, "cu.usbserial-TEST")
        Path(self.port).write_text("")
        cal = Path(__file__).resolve().parent / "fixtures" / "loadcell_calibration.json"
        M.save_setting = lambda *a, **k: None
        self.w = M.RadioWorker(com_port=self.port, calibration_path=cal,
                               data_dir=Path(self.dir.name) / "Data", radio_check=False)
        self.w.radio.ser = _FakeSerial()
        self.w.radio._port_ident = self.w.radio._ident()
        self.msgs = []
        self.w.status.connect(self.msgs.append)

    def tearDown(self):
        self.dir.cleanup()

    def test_quiet_link_with_the_same_port_reports_silence_then_reopens_late(self):
        t = time.monotonic()
        self.w._connected_at = t
        self.assertFalse(self.w._link_silence_check(t + 1.0))       # within SILENT_CHECK_S
        self.assertFalse(self.w._link_silence_check(t + 4.0))       # silent, same port: report only
        self.assertTrue(any("No data from the HTFP" in m for m in self.msgs))
        self.assertTrue(self.w.radio.is_connected())
        self.assertTrue(self.w._link_silence_check(t + 16.0))       # SILENT_REOPEN_S: reopen once
        self.assertFalse(self.w.radio.is_connected())

    def test_replaced_port_is_closed_for_the_reconnect_loop(self):
        t = time.monotonic()
        self.w._connected_at = t
        os.remove(self.port)
        self.assertTrue(self.w._link_silence_check(t + 4.0))
        self.assertFalse(self.w.radio.is_connected())
        self.assertTrue(any("went away or was replaced" in m for m in self.msgs))


class WorkerSurvivesErrors(unittest.TestCase):
    """One bad loop cycle never stops the stream (before, the thread ended
    and the UI showed no data until it was restarted)."""

    def run_worker(self, patch, seconds=4.0):
        from PyQt6 import QtCore
        app = QtCore.QCoreApplication.instance() or QtCore.QCoreApplication([])
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        cal = Path(__file__).resolve().parent / "fixtures" / "loadcell_calibration.json"
        M.save_setting = lambda *a, **k: None
        w = M.RadioWorker(com_port="SIM", calibration_path=cal, data_dir=Path(d.name) / "Data", sim_rate_hz=600)
        got = {"samples": 0, "after": 0, "patched": False}
        w.samples.connect(lambda b: got.__setitem__("samples", got["samples"] + len(b["t"])))
        w.start()
        end = time.time() + seconds
        while time.time() < end:
            app.processEvents()
            time.sleep(0.01)
            if not got["patched"] and got["samples"] > 0:
                patch(w)
                got["patched"] = True
                got["before"] = got["samples"]
        got["after"] = got["samples"] - got.get("before", 0)
        alive = w.isRunning()
        w.stop()
        w.wait(5000)
        return w, got, alive, Path(d.name) / "Data"

    def test_an_exception_in_sample_handling_is_logged_and_the_stream_goes_on(self):
        def patch(w):
            orig = w._handle_samples
            state = {"raised": False}

            def once(*a, **k):
                if not state["raised"]:
                    state["raised"] = True
                    raise ValueError("bench-style surprise")
                return orig(*a, **k)
            w._handle_samples = once
        w, got, alive, data = self.run_worker(patch)
        self.assertTrue(alive)
        self.assertEqual(w._worker_errors, 1)
        self.assertGreater(got["after"], 500)
        self.assertIn("bench-style surprise", (data / "worker_errors.log").read_text())

    def test_a_failed_command_write_reconnects_instead_of_ending_the_worker(self):
        def patch(w):
            orig = w.radio.write
            state = {"raised": False}

            def once(data):
                if not state["raised"]:
                    state["raised"] = True
                    raise ConnectionError("port gone")
                return orig(data)
            w.radio.write = once
            w._reconcile_tank_pt = lambda st: w.radio.write(b"x")
        w, got, alive, _ = self.run_worker(patch)
        self.assertTrue(alive)
        self.assertGreater(got["after"], 300)


if __name__ == "__main__":
    unittest.main()
