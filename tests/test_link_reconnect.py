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


if __name__ == "__main__":
    unittest.main()
