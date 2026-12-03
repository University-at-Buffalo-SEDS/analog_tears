"""HTFP UI <-> ground station: the GS launch clock opens the launch file."""
import sys
import tempfile
import unittest
import urllib.error
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import gs_link as G  # noqa: E402
import recording as R  # noqa: E402


class ClockParsing(unittest.TestCase):
    def test_presented_and_raw_clocks(self):
        now = 1_764_000_000.0
        self.assertEqual(G.t0_from_clock({"kind": "idle"}, now).t0_utc_s, None)
        self.assertEqual(G.t0_from_clock({"kind": "t_minus", "duration_ms": 8000}, now).t0_utc_s, now + 8.0)
        self.assertEqual(G.t0_from_clock({"kind": "t_plus", "duration_ms": 3000}, now).t0_utc_s, now - 3.0)
        raw = {"kind": "t_minus", "anchor_timestamp_ms": 1_764_000_005_000, "duration_ms": 10_000}
        self.assertEqual(G.t0_from_clock(raw, now).t0_utc_s, 1_764_000_015.0)
        self.assertEqual(G.t0_from_clock({"kind": "t_plus", "anchor_timestamp_ms": 1_764_000_001_000}, now).t0_utc_s,
                         1_764_000_001.0)

    def test_poll_sends_the_bearer_token_and_reports_errors(self):
        seen = {}

        def fetch(url, headers):
            seen.update(url=url, headers=headers)
            return {"kind": "t_minus", "duration_ms": 5000}
        c = G.GsLaunchClock("http://gs:3000/", "secret", lambda *a: None, fetch=fetch, utc_now=lambda: 100.0)
        clock, st = c.poll_once()
        self.assertEqual(seen["url"], "http://gs:3000/api/launch_clock")
        self.assertEqual(seen["headers"]["Authorization"], "Bearer secret")
        self.assertEqual((clock.kind, clock.t0_utc_s, st["ok"]), ("t_minus", 105.0, True))

        def denied(url, headers):
            raise urllib.error.HTTPError(url, 401, "no", {}, None)
        clock, st = G.GsLaunchClock("http://gs", None, lambda *a: None, fetch=denied).poll_once()
        self.assertEqual((clock.kind, st["ok"], st["label"]), ("idle", False, "sign-in needed"))
        self.assertNotIn("secret", repr(c.__dict__.get("url")))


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
        self.rec.gs_clock(t0)            # T-30: too early
        self.assertEqual(self.rec.phase, R.ARMED)
        self.advance(16)
        self.rec.gs_clock(t0)            # T-14: open with the pre-roll
        self.assertEqual(self.rec.phase, R.OPEN)
        self.assertEqual(self.events[-1], ("launch_file_open", "GS launch"))
        self.advance(33)                 # to T+19: still open
        self.assertEqual(self.rec.phase, R.OPEN)
        self.advance(2)                  # past T+20
        self.assertEqual(self.events[-1], ("launch_file_close", "GS launch window ended"))
        lines = self.rec.path.read_text().splitlines()
        self.assertEqual(lines[0], ",".join(R.CSV_COLUMNS))
        self.assertGreater(len(lines), 340)  # 15 s pre-roll + ~34 s live at 10 rows/s

    def test_a_local_fire_inside_the_gs_window_keeps_it_open_until_its_own_end(self):
        t0 = self.utc[0] + 5
        self.rec.gs_clock(t0)
        self.advance(5)
        self.advance(12, state=1)        # the HTFP sequence runs past T+20 ...
        self.advance(10, state=2)
        self.advance(1, state=0)         # ... then idle: drain POST_S from here
        self.assertIn(self.rec.phase, (R.DRAINING,))
        self.advance(21)
        self.assertEqual(self.events[-1], ("launch_file_close", "window ended"))
        opens = [e for e in self.events if e[0] == "launch_file_open"]
        self.assertEqual(len(opens), 1)

    def test_countdown_cancelled_before_t0_closes_the_file(self):
        t0 = self.utc[0] + 10
        self.rec.gs_clock(t0)
        self.advance(3)
        self.rec.gs_clock(None)
        self.assertEqual(self.events[-1], ("launch_file_close", "GS countdown cancelled"))


if __name__ == "__main__":
    unittest.main()
