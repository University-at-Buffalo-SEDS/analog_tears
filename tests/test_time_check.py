import os
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ui" / "UI"))
import time_check as T  # noqa: E402


class TimeCheckTest(unittest.TestCase):
    def test_good_after_five_agreeing_blocks_without_a_fixed_wait(self):
        t = T.TimeCheck()
        for i in range(4):
            self.assertEqual(t.update(True, True, 130.0), T.SETTLING)
        self.assertEqual(t.update(True, True, 140.0), T.GOOD)
        self.assertTrue(t.ok)
        self.assertEqual(t.snapshot()["late_ms_median"], 130.0)

    def test_one_late_block_does_not_flip_it_five_do(self):
        t = T.TimeCheck()
        for _ in range(5):
            t.update(True, True, 100.0)
        for _ in range(4):
            t.update(True, True, 5000.0)
        self.assertTrue(t.ok)
        t.update(True, True, 5000.0)
        self.assertEqual(t.state, T.SETTLING)
        for _ in range(5):
            t.update(True, True, 90.0)
        self.assertTrue(t.ok)  # recovers after a resync

    def test_board_offset_off_holds_and_no_clock_is_not_synced(self):
        t = T.TimeCheck()
        for _ in range(20):
            t.update(True, True, 208_000.0)   # the bench's 208 s late session
        self.assertEqual(t.state, T.SETTLING)
        self.assertEqual(t.update(False, True, 100.0), T.NOT_SYNCED)
        self.assertEqual(t.update(True, False, None), T.NOT_SYNCED)


class LateDeliveryIsNotAClockFault(unittest.TestCase):
    """The 2026-12-07 station gaps (98 s, 110 s): radio bytes kept coming,
    blocks arrived over 1 s late, and the old check stopped streaming."""

    def feed(self, t, start_ms, seconds, late_ms, offset=50.0, step_ms=100.0):
        now = start_ms
        while now < start_ms + seconds * 1000.0:
            t.update(True, True, late_ms, offset, now)
            now += step_ms
        return now

    def test_after_a_steady_clock_late_blocks_keep_streaming(self):
        t = T.TimeCheck()
        now = self.feed(t, 0.0, T.STABLE_SPAN_MS / 1000.0 + 1, 120.0)
        self.assertTrue(t.ok and t.clock_steady)
        now = self.feed(t, now, 110, 4_000.0)          # the radio 4 s behind for 110 s
        self.assertTrue(t.ok)
        self.feed(t, now, 2, 120.0)
        self.assertTrue(t.ok)

    def test_before_the_clock_is_steady_only_the_strict_window_counts(self):
        t = T.TimeCheck()
        now = self.feed(t, 0.0, 10, 120.0)
        self.assertTrue(t.ok)
        self.feed(t, now, 2, 4_000.0)
        self.assertEqual(t.state, T.SETTLING)

    def test_a_clock_step_needs_the_board_window_again(self):
        t = T.TimeCheck()
        now = self.feed(t, 0.0, T.STABLE_SPAN_MS / 1000.0 + 1, 120.0)
        now = self.feed(t, now, 2, 120.0, offset=1_550.0)  # the network clock moved 1.5 s
        self.assertFalse(t.clock_steady)
        self.feed(t, now, 2, 1_600.0, offset=1_550.0)      # board still on the old syncs: 1.6 s late
        self.assertEqual(t.state, T.SETTLING)

    def test_grossly_wrong_times_never_pass(self):
        for late in (208_000.0, -5_000.0, T.DEFAULT_MAX_LATE_MS):
            t = T.TimeCheck()
            now = self.feed(t, 0.0, T.STABLE_SPAN_MS / 1000.0 + 1, 120.0)
            self.feed(t, now, 2, late)
            self.assertEqual(t.state, T.SETTLING, late)

    def test_the_station_limit_widens_the_window(self):
        t = T.TimeCheck()
        t.max_late_ms = 300_000.0
        now = self.feed(t, 0.0, T.STABLE_SPAN_MS / 1000.0 + 1, 120.0)
        self.feed(t, now, 5, 60_000.0)
        self.assertTrue(t.ok)

    def test_offset_jitter_under_the_limit_keeps_it_steady(self):
        t = T.TimeCheck()
        now, i = 0.0, 0
        while now < T.STABLE_SPAN_MS + 1000:
            t.update(True, True, 120.0, 50.0 + (i % 7) * 30.0, now)   # 0..180 ms jitter
            now += 100.0
            i += 1
        self.assertTrue(t.clock_steady)


if __name__ == "__main__":
    unittest.main()
