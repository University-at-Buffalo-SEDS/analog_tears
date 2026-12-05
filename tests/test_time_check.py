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


if __name__ == "__main__":
    unittest.main()
