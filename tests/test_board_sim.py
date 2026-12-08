"""Whole-board host simulation (tests/host/board_sim.c) checked end to end.

The real firmware (htfp_app.c, htfp_board.c, ad7193.c, codec, logic, SiK
check) runs against modelled hardware; the bytes it sends through the radio
are decoded here with the UI's decoder and compared with what the modelled
AD7193 and pins actually did. See tests/host/board_sim.c for the scenario."""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import htfp_protocol as P  # noqa: E402

FW = ROOT / "firmware" / "Core" / "Src"
SOURCES = ["htfp_app.c", "htfp_board.c", "htfp_codec.c", "htfp_logic.c", "rfd_sik.c", "ad7193.c"]
PIN = {"I": 14, "P": 3, "T": 4, "S": 15}  # GPIOB pin numbers (firmware/Core/Inc/main.h)


def run_sim(*args: str) -> dict:
    cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc")
    if not cc:
        raise unittest.SkipTest("no host C compiler")
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        subprocess.run([sys.executable, str(ROOT / "firmware/scripts/rfd_profile.py"),
                        str(ROOT / "config/rfd-profile.json"), str(d / "rfd_profile.h")], check=True)
        sanitize = [] if sys.platform == "win32" else ["-fsanitize=address,undefined"]
        subprocess.run([cc, "-std=c11", "-O1", "-g", "-Wall", "-Werror", *sanitize,
                        "-I", str(ROOT / "tests/host"), "-I", str(ROOT / "tests"),
                        "-I", str(ROOT / "firmware/Core/Inc"), "-I", str(d),
                        str(ROOT / "tests/host/board_sim.c"), *[str(FW / s) for s in SOURCES],
                        "-lm", "-o", str(d / "board_sim")], check=True)
        out = subprocess.run([str(d / "board_sim"), *args], check=True, capture_output=True, text=True,
                             timeout=120)
    return json.loads(out.stdout)


class BoardSimulation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = run_sim()
        cls.t0 = cls.sim["boot_done_s"]
        reader = P.FrameReader()
        cls.frames = list(reader.feed(bytes.fromhex(cls.sim["ui_stream"])))
        cls.rejected_by_ui = reader.rejected
        cls.blocks = [P.decode_block(p) for t, p in cls.frames if t == P.T_DATA_BLOCK]
        cls.status = [P.decode_status(p) for t, p in cls.frames if t == P.T_STATUS]
        cls.acks = [P.decode_ack(p) for t, p in cls.frames if t == P.T_ACK]
        cls.hellos = [P.decode_hello(p) for t, p in cls.frames if t == P.T_HELLO]

    # ---- link and radio -------------------------------------------------
    def test_stream_is_clean(self):
        self.assertEqual(self.rejected_by_ui, 0)
        self.assertGreater(len(self.blocks), 500)
        self.assertGreater(len(self.status), 150)  # 5 Hz over ~36 s

    def test_radio_check_fixed_a_factory_modem(self):
        m = self.sim["modem"]
        self.assertEqual((m["baud"], m["air"], m["netid"], m["ecc"]), (115200, 224, 47, 0))
        self.assertEqual((m["saves"], m["resets"]), (1, 1))
        self.assertEqual(m["txpower"], 30)  # report-only: untouched
        self.assertTrue(self.hellos)
        h = self.hellos[0]
        self.assertEqual((h.version, h.fw_major, h.radio_result, h.baud, h.profile),
                         (2, 2, 2, 115200, "htfp-sik-224k"))
        self.assertTrue(all(s.radio_result == 2 for s in self.status))
        self.assertLess(self.t0, 12.0, "boot (radio fix + AD7193 start) took too long")

    def test_radio_check_finishes_while_the_ui_sends(self):
        # The UI sent a TIME_SYNC every second all through boot (fw 2.3 never
        # left the radio check like that); the check still fixed the modem.
        self.assertGreaterEqual(self.sim["boot_syncs"], 5)
        self.assertEqual(self.hellos[0].radio_result, 2)

    def test_throughput_fits_the_serial_link(self):
        dur = self.sim["end_s"] - self.t0
        rate = len(self.sim["ui_stream"]) / 2 / dur
        self.assertLess(rate, 0.5 * 11520, f"{rate:.0f} B/s")
        self.assertEqual(self.status[-1].blocks_dropped, 0)

    # ---- samples ---------------------------------------------------------
    def test_every_streamed_conversion_arrives_exactly(self):
        truth = self.sim["conversions"]  # [t_conv, t_read, channel, code], in read order
        got = [(ch, code) for b in self.blocks for ch, code in zip(b.channel, b.code)]
        want = [(c[2], c[3]) for c in truth]
        self.assertEqual(got, want[: len(got)])
        # Only the block still being filled when the simulation stops is missing.
        unsent = truth[len(got):]
        self.assertLess(len(unsent), 48)
        self.assertTrue(all(c[1] > self.sim["end_s"] - 0.051 for c in unsent))

    def test_sample_times_match_the_conversions(self):
        truth = self.sim["conversions"]
        times = [t for b in self.blocks for t in b.times_us()]
        worst = max(abs(t / 1e6 - c[0]) for t, c in zip(times, truth))
        self.assertLess(worst, 0.004, f"worst timestamp error {worst * 1e3:.2f} ms")
        seqs = [b.seq for b in self.blocks]
        self.assertEqual(seqs, list(range(seqs[0], seqs[0] + len(seqs))))

    def test_pressure_is_sampled_with_each_conversion(self):
        # The model's pressure steps every 50 ms; the reading taken with a
        # conversion matches the step at that time (allow the boundary).
        def at(t):
            return 1500 + (int(t * 20.0) % 7) * 37
        truth = self.sim["conversions"]
        values = [v for b in self.blocks for v in b.iadc]
        pairs = [(v, c) for v, c in zip(values, truth) if v is not None]
        ok = sum(v in (at(c[1]), at(c[1] - 0.001), at(c[0])) for v, c in pairs)
        self.assertGreater(ok / len(pairs), 0.995)

    def test_tank_pt_stream_can_be_turned_off_and_on(self):
        def rel(b):
            return b.t_first_us / 1e6 - self.t0
        off = [b for b in self.blocks if 22.3 < rel(b) < 28.9]
        on = [b for b in self.blocks if rel(b) < 21.9 or rel(b) > 29.3]
        self.assertTrue(off and all(b.flags & P.BLOCK_FLAG_NO_PRESSURE and b.iadc == [None] * b.n for b in off))
        self.assertTrue(all(not b.flags & P.BLOCK_FLAG_NO_PRESSURE for b in on))
        st = [(s.board_us / 1e6 - self.t0, s.pressure_off) for s in self.status]
        self.assertTrue(all(p for t, p in st if 22.3 < t < 28.9))
        self.assertTrue(all(not p for t, p in st if t < 21.9 or t > 29.3))
        # Only the flag changed: FS stayed 1, no AD7193 restart beyond the stall's.
        self.assertTrue(all(b.ad_fs == 1 for b in off))
        # The CONFIG with FS 3 + pressure off while firing was refused entirely.
        self.assertTrue(all(not p for t, p in st if 9.0 < t < 21.9))

    def test_fs_change_applies_when_idle_and_doubles_the_rate(self):
        fs = [(b.t_first_us / 1e6 - self.t0, b.ad_fs) for b in self.blocks]
        self.assertTrue(all(f == 2 for t, f in fs if t < 4.9))
        self.assertTrue(all(f == 1 for t, f in fs if t > 6.5))  # FS 3 while firing was refused

        def rate(lo, hi):
            n = sum(b.n for b in self.blocks if lo <= b.t_first_us / 1e6 - self.t0 < hi)
            return n / (hi - lo)
        slow, fast = rate(1.5, 4.5), rate(13.0, 16.0)
        self.assertAlmostEqual(slow, 600, delta=30)
        self.assertAlmostEqual(fast, 1200, delta=60)

    # ---- commands and the firing sequence --------------------------------
    def test_acks(self):
        by_seq = {a.seq: a for a in self.acks if a.seq}
        self.assertEqual((by_seq[1].cmd, by_seq[1].pin_on, by_seq[1].result), ("T", True, 0))
        self.assertEqual((by_seq[2].cmd, by_seq[2].pin_on, by_seq[2].result, by_seq[2].state), ("I", True, 0, 1))
        self.assertEqual(by_seq[3].result, 1)  # unknown command
        self.assertEqual((by_seq[5].cmd, by_seq[5].pin_on, by_seq[5].state), ("I", False, 0))
        unsolicited = [(a.cmd, a.pin_on) for a in self.acks if a.seq == 0]
        self.assertEqual(unsolicited, [("P", True), ("P", False), ("I", False)])
        # The bad-CRC "fire" in the garbage was rejected, never executed.
        self.assertTrue(any(s.rx_rejected > 0 for s in self.status))

    def test_firing_sequence_timing_on_the_pins(self):
        g = [(t - self.t0, pin, lvl) for t, pin, lvl in self.sim["gpio"]]
        ign = [(t, lvl) for t, pin, lvl in g if pin == PIN["I"]]
        pil = [(t, lvl) for t, pin, lvl in g if pin == PIN["P"]]
        fire = ign[0][0]
        self.assertAlmostEqual(fire, 9.0, delta=0.05)
        self.assertEqual([lvl for _, lvl in pil], [1, 0])
        self.assertAlmostEqual(pil[0][0] - fire, 5.0, delta=0.002)
        self.assertAlmostEqual(pil[1][0] - pil[0][0], 1.5, delta=0.002)
        self.assertAlmostEqual(ign[1][0] - fire, 10.0, delta=0.002)
        # Second fire aborted after 2 s: igniter off, the pilot never opened.
        self.assertAlmostEqual(ign[3][0] - ign[2][0], 2.0, delta=0.05)
        self.assertEqual(len(pil), 2)
        self.assertEqual(g[0][1:], (PIN["T"], 1))

    def test_status_reports_the_sequence(self):
        states = []
        for s in self.status:
            if not states or states[-1] != s.state:
                states.append(s.state)
        self.assertEqual(states, [0, 1, 2, 3, 4, 0, 1, 0])
        firing = [s for s in self.status if s.state == 1]
        self.assertTrue(all(s.output_on("I") for s in firing))
        self.assertTrue(all(s.output_on("T") for s in self.status[-10:]))

    # ---- time sync ---------------------------------------------------------
    def test_one_way_time_sync(self):
        k = self.sim["utc_k"]
        syncs = self.sim["syncs"]  # [sent_s, delay_us to the frame's last byte]
        synced = [s for s in self.status if s.time_synced]
        self.assertTrue(synced)
        self.assertFalse(self.status[0].time_synced)
        for s in synced:
            seen = [d for sent, d in syncs if sent * 1e6 + d <= s.board_us]
            expected = k - min(seen[-16:])
            self.assertLessEqual(abs(s.offset_us - expected), 2, (s.offset_us, expected))
        first_sync = (syncs[0][0] * 1e6 + syncs[0][1]) / 1e6
        late = [b for b in self.blocks if b.t_first_us / 1e6 > first_sync + 0.1]
        self.assertTrue(all(b.flags & P.BLOCK_FLAG_TIME_SYNC for b in late))

    # ---- sensors and recovery --------------------------------------------
    def test_temperatures_supply_and_battery(self):
        self.assertEqual(self.sim["adc1_scan_ok"], 1)
        # Before the railed window (t 36 s): it makes the AD7193 temperature unknown.
        s = [x for x in self.status if x.board_us / 1e6 < self.t0 + 35.0][-1]
        self.assertAlmostEqual(s.mcu_temp_c, 30.0, delta=0.5)
        self.assertAlmostEqual(s.vdda_v, 3.300, delta=0.005)
        self.assertAlmostEqual(s.adc_temp_c, self.sim["ad_temp_c"], delta=0.2)
        # Railed results: the temperature reads as unknown, never a railed value.
        self.assertIsNone(self.status[-1].adc_temp_c)
        raw = 1577
        slope = (14.0 - 13.0) / (1577.0 - 1464.0)
        want = ((slope * raw) + (14.0 - slope * 1577.0)) * (14.0 / 13.2) - 0.1
        self.assertAlmostEqual(s.battery_v, want, delta=0.01)
        self.assertGreaterEqual(self.sim["temp_reads"], 4)
        # The die temperature is never read while the sequence runs.
        self.assertTrue(all(s.adc_temp_c is not None for s in self.status
                            if self.t0 + 2 < s.board_us / 1e6 < self.t0 + 35.0))

    def test_the_main_loop_never_blocks_and_the_stream_never_pauses(self):
        # AD7193 restarts (the FS change at t 5 s, the recovery after the 0.6 s
        # stall at t 24 s) take milliseconds: the driver waits the datasheet's
        # 500 us after a reset, not 500 ms plus 100 ms per register write (a
        # ~0.9 s pause each). 11 s of railed results (the bench's loose cable,
        # t 36..47 s) make the temperature read fail every 5 s, which before
        # fw 2.2 restarted the AD7193 each time.
        self.assertEqual(self.sim["poll_stalls"], [])
        late = [(round(t - self.t0, 1), ms) for _, t, ms in self.sim["ui_gaps"]
                if t - self.t0 > 1.0 and ms > 300 and not 24.0 <= t - self.t0 <= 25.0]
        self.assertEqual(late, [])

    def test_ad7193_stall_is_recovered(self):
        before = [s.ad_restarts for s in self.status if s.board_us / 1e6 < self.t0 + 23.0]
        after = [s.ad_restarts for s in self.status if s.board_us / 1e6 > self.t0 + 26.0]
        self.assertEqual(after[-1], before[-1] + 1)
        late = [b for b in self.blocks if b.t_first_us / 1e6 > self.t0 + 26.0]
        self.assertGreater(sum(b.n for b in late), 1000)
        gap_blocks = [b for b in self.blocks if self.t0 + 24.0 < b.t_first_us / 1e6 < self.t0 + 26.0]
        self.assertTrue(any(b.flags & P.BLOCK_FLAG_DROPPED for b in gap_blocks))



class BoardSimulationDeafRadio(unittest.TestCase):
    """A radio that passes data but never answers +++, while the UI sends a
    TIME_SYNC every second (the bench, 2026-12-07: fw 2.3 never left the radio
    check). The board gives up on the radio in bounded time and streams."""

    @classmethod
    def setUpClass(cls):
        cls.sim = run_sim("deaf")
        cls.frames = list(P.FrameReader().feed(bytes.fromhex(cls.sim["ui_stream"])))

    def test_boot_ends_and_the_board_streams(self):
        self.assertGreaterEqual(self.sim["boot_syncs"], 5)
        self.assertLess(self.sim["boot_done_s"], 25.0)
        hellos = [P.decode_hello(p) for t, p in self.frames if t == P.T_HELLO]
        self.assertTrue(hellos)
        self.assertEqual(hellos[0].radio_result, 3)  # no modem
        self.assertGreater(sum(t == P.T_DATA_BLOCK for t, _ in self.frames), 500)


if __name__ == "__main__":
    unittest.main()
