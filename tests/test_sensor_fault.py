"""Sensor fault detection (sensor_fault.py): AD7193 rail / ERR, PT range and
noise, qualification and recovery hysteresis, the PT zero check, and the
worker's handling of a faulted channel (recording, live samples, events)."""
import math
import random
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import calibration as C  # noqa: E402
import htfp_protocol as P  # noqa: E402
import htfp_sim as S  # noqa: E402
import link as L  # noqa: E402
import sensor_fault as F  # noqa: E402

RAIL_CODE_V = P.ad_code_to_volts(0)          # +25.78 mV, the bench's ch1


def make_block(seq, t0_us, ch_codes, iadc, flags=0, dt_us=1000):
    """A decoded block plus its samples: ch_codes is [(channel, code)]."""
    n = len(ch_codes)
    payload = S.encode_block(seq, t0_us, t0_us + dt_us * (n - 1), flags, 2, [c for c, _ in ch_codes],
                             [k for _, k in ch_codes], iadc)
    block = P.decode_block(payload)
    return block, L.block_samples(block, L.TimeMap(), 1_700_000_000_000_000 + t0_us)


def ok_code(v=1e-4):
    return S.volts_to_ad_code(v)


class Qualifier(unittest.TestCase):
    def test_qualifies_after_half_a_second_and_recovers_after_one(self):
        q = F.FaultQualifier()
        t = 0
        for _ in range(50):                       # 0 .. 0.49 s of bad conversions at 10 ms
            self.assertIsNone(q.update(t, True, "railed"))
            t += 10_000
        self.assertFalse(q.faulted)
        self.assertEqual(q.update(t, True, "railed"), "start")   # 0.50 s
        self.assertTrue(q.faulted)
        self.assertEqual(q.reason, "railed")
        t += 10_000
        for _ in range(100):                      # 0.99 s clean
            self.assertIsNone(q.update(t, False))
            t += 10_000
        self.assertTrue(q.faulted)
        self.assertEqual(q.update(t, False), "end")
        self.assertFalse(q.faulted)

    def test_a_good_conversion_restarts_the_bad_run_and_vice_versa(self):
        q = F.FaultQualifier()
        t = 0
        for i in range(200):                      # bad with a good one every 40 ms: never qualifies
            q.update(t, i % 4 != 3, "railed")
            t += 10_000
        self.assertFalse(q.faulted)
        for _ in range(60):
            q.update(t, True, "railed")
            t += 10_000
        self.assertTrue(q.faulted)
        for i in range(300):                      # clean with a bad one every 0.5 s: never recovers
            q.update(t, i % 50 == 49, "railed")
            t += 10_000
        self.assertTrue(q.faulted)

    def test_min_samples_over_a_gap(self):
        q = F.FaultQualifier()
        q.update(0, True)
        self.assertIsNone(q.update(2_000_000, True))   # 2 s apart, but only 2 conversions
        self.assertFalse(q.faulted)

    def test_no_verdict_moves_neither_run(self):
        q = F.FaultQualifier()
        for i in range(60):
            q.update(i * 10_000, True, "noisy")
        self.assertTrue(q.faulted)
        for i in range(60, 300):
            q.update(i * 10_000, None)
        self.assertTrue(q.faulted)

    def test_board_restart_restarts_the_run(self):
        q = F.FaultQualifier()
        for i in range(40):
            q.update(5_000_000 + i * 10_000, True)
        for i in range(20):                       # time went backwards: a new run of 0.2 s
            q.update(i * 10_000, True)
        self.assertFalse(q.faulted)


class Verdicts(unittest.TestCase):
    def test_railed_code_is_bad(self):
        block, samples = make_block(0, 0, [(0, ok_code()), (1, 0), (0, ok_code()), (1, 0xFFFFFF)],
                                    [1600] * 4, flags=P.BLOCK_FLAG_AD_ERROR)
        v = F.block_ad_verdicts(block, [s.volts for s in samples])
        self.assertEqual(v, [(False, ""), (True, "railed"), (False, ""), (True, "railed")])
        self.assertAlmostEqual(samples[1].volts, 0.025781, places=6)

    def test_err_without_a_railed_conversion_marks_the_block(self):
        block, samples = make_block(0, 0, [(0, ok_code()), (1, ok_code())], [1600] * 2,
                                    flags=P.BLOCK_FLAG_AD_ERROR)
        self.assertEqual(F.block_ad_verdicts(block, [s.volts for s in samples]),
                         [(True, "ad_error"), (True, "ad_error")])

    def test_fw21_per_channel_err_faults_only_its_channel(self):
        # The bench: 1000 kg (ch1) unplugged and erroring, 50 kg (ch0) connected.
        # fw 2.1 says which channel had ERR, so ch0 stays good.
        block, samples = make_block(0, 0, [(0, ok_code()), (1, ok_code()), (0, ok_code()), (1, ok_code())],
                                    [1600] * 4, flags=P.BLOCK_FLAG_AD_ERROR | P.BLOCK_FLAG_AD_ERROR_CH1)
        v = F.block_ad_verdicts(block, [s.volts for s in samples], [s.channel for s in samples])
        self.assertEqual(v, [(False, ""), (True, "ad_error"), (False, ""), (True, "ad_error")])
        # A railed conversion is bad even without its channel's flag.
        block, samples = make_block(0, 0, [(0, ok_code()), (1, 0)], [1600] * 2, flags=0)
        v = F.block_ad_verdicts(block, [s.volts for s in samples], [s.channel for s in samples])
        self.assertEqual(v, [(False, ""), (True, "railed")])
        # SensorHealth uses it once the HELLO says 2.1.
        h = F.SensorHealth()
        h.per_channel_errors = True
        t = 0
        for _ in range(200):
            block, samples = make_block(t, t, [(0, ok_code()), (1, ok_code())], [1600] * 2,
                                        flags=P.BLOCK_FLAG_AD_ERROR | P.BLOCK_FLAG_AD_ERROR_CH1)
            h.feed_block(block, samples, 0)
            t += 10_000
        self.assertFalse(h.q["ch0"].faulted)
        self.assertTrue(h.q["ch1"].faulted)

    def test_near_but_inside_full_scale_is_good(self):
        block, samples = make_block(0, 0, [(1, ok_code(0.97 * C.AD_FULL_SCALE_V))], [1600])
        self.assertEqual(F.block_ad_verdicts(block, [s.volts for s in samples]), [(False, "")])

    def test_pt_range(self):
        # The station's PX309-1KG5V is 0..5 V: 0 V (0 psig) is valid, so no
        # floor; above 5.2 V is out of range.
        v = F.block_pt_verdicts([0, 1600, 4000, None], idle=True)
        self.assertEqual(v, [(False, ""), (False, ""), (True, "above_ceiling"), (None, "")])
        self.assertEqual(F.PT_FLOOR_COUNTS, 0.0)
        self.assertAlmostEqual(F.PT_CEIL_COUNTS, 3952.0)

    def test_pt_noise_floating_input_vs_connected_and_ramp(self):
        rng = random.Random(3)
        floating = [int(1350 + rng.uniform(-70, 70)) for _ in range(24)]      # the bench: 1284-1419
        connected = [int(round(1600 + rng.gauss(0, 3))) for _ in range(24)]
        ramp = [int(round(1600 - 40 * i + rng.gauss(0, 2))) for i in range(24)]   # fast vent, ~1000 counts/block
        self.assertGreater(F.block_noise_std(floating), F.PT_NOISE_STD_COUNTS)
        self.assertLess(F.block_noise_std(connected), F.PT_NOISE_STD_COUNTS)
        self.assertLess(F.block_noise_std(ramp), F.PT_NOISE_STD_COUNTS)
        self.assertTrue(all(b for b, _ in F.block_pt_verdicts(floating, idle=True)))
        # In a fire noise gives no verdict (a rough chamber PT is not a fault).
        self.assertTrue(all(b is None for b, _ in F.block_pt_verdicts(floating, idle=False)))
        self.assertFalse(any(b for b, _ in F.block_pt_verdicts(connected, idle=True)))

    def test_pt_needs_zero(self):
        cfg = C.default_calibration()
        # A file PT calibration (not applied now) for a 0.5-4.5 V PT still gets checked.
        C.set_manual_linear(cfg, "iadc", 0.5618, 0.0)     # the bench file: 0 psi at 0 counts
        self.assertTrue(F.pt_needs_zero(C.Calibration(cfg).iadc_file))
        C.set_manual_linear(cfg, "iadc", 0.5618, -0.5618 * 380)
        self.assertFalse(F.pt_needs_zero(C.Calibration(cfg).iadc_file))
        C.set_manual_linear(cfg, "iadc", 0.5618, -50.0)    # 0.5 V reads 163 psi
        self.assertTrue(F.pt_needs_zero(C.Calibration(cfg).iadc_file))
        # The station's PT calibration (applied for now) needs no zero.
        self.assertFalse(F.pt_needs_zero(C.Calibration(None).iadc))
        self.assertFalse(F.pt_needs_zero(C.Calibration(cfg).iadc))
        self.assertAlmostEqual(C.Calibration(None).iadc(1000), 200.0 * 1000 * C.PT_V_PER_COUNT)


class Health(unittest.TestCase):
    def feed(self, h, seconds, ch1_code=None, ch0_code=None, iadc=1600, state=0, t0=0, flags=None):
        """Blocks of 24 alternating ch0/ch1 conversions at 1 kHz."""
        events = []
        t = t0
        seq = 0
        while t < t0 + seconds * 1e6:
            conv = [(i & 1, (ch1_code if i & 1 else ch0_code)) for i in range(24)]
            conv = [(c, ok_code() if k is None else k) for c, k in conv]
            err = any(k in (0, 0xFFFFFF) for _, k in conv)
            fl = (P.BLOCK_FLAG_AD_ERROR if err else 0) if flags is None else flags
            pt = iadc if isinstance(iadc, list) else [iadc] * 24
            block, samples = make_block(seq, int(t), conv, pt, flags=fl)
            events += h.feed_block(block, samples, state)[2]
            t += 24_000
            seq += 1
        return events, t

    def test_bench_ch1_pinned_with_err_faults_only_ch1(self):
        h = F.SensorHealth()
        events, t = self.feed(h, 0.4, ch1_code=0)
        self.assertEqual(events, [])
        events, t = self.feed(h, 0.3, ch1_code=0, t0=t)
        self.assertEqual([(e.channel, e.kind, e.reason) for e in events], [("ch1", "start", "railed")])
        self.assertIn("1000 kg load cell (ch1): FAULT", events[0].text)
        self.assertTrue(h.faulted("ch1"))
        self.assertFalse(h.faulted("ch0"))
        self.assertFalse(h.faulted("pt"))
        self.assertEqual(h.snapshot()["ch1"], {"fault": True, "reason": "railed"})
        events, t = self.feed(h, 0.9, t0=t)
        self.assertEqual(events, [])
        events, t = self.feed(h, 0.2, t0=t)
        self.assertEqual([(e.channel, e.kind) for e in events], [("ch1", "end")])

    def test_a_short_break_is_counted_without_a_fault(self):
        h = F.SensorHealth()
        events, t = self.feed(h, 1.5)
        self.assertEqual((events, h.breaks), ([], {"ch0": 0, "ch1": 0}))
        events, t = self.feed(h, 0.05, ch1_code=0, t0=t)
        self.assertEqual([(e.channel, e.kind, e.reason) for e in events], [("ch1", "break", "railed")])
        self.assertIn("check the lead", events[0].text)
        self.assertFalse(h.faulted("ch1"))
        # Contact bounce within a second of it is the same break.
        _, t = self.feed(h, 0.3, t0=t)
        events, t = self.feed(h, 0.05, ch1_code=0, t0=t)
        self.assertEqual((events, h.breaks), ([], {"ch0": 0, "ch1": 1}))
        _, t = self.feed(h, 1.5, t0=t)
        self.feed(h, 0.05, ch1_code=0, t0=t)
        self.assertEqual(h.breaks, {"ch0": 0, "ch1": 2})

    def test_a_cell_unplugged_from_the_start_is_no_break(self):
        h = F.SensorHealth()
        _, t = self.feed(h, 2.0, ch0_code=0xFFFFFF)
        self.feed(h, 2.0, t0=t)
        self.assertEqual(h.breaks, {"ch0": 0, "ch1": 0})

    def test_floating_pt_faults_while_idle(self):
        h = F.SensorHealth()
        rng = random.Random(1)
        events = []
        t = 0
        for _ in range(40):
            events += self.feed(h, 0.024, iadc=[int(1350 + rng.uniform(-70, 70)) for _ in range(24)], t0=t)[0]
            t += 24_000
        self.assertEqual([(e.channel, e.kind, e.reason) for e in events], [("pt", "start", "noisy")])
        self.assertFalse(h.faulted("ch1"))

    def test_pt_out_of_range_faults_in_any_state(self):
        # 0 V is a valid 0 psig on the 0..5 V PX309; over 5.2 V faults even in a fire.
        h = F.SensorHealth()
        events, _ = self.feed(h, 0.8, iadc=0, state=2)
        self.assertEqual(events, [])
        events, _ = self.feed(h, 0.8, iadc=4050, state=2, t0=1_000_000)
        self.assertEqual([(e.channel, e.reason) for e in events], [("pt", "above_ceiling")])


class WorkerFaults(unittest.TestCase):
    """The radio worker with a faulted channel: rows keep raw volts, calibrated
    columns stay empty, no kg goes to the GS, events are logged."""

    @classmethod
    def setUpClass(cls):
        try:
            import main  # noqa: F401
        except ImportError as e:  # pragma: no cover
            raise unittest.SkipTest(f"PyQt6 not installed: {e}")

    def setUp(self):
        import main
        self.dir = tempfile.TemporaryDirectory()
        d = Path(self.dir.name)
        cfg = C.default_calibration()
        C.set_manual_linear(cfg, "ch1", 158000.0, 0.0)
        C.set_manual_linear(cfg, "ch0", 7600.0, 0.0)
        C.set_manual_linear(cfg, "iadc", 0.5618, -0.5618 * 380)
        cal = d / "cal.json"
        C.save_file(cal, cfg) if hasattr(C, "save_file") else cal.write_text(__import__("json").dumps(cfg))
        self.w = main.RadioWorker(com_port="dummy", calibration_path=cal, data_dir=d / "Data")
        self.w._reload_calibration()
        self.status = []
        self.w.status.connect(self.status.append)

    def tearDown(self):
        self.dir.cleanup()

    def run_blocks(self, seconds, ch1_code=None, t0=0):
        batch = main_batch()
        t = t0
        seq = 0
        while t < t0 + seconds * 1e6:
            conv = [(i & 1, ok_code() if not (i & 1) or ch1_code is None else ch1_code) for i in range(24)]
            err = any(k in (0, 0xFFFFFF) for _, k in conv)
            block, samples = make_block(seq, int(t), conv, [1600] * 24, flags=P.BLOCK_FLAG_AD_ERROR if err else 0)
            self.w._handle_samples(samples, batch, block)
            t += 24_000
            seq += 1
        return batch, t

    def test_faulted_ch1_rows_keep_volts_and_drop_kg(self):
        batch, t = self.run_blocks(1.0, ch1_code=0)
        self.assertTrue(batch["faults"]["ch1"]["fault"])
        self.assertTrue(any("FAULT" in s for s in self.status))
        lines = [ln for _, ln, _ in list(self.w._recent)]
        cols = __import__("recording").CSV_COLUMNS
        rows = [dict(zip(cols, ln.rstrip("\n").split(","))) for ln in lines]
        ch1_rows = [r for r in rows if r["ad_channel"] == "1"]
        self.assertTrue(ch1_rows)
        for r in ch1_rows:
            self.assertAlmostEqual(float(r["ch1_v"]), RAIL_CODE_V, places=7)   # raw volts recorded
            self.assertEqual(r["kg1000_kg"], "")                               # never 4075 kg
            self.assertEqual(r["load_kg"], "")
            self.assertNotEqual(r["pressure_psi"], "")                         # the PT is unaffected
        self.assertTrue(all(r["kg50_kg"] != "" for r in rows[200:] if r["ad_channel"] == "0"))
        # Recovery after 1 s clean.
        batch, _ = self.run_blocks(1.2, t0=t)
        self.assertFalse(batch["faults"]["ch1"]["fault"])
        self.assertTrue(any("fault cleared" in s for s in self.status))
        self.assertTrue(math.isfinite(batch["load_kg"][-1]))


    def test_sd_launch_file_of_a_faulted_ch1(self):
        """The GS SD export of rows written while ch1 was in fault: no
        kg1000_v / load_kg rows for them (never 4075 kg), the PT rows stay."""
        import gs_sd_export as X
        import recording as R
        self.run_blocks(1.0, ch1_code=0)
        d = Path(self.dir.name)
        src = d / "launch.csv"
        lines = [ln for _, ln, _ in list(self.w._recent)]
        with_net = [ln.replace(",local,", ",network,") for ln in lines]
        src.write_text(R.CSV_HEADER_LINE + "".join(with_net))
        out = X.export(src, out_dir=d / "gs")
        body = [ln for ln in out.read_text().splitlines() if not ln.startswith("#")][1:]
        sensors = {ln.split(",")[2] for ln in body}
        faulted_from = 600_000                        # qualified after ~0.5 s
        late = [ln for ln in body if int(ln.split(",")[10]) > faulted_from]
        self.assertFalse(any(",kg1000_v," in ln or ",load_kg," in ln for ln in late))
        self.assertTrue(any(",tank_pressure_v," in ln for ln in late))
        self.assertIn("kg50_v", sensors)
        self.assertFalse(any(",kg1000_v," in ln and float(ln.split(",")[3]) > 1500 for ln in body))

    def test_live_samples_for_a_faulted_ch1_and_pt(self):
        import gs_link as G

        class StubGs:
            kg50_absent = kg1000_absent = pressure_absent = False
            max_late_ms = 30_000.0

            def __init__(self):
                self.queued = []
                self.latest_ms = None
                gs_ref = self

                class Clock:
                    valid = True
                    offset_ms = 0.0

                    def host_ms(self):
                        return 0.0

                    def settled(self, s):
                        return True

                    def now_ms(self):  # the station's time: ~100 ms after the newest sample, as on the bench
                        return None if gs_ref.latest_ms is None else gs_ref.latest_ms + 100.0
                self.clock = Clock()

            def queue_samples(self, samples):
                self.queued += samples
        gs = self.w._gs = StubGs()
        orig = L.block_samples

        def synced(block, tmap, host):
            out = orig(block, tmap, host)
            for x in out:
                x.synced = True
            if out:
                gs.latest_ms = max(x.utc_us for x in out) / 1000.0
            return out
        L.block_samples = synced
        try:
            _, t = self.run_blocks(0.3, ch1_code=0)          # railed, not yet qualified
            self.assertFalse(gs.kg1000_absent)
            early = [G.GsClient._sample_json(x) for x in gs.queued]
            self.assertTrue(early and all("kg1000" not in d and "load_kg" not in d for d in early))
            self.assertTrue(all("tank_psi" in d and "kg50" in d for d in early[5:]))   # the rest still goes
            # A railed 1000 kg reading sends no raw volts either (the station
            # calibrates any raw value); the healthy channels' raw volts go.
            raw = [G.GsClient._sample_json(x, raw=True) for x in gs.queued]
            self.assertTrue(all("kg1000_v" not in d for d in raw))
            self.assertTrue(all("pt_v" in d and "kg50_v" in d for d in raw[5:]))
            gs.queued.clear()
            self.run_blocks(1.0, ch1_code=0, t0=t)
            self.assertTrue(gs.kg1000_absent)
            last = gs.queued[-1]
            self.assertEqual(last.absent(), (False, True, False))
            self.assertEqual(set(G.GsClient._sample_json(last)), {"utc_ms", "kg50", "tank_psi"})
            self.assertEqual(set(G.GsClient._sample_json(last, raw=True)),
                             {"utc_ms", "kg50", "tank_psi", "kg50_v", "pt_v"})
        finally:
            L.block_samples = orig

    # A burn fired by the station: the board stays Idle, the chamber is rough.
    BURN_T0_S = 5.0

    def run_burn(self, seconds, rms_psi, t0=0, station=True, now_ms=None, center=2240):
        """Blocks of rough pressure (590 psig is ~2240 counts) while the board
        is Idle; returns the live samples queued for the station."""
        import random

        class Clock:
            valid, offset_ms = True, 0.0

            def host_ms(self):
                return 0.0

            def now_ms(self):
                return clock_now[0]

        class StubGs:
            kg50_absent = kg1000_absent = pressure_absent = False
            max_late_ms = 30_000.0
            clock = Clock()
            queued = []

            def queue_samples(self, samples):
                self.queued = self.queued + samples
        clock_now = [None]
        gs = self.w._gs = StubGs()
        self.w._gs_t0_net_ms = self.BURN_T0_S * 1000.0 if station else None
        rng = random.Random(7)
        counts = rms_psi / C.STATION_PT_PSI_PER_V / C.PT_V_PER_COUNT
        t, seq = t0, 0
        while t < t0 + seconds * 1e6:
            pt = [int(round(rng.gauss(center, counts))) for _ in range(24)]
            block, samples = make_block(seq, int(t), [(i & 1, ok_code()) for i in range(24)], pt)
            for x in samples:
                x.utc_us, x.synced = x.board_us, True
            clock_now[0] = max(x.utc_us for x in samples) / 1000.0 + 100.0 if now_ms is None else now_ms(t)
            self.w._handle_samples(samples, main_batch(), block)
            t += 24_000
            seq += 1
        return gs.queued, t

    def assert_all_pressure(self, queued):
        import gs_link as G
        self.assertGreater(len(queued), 100)
        sent = [G.GsClient._sample_json(x, raw=True) for x in queued]
        self.assertTrue(all("pt_v" in d for d in sent))
        self.assertTrue(all(x.pressure_psi is not None and math.isfinite(x.pressure_psi) for x in queued))
        self.assertFalse(any(x.pressure_absent for x in queued))

    def test_a_rough_burn_fired_by_the_station_loses_no_pressure(self):
        for rms in (4, 10, 50):
            with self.subTest(rms_psi=rms):
                self.setUp()
                queued, _ = self.run_burn(3.0, rms, t0=5_000_000)
                self.assert_all_pressure(queued)
                self.assertFalse(self.w._health.faulted("pt"))
                cols = __import__("recording").CSV_COLUMNS
                rows = [dict(zip(cols, ln.rstrip("\n").split(","))) for _, ln, _ in list(self.w._recent)]
                self.assertTrue(rows and all(r["pressure_psi"] != "" for r in rows))

    def test_a_noise_fault_before_the_countdown_does_not_hide_the_burn(self):
        self.run_burn(1.0, 20, station=False)
        self.assertTrue(self.w._health.faulted("pt"))
        queued, _ = self.run_burn(3.0, 10, t0=5_000_000)
        self.assert_all_pressure(queued)
        self.assertTrue(self.w._health.faulted("pt"))        # the warning stays

    def test_losing_the_station_in_the_countdown_keeps_the_window(self):
        # No station time any more: the samples' own time and the last T0 do.
        queued, _ = self.run_burn(5.0, 10, t0=3_000_000, now_ms=lambda t: None)
        self.assertEqual(queued, [x for x in queued if not x.pressure_absent])
        self.assertFalse(self.w._health.faulted("pt"))
        self.assertTrue(F.in_burn_window(self.w._gs_t0_net_ms, None, 8_000.0))

    def test_an_open_input_outside_the_window_is_still_no_sensor(self):
        queued, t = self.run_burn(1.0, 20, t0=26_000_000, center=1350)   # T+21 s
        self.assertTrue(self.w._health.faulted("pt"))
        self.assertTrue(queued[-1].pressure_absent and queued[-1].pt_v is None)

    def test_out_of_range_pressure_is_withheld_in_the_window_too(self):
        queued, _ = self.run_burn(1.0, 0, t0=5_000_000, center=4090)
        self.assertTrue(self.w._health.faulted("pt"))
        self.assertTrue(all(x.pt_v is None for x in queued))

    def test_without_any_t0_the_thrust_opens_the_window(self):
        self.run_burn(1.0, 20, station=False)                # rough before: a fault, held back
        self.assertTrue(self.w._health.withheld("pt"))
        kg = {"now": 0.0}
        real = self.w._cal.ch1
        self.w._cal.ch1 = type("Cell", (), {"valid": True, "__call__": lambda _s, v: kg["now"]})()
        _, t = self.run_burn(1.0, 4, t0=2_000_000, station=False)
        kg["now"] = 300.0                                    # ignition
        _, t = self.run_burn(1.0, 10, t0=t, station=False)
        self.assertTrue(self.w._thrust_step.burning(t))
        queued, _ = self.run_burn(2.0, 10, t0=t, station=False)
        self.assert_all_pressure(queued)
        self.w._cal.ch1 = real

    def test_thrust_step(self):
        def feed(kg, seconds, t0=0, w=None):
            w = w or F.ThrustStep()
            n = int(seconds * 300)
            for i in range(n):
                w.feed(t0 + int(i * 1e6 / 300), kg(i / 300))
            return w, t0 + int(seconds * 1e6)
        w, t = feed(lambda x: 0.0 if x < 2 else min(300.0, 3000 * (x - 2)), 3)
        self.assertTrue(w.burning(t) and w.burning(t + 15_000_000))
        self.assertFalse(w.burning(t + 25_000_000))
        self.assertFalse(w.burning(None))
        for name, kg in (("jack, 600 kg in 10 s", lambda x: 60 * x),
                         ("a 20 kg weight put on", lambda x: 20.0 * (x > 2)),
                         ("burnout", lambda x: 300.0 * (x < 2)),
                         ("single wild readings", lambda x: 5000.0 * (int(x * 300) % 100 == 0))):
            with self.subTest(name):
                w, t = feed(kg, 10)
                self.assertFalse(w.burning(t))
        w, t = feed(lambda x: 300.0, 1, t0=0, w=feed(lambda x: 0.0, 1, t0=50_000_000)[0])
        self.assertFalse(w.burning(t))                       # the board restarted in between

    def test_burn_window_edges(self):
        w = F.in_burn_window
        self.assertFalse(w(None, 0.0))
        self.assertFalse(w(100_000.0, None))
        self.assertTrue(w(100_000.0, 40_000.0) and w(100_000.0, 120_000.0))
        self.assertFalse(w(100_000.0, 39_999.0) or w(100_000.0, 120_001.0))


def main_batch():
    import main
    return main._new_batch()


if __name__ == "__main__":
    unittest.main()
