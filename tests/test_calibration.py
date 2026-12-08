"""Calibration model: migration, fits, tare, capture checks, saving."""
import copy
import json
import math
import random
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import calibration as C  # noqa: E402

COMMITTED = ROOT / "ui" / "UI" / "loadcell_calibration.json"


def old_loader_kg(data: dict, raw: float) -> float:
    """What the version-1 main.py computed for ch1 (load_calibration + _calibrate_channels)."""
    fit = data.get("ch1_fit", {})
    zero = data.get("ch1_zero_raw")
    if fit.get("type") == "poly2":
        a, b, c = fit["a"], fit["b"], fit["c"]
        x = raw - zero if zero is not None else raw
        return a * x * x + b * x + c
    m, b = data["ch1"]["m"], data["ch1"]["b"]
    return m * (raw - zero) if zero is not None else m * raw + b


def old_loader_iadc(data: dict, raw: float) -> float:
    m, b, z = data["iadc"]["m"], data["iadc"]["b"], data.get("iadc_zero_raw")
    return m * (raw - z) if z is not None else m * raw + b


class Migration(unittest.TestCase):
    def test_committed_file_is_lossless(self):
        old = json.loads(COMMITTED.read_text())
        cfg = C.migrate(old)
        self.assertEqual(cfg["version"], 2)
        self.assertEqual(cfg["revision"], 0)
        ch1 = cfg["extra_channels"]["ch1"]
        self.assertEqual(ch1["zero_raw"], old["ch1_zero_raw"])
        # the 0 kg point became the tare; the other six stay as points
        self.assertEqual(len(ch1["points"]), len(old["points_ch1"]) - 1)
        self.assertEqual(C.fit_mode_of(ch1), "linear_zero")
        cal = C.Calibration(cfg)
        for raw in (-0.0002, -0.000124957511915, 0.0, 0.0004, 0.002):
            self.assertAlmostEqual(cal.ch1(raw), old_loader_kg(old, raw), places=6)
            self.assertAlmostEqual(C.evaluate(ch1, raw), old_loader_kg(old, raw), places=6)
        for raw in (0, 178, 356, 4000):
            self.assertAlmostEqual(cal.iadc_file(raw), old_loader_iadc(old, raw), places=9)
        # legacy mirrors are still there for older tools
        self.assertEqual(cfg["ch1"]["m"], old["ch1"]["m"])
        self.assertEqual(cfg["ch1_zero_raw"], old["ch1_zero_raw"])
        self.assertEqual(len(cfg["points_iadc"]), 2)  # 0 psi point folded into iadc_zero_raw
        self.assertFalse(cal.ch0.valid)

    def test_working_copy_variants(self):
        # poly2 with a zero (old calibration GUI), iadc points keyed by kg, no version
        old = {
            "ch1": {"m": 150000.0, "b": 15.0},
            "ch1_zero_raw": -1e-4,
            "ch1_fit": {"type": "poly2", "a": 2.0e7, "b": 151000.0, "c": 0.0, "x0": -1e-4},
            "points_ch1": [{"kg": 0.0, "ch1_raw": -1e-4}, {"kg": 50.0, "ch1_raw": 2.3e-4}],
            "points_iadc": [{"kg": 100.0, "iadc_raw": 180}],
            "iadc": {"m": 0.55, "b": 1.0},
        }
        cfg = C.migrate(old)
        ch1 = cfg["extra_channels"]["ch1"]
        self.assertEqual(C.fit_mode_of(ch1), "parabolic_zero")
        for raw in (-1e-4, 0.0, 3e-4, 1e-3):
            self.assertAlmostEqual(C.evaluate(ch1, raw), old_loader_kg(old, raw), places=6)
        self.assertEqual(cfg["extra_channels"]["iadc"]["points"], [{"expected": 100.0, "raw": 180.0}])
        self.assertAlmostEqual(C.Calibration(cfg).iadc_file(200), old_loader_iadc(old, 200))
        # free poly2 without zero, and a file that is already version 2 round-trips
        old2 = {"ch1": {"m": 1.0, "b": 0.0}, "ch1_fit": {"type": "poly2", "a": 3.0, "b": 2.0, "c": 1.0}}
        cfg2 = C.migrate(old2)
        self.assertAlmostEqual(C.evaluate(cfg2["extra_channels"]["ch1"], 2.0), 3 * 4 + 2 * 2 + 1)
        again = C.migrate(json.loads(json.dumps(cfg)))
        self.assertEqual(again["extra_channels"], cfg["extra_channels"])

    def test_empty_and_garbage(self):
        cfg = C.migrate({})
        self.assertEqual(cfg["extra_channels"], {})
        self.assertFalse(C.Calibration(cfg).loaded)
        self.assertTrue(math.isnan(C.Calibration(cfg).ch1(0.1)))
        self.assertEqual(C.migrate(None)["version"], 2)


class Fits(unittest.TestCase):
    def cfg_with(self, pts, zero=None, key="ch1"):
        cfg = C.default_calibration()
        ch = C.channel(cfg, key)
        ch["points"] = [{"expected": e, "raw": r} for r, e in pts]
        ch["zero_raw"] = zero
        return cfg

    def test_known_polynomials_recover_coefficients(self):
        xs = [1e-4 * i for i in range(1, 9)]
        for degree, coeffs in ((1, [1.5e5, 3.0]), (2, [4e7, 1.5e5, 3.0]), (3, [2e11, 4e7, 1.5e5, 3.0]),
                               (4, [1e15, 2e11, 4e7, 1.5e5, 3.0])):
            ys = [C._polyval(coeffs, x) for x in xs]
            got = C.polyfit(xs, ys, degree)
            for g, w in zip(got, coeffs):
                self.assertAlmostEqual(g / w, 1.0, places=6, msg=(degree, got))

    def test_through_zero_fit_and_tare(self):
        z = -1.2e-4
        m = 154745.0
        pts = [(z + kg / m, kg) for kg in (20, 40, 60, 80)]
        cfg = self.cfg_with(pts, zero=z)
        self.assertEqual(C.refit_channel(cfg, "ch1", "linear_zero"), "linear_zero")
        ch = cfg["extra_channels"]["ch1"]
        self.assertAlmostEqual(ch["linear"]["m"] / m, 1.0, places=9)
        self.assertAlmostEqual(C.evaluate(ch, z), 0.0, places=9)
        self.assertAlmostEqual(C.evaluate(ch, z + 50 / m), 50.0, places=6)
        # a free linear fit is tared too: f(raw) - f(zero_raw)
        pts2 = [(r, kg + 5.0) for r, kg in pts]  # offset the expected values; zero still reads 0
        cfg2 = self.cfg_with(pts2, zero=None)
        C.refit_channel(cfg2, "ch1", "linear")
        C.channel(cfg2, "ch1")["zero_raw"] = z
        self.assertAlmostEqual(C.evaluate(cfg2["extra_channels"]["ch1"], z), 0.0, places=9)
        self.assertAlmostEqual(C.evaluate(cfg2["extra_channels"]["ch1"], z + 40 / m), 40.0, places=6)

    def test_aic_picks_linear_for_linear_data(self):
        m = 154745.0
        exact = [(1e-4 + kg / m, float(kg)) for kg in range(10, 130, 10)]
        self.assertEqual(C.refit_channel(self.cfg_with(exact), "ch1", "best"), "linear")
        self.assertEqual(C.refit_channel(self.cfg_with(exact, zero=1e-4), "ch1", "best"), "linear_zero")
        # Noisy linear data (plain AIC, as the GS: small samples can still overfit, so a fixed seed).
        rng = random.Random(0)
        pts = [(1e-4 + kg / m + rng.gauss(0, 2e-7), float(kg)) for kg in range(10, 130, 10)]
        cfg = self.cfg_with(pts)
        self.assertEqual(C.refit_channel(cfg, "ch1", "best"), "linear")
        cfg_z = self.cfg_with(pts, zero=1e-4 + rng.gauss(0, 2e-7))
        self.assertEqual(C.refit_channel(cfg_z, "ch1", "best"), "linear_zero")
        rng = random.Random(1)
        # clearly curved data picks a curved fit
        curved = [(x, 1e5 * x + 4e8 * x * x) for x in [1e-4 * i for i in range(1, 9)]]
        cfg_c = self.cfg_with([(x, y + rng.gauss(0, 0.01)) for x, y in curved])
        self.assertNotIn(C.refit_channel(cfg_c, "ch1", "best"), ("linear", "linear_zero"))
        exact_curve = self.cfg_with(curved)
        self.assertEqual(C.refit_channel(exact_curve, "ch1", "best"), "parabolic")

    def test_mode_availability(self):
        cfg = self.cfg_with([(1.0, 10.0)])
        with self.assertRaises(ValueError):
            C.refit_channel(cfg, "ch1", "best")  # one point
        cfg = self.cfg_with([(1.0, 10.0), (2.0, 20.0)])
        with self.assertRaises(ValueError):
            C.refit_channel(cfg, "ch1", "cubic")
        with self.assertRaises(ValueError):
            C.refit_channel(cfg, "ch1", "linear_zero")  # no zero
        self.assertEqual(C.refit_channel(cfg, "ch1", "linear"), "linear")
        cands = {c.mode for c in C.fit_candidates([(0, 0), (1, 1), (2, 4), (3, 9), (4, 16)], 0.0)}
        self.assertEqual(cands, set(C.FIT_MODES) - {"best"})

    def test_residuals_and_step_warnings(self):
        z = 0.0
        pts = [(kg * 1e-5, kg) for kg in (10, 20, 30)] + [(45e-5, 40.0)]
        cfg = self.cfg_with(pts, zero=z)
        C.refit_channel(cfg, "ch1", "linear_zero")
        res = C.residuals(cfg["extra_channels"]["ch1"])
        self.assertTrue(res[0].is_zero)
        self.assertEqual(len(res), 5)
        self.assertGreater(abs(res[-1].residual), abs(res[1].residual))
        warn = C.step_consistency_warnings([(r, e) for r, e in pts] + [(z, 0.0)])
        self.assertTrue(any("30.000 → 40.000" in w for w in warn), warn)
        self.assertEqual(C.step_consistency_warnings([(kg * 1e-5, kg) for kg in (0, 10, 20, 30)]), [])


class Editing(unittest.TestCase):
    def test_preserve_regression_shifts_points(self):
        cfg = C.default_calibration()
        C.set_zero_raw(cfg, "ch1", 1.0e-4, False)
        C.upsert_point(cfg, "ch1", 50.0, 4.0e-4)
        C.refit_channel(cfg, "ch1", "linear_zero")
        before = C.evaluate(cfg["extra_channels"]["ch1"], 4.0e-4)
        C.set_zero_raw(cfg, "ch1", 1.5e-4, True)
        self.assertAlmostEqual(cfg["extra_channels"]["ch1"]["points"][0]["raw"], 4.5e-4)
        C.refit_channel(cfg, "ch1", "linear_zero")
        self.assertAlmostEqual(C.evaluate(cfg["extra_channels"]["ch1"], 4.5e-4), before, places=6)
        # without preserve the points stay put
        C.set_zero_raw(cfg, "ch1", 2.0e-4, False)
        self.assertAlmostEqual(cfg["extra_channels"]["ch1"]["points"][0]["raw"], 4.5e-4)

    def test_sequence_new_replaces_and_reuse_replaces_point(self):
        cfg = C.default_calibration()
        C.upsert_point(cfg, "ch1", 10.0, 1.0)
        C.upsert_point(cfg, "ch1", 20.0, 2.0)
        C.apply_sequence_capture(cfg, "ch1", C.SEQUENCE_ZERO, 0.0, 0.1, replace_existing=True)
        ch = cfg["extra_channels"]["ch1"]
        self.assertEqual(ch["points"], [])
        self.assertEqual(ch["zero_raw"], 0.1)
        C.apply_sequence_capture(cfg, "ch1", C.SEQUENCE_POINT, 10.0, 1.1, False)
        C.apply_sequence_capture(cfg, "ch1", C.SEQUENCE_POINT, 10.0 + 1e-7, 1.2, False)
        self.assertEqual(cfg["extra_channels"]["ch1"]["points"], [{"expected": 10.0, "raw": 1.2}])
        with self.assertRaises(ValueError):
            C.apply_sequence_capture(cfg, "ch1", C.SEQUENCE_POINT, 0.0, 1.0, False)
        # high to low: first point replaces, finish at zero keeps the points
        C.apply_sequence_capture(cfg, "ch1", C.SEQUENCE_POINT, 100.0, 9.0, True)
        C.apply_sequence_capture(cfg, "ch1", C.SEQUENCE_POINT, 50.0, 5.0, False)
        C.apply_sequence_capture(cfg, "ch1", C.SEQUENCE_ZERO, 0.0, 0.2, False)
        ch = cfg["extra_channels"]["ch1"]
        self.assertEqual([p["expected"] for p in ch["points"]], [100.0, 50.0])
        self.assertEqual(ch["zero_raw"], 0.2)


class Capture(unittest.TestCase):
    def setUp(self):
        self.g = C.capture_guard("ch1")
        self.rng = random.Random(4)

    def quiet(self, n=200, center=3e-4, sigma=1e-6):
        return [center + self.rng.gauss(0, sigma) for _ in range(n)]

    def test_quiet_capture_passes(self):
        s = C.summarize_capture(self.quiet(), self.g)
        self.assertAlmostEqual(s.mean, 3e-4, delta=5e-7)
        self.assertEqual(s.total, 200)
        self.assertLess(s.used, 200)  # trimmed

    def test_rail_rejected(self):
        v = self.quiet()
        v[50] = 0.0258
        with self.assertRaisesRegex(C.CaptureError, "rail"):
            C.summarize_capture(v, self.g)
        g = C.capture_guard("iadc")
        with self.assertRaisesRegex(C.CaptureError, "rail"):
            C.summarize_capture([1000.0] * 50 + [4095.0], g)
        with self.assertRaisesRegex(C.CaptureError, "rail"):
            C.summarize_capture([0.0] + [1000.0] * 50, g)

    def test_outliers_rejected_over_10_percent(self):
        v = self.quiet()
        for i in range(0, 200, 8):  # 25 spikes = 12.5%
            v[i] += 5e-5
        with self.assertRaisesRegex(C.CaptureError, "outliers"):
            C.summarize_capture(v, self.g)
        v = self.quiet()
        for i in range(0, 200, 40):  # 5 spikes are simply dropped
            v[i] += 5e-5
        s = C.summarize_capture(v, self.g)
        self.assertGreaterEqual(s.rejected, 5)  # the spikes plus a few gaussian tails past 3.5 MAD
        self.assertLessEqual(s.rejected, 20)
        self.assertAlmostEqual(s.mean, 3e-4, delta=5e-7)

    def test_noisy_rejected(self):
        with self.assertRaisesRegex(C.CaptureError, "noisy"):
            C.summarize_capture(self.quiet(sigma=4e-5), self.g)

    def test_settling_rejected(self):
        v = [3e-4 + 1e-5 * i / 200 + self.rng.gauss(0, 5e-7) for i in range(200)]  # creeping 10 uV
        with self.assertRaisesRegex(C.CaptureError, "still moving"):
            C.summarize_capture(v, self.g)
        loose = C.capture_guard("ch1", max_settle=2e-5)
        C.summarize_capture(v, loose)

    def test_session_distinct_and_stall(self):
        t = [0.0]
        s = C.CaptureSession(3, clock=lambda: t[0])
        s.feed([((1, 0), 1.0), ((1, 0), 1.0), ((2, 0), 2.0)])
        self.assertEqual(s.values, [1.0, 2.0])
        t[0] = 1.9
        self.assertFalse(s.stalled())
        t[0] = 2.1
        self.assertTrue(s.stalled())
        s.feed([((3, 0), 3.0), ((4, 0), 4.0)])
        self.assertTrue(s.done)
        self.assertEqual(len(s.values), 3)


class Saving(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = Path(self.dir.name) / "loadcell_calibration.json"
        self.path.write_text(COMMITTED.read_text())

    def tearDown(self):
        self.dir.cleanup()

    def test_save_channel_revision_backup_and_scope(self):
        cfg = C.load_file(self.path)
        edited = json.loads(json.dumps(cfg))
        C.upsert_point(edited, "iadc", 300.0, 534.0)
        C.refit_channel(edited, "iadc", "linear_zero")
        C.upsert_point(edited, "ch1", 140.0, 0.0008)  # not the selected channel: must not be written
        saved = C.save_channel(self.path, edited, "iadc", cfg["revision"])
        self.assertEqual(saved["revision"], 1)
        on_disk = json.loads(self.path.read_text())
        self.assertEqual(on_disk["revision"], 1)
        self.assertEqual(len(on_disk["extra_channels"]["iadc"]["points"]), 3)
        self.assertEqual(len(on_disk["extra_channels"]["ch1"]["points"]), 6)
        self.assertEqual(len(on_disk["points_iadc"]), 3)  # legacy mirror updated
        backups = list((Path(self.dir.name) / "calibration_backups").glob("loadcell_calibration-*.json"))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_text(), COMMITTED.read_text())
        # a second editor still holding revision 0 is refused
        with self.assertRaises(C.StaleCalibration):
            C.save_channel(self.path, edited, "ch1", 0)
        self.assertEqual(json.loads(self.path.read_text())["revision"], 1)

    def test_railed_points_refused(self):
        cfg = C.load_file(self.path)
        C.upsert_point(cfg, "ch1", 900.0, 0.0256)
        with self.assertRaisesRegex(ValueError, "rail"):
            C.save_channel(self.path, cfg, "ch1", 0)

    def test_draft_round_trip(self):
        cfg = C.load_file(self.path)
        C.upsert_point(cfg, "ch1", 140.0, 0.0008)
        C.save_draft(self.path, {"calibration": cfg, "channel": "ch1", "fit_mode": "best", "base_revision": 0})
        d = C.load_draft(self.path)
        self.assertEqual(d["calibration"]["extra_channels"]["ch1"]["points"][-1]["expected"], 140.0)
        C.clear_draft(self.path)
        self.assertIsNone(C.load_draft(self.path))

    def test_save_to_new_file(self):
        p = Path(self.dir.name) / "new.json"
        cfg = C.default_calibration()
        C.set_manual_linear(cfg, "ch0", 1000.0, 0.0)
        C.save_channel(p, cfg, "ch0", 0)
        self.assertEqual(C.load_file(p)["extra_channels"]["ch0"]["linear"]["m"], 1000.0)



class Kg50Unloading(unittest.TestCase):
    """The 1000 kg reading counts KG50 unloading as the GS/DAQ do."""

    def test_negative_kg50_adds_positive_kg50_does_not(self):
        f = C.kg1000_with_kg50_unloading
        self.assertEqual(f(0.0, 38.5), 0.0)       # rocket + propellant on the hook
        self.assertEqual(f(0.0, -12.0), 12.0)     # thrust unloading the hook
        self.assertEqual(f(250.0, -41.0), 291.0)  # lifted: both cells carry thrust
        self.assertEqual(f(250.0, float("nan")), 250.0)  # KG50 uncalibrated
        self.assertTrue(C.math.isnan(f(float("nan"), -5.0)))

    def test_ch0_is_the_50_kg_cell(self):
        self.assertEqual(C.SENSOR_BY_CHANNEL["ch0"].id, "KG50")

    def test_a_50_kg_only_calibration_counts_as_loaded(self):
        cfg = C.default_calibration()
        C.set_manual_linear(cfg, "ch0", 7600.0, 0.0)
        cal = C.Calibration(cfg)
        self.assertTrue(cal.ch0.valid)
        self.assertFalse(cal.ch1.valid)
        self.assertTrue(cal.loaded)


class StationOwnedCalibration(unittest.TestCase):
    """The ground station owns the HTFP's calibration when it has one
    (htfp_kg1000 / htfp_kg50 / htfp_pt); the local file fills the rest."""

    LOCAL = {"version": 2, "revision": 3, "weights_kg": [], "extra_channels": {
        "ch1": {"linear": {"m": 100000.0, "b": 0.0}, "zero_raw": None, "points": [], "fit": None},
        "ch0": {"linear": {"m": 2000.0, "b": 0.0}, "zero_raw": None, "points": [], "fit": None}}}
    STATION = {"revision": 12, "channels": {
        "htfp_kg1000": {"linear": {"m": 150000.0, "b": 0.0}, "zero_raw": 0.0001, "points": [], "fit": None},
        "htfp_kg50": {"linear": {"m": None, "b": None}, "zero_raw": None, "points": [], "fit": None},
        "htfp_pt": {"fit": {"type": "poly2", "a": 1.0, "b": 200.0, "c": 0.0, "x0": 0.5}, "zero_raw": 0.5}}}

    def test_station_channels_win_and_the_rest_stay_local(self):
        cal = C.Calibration(self.LOCAL, self.STATION)
        self.assertEqual(cal.sources, {"ch1": "station", "ch0": "local", "iadc": "station"})
        self.assertEqual(cal.station_revision, 12)
        self.assertAlmostEqual(cal.ch1(0.0011), 150000.0 * 0.001)
        self.assertAlmostEqual(cal.ch0(0.001), 2.0)                       # no usable station fit: local
        counts = 1.5 / C.PT_V_PER_COUNT                                    # 1.5 V at the connector
        self.assertAlmostEqual(cal.iadc(counts), (1.0 + 200.0), places=6)  # x = 1 V past the zero
        self.assertTrue(cal.iadc.station_default)                          # no "needs a zero" prompt

    def test_without_the_station_it_is_the_local_file(self):
        for station in (None, {"revision": 4, "channels": {}}, {"revision": 4, "channels": "junk"}):
            cal = C.Calibration(self.LOCAL, station)
            self.assertEqual(set(cal.sources.values()), {"local"})
            self.assertIsNone(cal.station_revision)
            self.assertAlmostEqual(cal.ch1(0.001), 100.0)
            self.assertIsInstance(cal.iadc, C.StationPtEval)

    def test_a_station_calibration_alone_counts_as_loaded(self):
        cal = C.Calibration(None, self.STATION)
        self.assertTrue(cal.loaded)
        self.assertFalse(cal.ch0.valid)


class StationReZero(unittest.TestCase):
    """The station's Re-zero changes only zero_raw (and the revision): the
    HTFP moves to the new zero at once and never adds its own on top."""

    FIT = {"type": "poly2", "a": 2.0e6, "b": 150000.0, "c": 0.0, "x0": 0.0}

    def station(self, zero, rev):
        return {"revision": rev, "channels": {
            "htfp_kg1000": {"linear": {"m": None, "b": None}, "zero_raw": zero, "points": [], "fit": dict(self.FIT)}}}

    def test_a_re_zero_moves_only_the_zero(self):
        a, b = C.Calibration(None, self.station(0.0001, 4)), C.Calibration(None, self.station(0.0003, 5))
        base = lambda raw: self.FIT["a"] * raw * raw + self.FIT["b"] * raw   # noqa: E731
        for raw in (0.0, 0.0003, 0.002, 0.01):
            self.assertAlmostEqual(a.ch1(raw), base(raw) - base(0.0001), places=6)
            self.assertAlmostEqual(b.ch1(raw), base(raw) - base(0.0003), places=6)
        self.assertAlmostEqual(b.ch1(0.0003), 0.0)                     # the new zero reads 0
        self.assertEqual(b.station_revision, 5)

    def test_no_local_tare_on_top_of_the_station_zero(self):
        local = {"version": 2, "revision": 1, "weights_kg": [], "extra_channels": {
            "ch1": {"linear": {"m": 999.0, "b": 7.0}, "zero_raw": 0.005, "points": [], "fit": None}}}
        with_local = C.Calibration(local, self.station(0.0001, 4))
        alone = C.Calibration(None, self.station(0.0001, 4))
        for raw in (0.0, 0.002):
            self.assertEqual(with_local.ch1(raw), alone.ch1(raw))

    def test_the_log_says_what_changed(self):
        s4, s5 = self.station(0.0001, 4), self.station(0.0003, 5)
        self.assertEqual(C.station_changes(s4, s5), ["1000 kg re-zeroed (zero_raw 0.0001 -> 0.0003)"])
        refit = copy.deepcopy(s5)
        refit["channels"]["htfp_kg1000"]["fit"]["b"] = 151000.0
        self.assertEqual(C.station_changes(s5, refit), ["1000 kg fit changed"])
        self.assertEqual(C.station_changes(None, s4), ["1000 kg now station-owned"])
        self.assertEqual(C.station_changes(s4, None), ["1000 kg no longer station-owned (local calibration)"])
        removed = self.station(None, 6)                                # the zero removed (undo of a first zero)
        self.assertEqual(C.station_changes(s4, removed), ["1000 kg re-zeroed (zero_raw 0.0001 -> None)"])


if __name__ == "__main__":
    unittest.main()
