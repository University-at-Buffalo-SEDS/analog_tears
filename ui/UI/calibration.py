"""Load-cell / pressure calibration: data model, fits, capture checks and saving.

A port of the ground station's calibration routine (GroundStation26
backend/src/loadcell.rs + loadcell/{fit,update}.rs and the frontend's
calibration tab) without any temperature compensation. Qt-free so it can be
unit-tested and used by the radio worker.

File shape (version 2, the GS shape minus thermal):

    {"version": 2, "revision": n, "weights_kg": [...],
     "extra_channels": {"ch1"|"ch0"|"iadc": {
         "linear": {"m", "b"}, "zero_raw", "points": [{"expected", "raw"}],
         "fit": {"type", "a", "b", "c", "d", "e", "x0"}}},
     ...legacy mirrors: ch1, ch1_fit, ch1_zero_raw, points_ch1, iadc, iadc_fit,
        iadc_zero_raw, points_iadc}

Readings: ch1/ch0 are AD7193 pin volts (htfp_protocol.ad_code_to_volts, the
same scale the old firmware sent, so version-1 HTFP files need no rescale);
iadc is the STM32 12-bit count.

Evaluation (as the GS): base(raw) is the fit polynomial in x = raw - x0 (or
m*raw + b for a linear fit); the calibrated value is base(raw) - base(zero_raw),
so the zero capture is a tare, not a 0 kg point.
"""
from __future__ import annotations

import copy
import json
import math
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Optional, Sequence

CALIBRATION_VERSION = 2
ZERO_TOL = 1e-6
DEFAULT_CAPTURE_SAMPLES = 200
CAPTURE_STALL_S = 2.0

FIT_MODES = ["best", "linear", "linear_zero", "parabolic", "parabolic_zero",
             "cubic", "cubic_zero", "quartic", "quartic_zero"]
_DEGREE = {"linear": 1, "parabolic": 2, "cubic": 3, "quartic": 4}
_TYPE_FOR_DEGREE = {1: "linear", 2: "poly2", 3: "poly3", 4: "poly4"}
_DEGREE_FOR_TYPE = {"linear": 1, "poly2": 2, "poly3": 3, "poly4": 4}

# --- capture limits ---------------------------------------------------------
# AD7193 at gain 128 with a 3.3 V reference: +/-25.8 mV at the pins. A reading
# within 2% of full scale is treated as clipped.
AD_FULL_SCALE_V = 3.3 / 128.0
AD_RAIL_V = 0.98 * AD_FULL_SCALE_V
# The ground station's KG1000 limits translated by kg equivalent: its MAD limit
# 4.343 mV is ~2.4 kg and its settle limit 1 mV ~0.55 kg on the DAQ. The HTFP
# 1000 kg cell reads ~154745 kg/V, so 2.4 kg = 15.5 uV and 0.55 kg = 3.6 uV.
AD_MAX_MAD_V = 16e-6
AD_MAX_SETTLE_V = 4e-6
AD_OUTLIER_FLOOR_V = 1e-7
IADC_MAX_MAD = 8.0
IADC_MAX_SETTLE = 4.0
IADC_OUTLIER_FLOOR = 1.0
MAX_OUTLIER_FRACTION = 0.10
OUTLIER_SCALE = 3.5
TRIM_RATIO = 0.12
STEP_RATIO_LOW = 0.8
STEP_RATIO_HIGH = 1.25


@dataclass(frozen=True)
class Sensor:
    id: str
    label: str
    channel: str          # key in extra_channels
    unit: str             # reading unit: "V" or "raw"
    expected_unit: str    # "kg" or "psi"
    color: str
    ad_channel: Optional[int] = None  # AD7193 channel, None for the STM32 ADC


SENSORS = [
    Sensor("KG1000", "1000 kg load cell", "ch1", "V", "kg", "#22d3ee", 1),
    Sensor("IADC", "Tank pressure", "iadc", "raw", "psi", "#a78bfa", None),
    Sensor("KG50", "50 kg load cell", "ch0", "V", "kg", "#f59e0b", 0),
]
SENSOR_BY_CHANNEL = {s.channel: s for s in SENSORS}


@dataclass
class CaptureGuard:
    low: float
    high: float
    max_mad: float
    max_settle: float
    outlier_floor: float
    unit: str

    def railed(self, value: float) -> bool:
        return not math.isfinite(value) or value <= self.low or value >= self.high

    def fmt(self, v: float) -> str:
        return f"{v * 1e3:.5f} mV" if self.unit == "V" else f"{v:.1f}"

    def fmt_spread(self, v: float) -> str:
        return f"{v * 1e6:.2f} uV" if self.unit == "V" else f"{v:.2f}"


def capture_guard(channel: str, *, max_settle: Optional[float] = None) -> CaptureGuard:
    if channel == "iadc":
        g = CaptureGuard(0.0, 4095.0, IADC_MAX_MAD, IADC_MAX_SETTLE, IADC_OUTLIER_FLOOR, "raw")
    else:
        g = CaptureGuard(-AD_RAIL_V, AD_RAIL_V, AD_MAX_MAD_V, AD_MAX_SETTLE_V, AD_OUTLIER_FLOOR_V, "V")
    if max_settle is not None and max_settle > 0:
        g.max_settle = float(max_settle)
    return g


# ---------------------------------------------------------------------------
# File model and migration
# ---------------------------------------------------------------------------

def _num(v: Any) -> Optional[float]:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def empty_channel() -> dict:
    return {"linear": {"m": None, "b": None}, "zero_raw": None, "points": [], "fit": None}


def default_calibration() -> dict:
    return {"version": CALIBRATION_VERSION, "revision": 0, "weights_kg": [], "extra_channels": {}}


def _clean_fit(fit: Any) -> Optional[dict]:
    if not isinstance(fit, dict):
        return None
    out = {"type": fit.get("type") if isinstance(fit.get("type"), str) else None}
    for k in ("a", "b", "c", "d", "e", "x0"):
        out[k] = _num(fit.get(k))
    return out


def _clean_channel(ch: Any) -> dict:
    out = empty_channel()
    if not isinstance(ch, dict):
        return out
    lin = ch.get("linear") if isinstance(ch.get("linear"), dict) else {}
    out["linear"] = {"m": _num(lin.get("m")), "b": _num(lin.get("b"))}
    out["zero_raw"] = _num(ch.get("zero_raw"))
    pts = []
    for p in ch.get("points") or []:
        if isinstance(p, dict):
            e, r = _num(p.get("expected")), _num(p.get("raw"))
            if e is not None and r is not None:
                pts.append({"expected": e, "raw": r})
    out["points"] = pts
    out["fit"] = _clean_fit(ch.get("fit"))
    for k, v in ch.items():  # keep anything else a newer tool wrote
        if k not in out:
            out[k] = v
    return out


def _legacy_channel(data: dict, key: str) -> Optional[dict]:
    """Build a channel from the version-1 fields (`ch1`, `ch1_fit`, ...)."""
    raw_key = "ch1_raw" if key == "ch1" else "iadc_raw"
    lin = data.get(key)
    fit = data.get(f"{key}_fit")
    zero = _num(data.get(f"{key}_zero_raw"))
    pts_in = data.get(f"points_{key}") or []
    if not isinstance(lin, dict) and not isinstance(fit, dict) and zero is None and not pts_in:
        return None
    ch = empty_channel()
    if isinstance(lin, dict):
        ch["linear"] = {"m": _num(lin.get("m")), "b": _num(lin.get("b"))}
    ch["zero_raw"] = zero
    ch["fit"] = _clean_fit(fit)
    # The version-1 loader evaluated a polynomial in x = raw - zero_raw when a
    # zero was stored (ignoring x0): keep that by taking x0 = zero_raw.
    if ch["fit"] and ch["fit"]["type"] in ("poly2", "poly3", "poly4") and zero is not None:
        ch["fit"]["x0"] = zero
    for p in pts_in:
        if not isinstance(p, dict):
            continue
        e = _num(p.get("expected", p.get("kg")))
        r = _num(p.get(raw_key, p.get("raw")))
        if e is None or r is None:
            continue
        # The zero is the tare, not a point: drop the 0 kg point it came from.
        if abs(e) <= ZERO_TOL and zero is not None and abs(r - zero) <= 1e-12 + 1e-9 * abs(zero):
            continue
        ch["points"].append({"expected": e, "raw": r})
    return ch


def migrate(data: Any) -> dict:
    """Any calibration JSON this UI or its older tools wrote -> version 2."""
    if not isinstance(data, dict):
        data = {}
    out = copy.deepcopy(data)
    extra = out.get("extra_channels") if isinstance(out.get("extra_channels"), dict) else {}
    channels = {k: _clean_channel(v) for k, v in extra.items()}
    for key in ("ch1", "iadc"):
        if key not in channels:
            legacy = _legacy_channel(out, key)
            if legacy is not None:
                channels[key] = legacy
    # Drop the ground station's thermal/noise sections if a GS file is loaded.
    for k in ("thermal", "temperature_captures", "noise"):
        out.pop(k, None)
    out["extra_channels"] = channels
    out["version"] = CALIBRATION_VERSION
    try:
        out["revision"] = int(out.get("revision") or 0)
    except (TypeError, ValueError):
        out["revision"] = 0
    sync_legacy(out)
    update_weights(out)
    return out


def sync_legacy(cfg: dict) -> None:
    """Mirror ch1/iadc into the version-1 fields older tools read."""
    for key, raw_key in (("ch1", "ch1_raw"), ("iadc", "iadc_raw")):
        ch = cfg["extra_channels"].get(key)
        if ch is None:
            continue
        cfg[key] = {"m": ch["linear"].get("m"), "b": ch["linear"].get("b")}
        cfg[f"{key}_zero_raw"] = ch.get("zero_raw")
        cfg[f"{key}_fit"] = copy.deepcopy(ch.get("fit"))
        if key == "ch1":
            cfg["points_ch1"] = [{"kg": p["expected"], "ch1_raw": p["raw"]} for p in ch["points"]]
        else:
            cfg["points_iadc"] = [{"expected": p["expected"], "iadc_raw": p["raw"]} for p in ch["points"]]


def update_weights(cfg: dict) -> None:
    vals = set()
    for ch in cfg["extra_channels"].values():
        for p in ch.get("points", []):
            vals.add(round(float(p["expected"]), 9))
        if ch.get("zero_raw") is not None:
            vals.add(0.0)
    cfg["weights_kg"] = sorted(vals)


def load_file(path: str | Path) -> dict:
    p = Path(path)
    if not p.exists():
        return default_calibration()
    return migrate(json.loads(p.read_text()))


def channel(cfg: dict, key: str) -> dict:
    return cfg.setdefault("extra_channels", {}).setdefault(key, empty_channel())


def get_channel(cfg: Optional[dict], key: str) -> Optional[dict]:
    if not cfg:
        return None
    return cfg.get("extra_channels", {}).get(key)


# ---------------------------------------------------------------------------
# Evaluation
# ---------------------------------------------------------------------------

def _poly_coeffs(fit: Optional[dict]) -> Optional[tuple[list[float], float]]:
    """(coefficients highest power first, x0) for a polynomial fit, else None."""
    if not fit:
        return None
    deg = _DEGREE_FOR_TYPE.get(fit.get("type") or "")
    if not deg or deg == 1:
        return None
    names = ["a", "b", "c", "d", "e"][: deg + 1]
    if fit.get("a") is None or fit.get("b") is None:
        return None
    return [float(fit.get(n) or 0.0) for n in names], float(fit.get("x0") or 0.0)


def eval_base(ch: dict, raw: float) -> Optional[float]:
    poly = _poly_coeffs(ch.get("fit"))
    if poly is not None:
        coeffs, x0 = poly
        x = raw - x0
        acc = 0.0
        for c in coeffs:
            acc = acc * x + c
        return acc
    m = ch.get("linear", {}).get("m")
    if m is None:
        return None
    return m * raw + (ch["linear"].get("b") or 0.0)


def evaluate(ch: Optional[dict], raw: float) -> Optional[float]:
    """Calibrated value: base(raw) - base(zero_raw)."""
    if ch is None:
        return None
    base = eval_base(ch, raw)
    if base is None:
        return None
    z = ch.get("zero_raw")
    if z is not None:
        zb = eval_base(ch, z)
        if zb is not None:
            base -= zb
    return base


# HTFP PT front end (MainSheet): J4 PT_IN -> U2 TLV9101 buffer -> R5 3.9k /
# R6 6.2k divider -> STM32 PA0, 12-bit, 3.3 V. Volts at the PT connector:
PT_DIVIDER = (3.9 + 6.2) / 6.2
PT_V_PER_COUNT = 3.3 / 4095.0 * PT_DIVIDER


def pt_volts(counts: float) -> float:
    """PT output volts (at J4) from the STM32 ADC counts."""
    return counts * PT_V_PER_COUNT


# The station's chamber PT calibration, used for the HTFP PT for now
# (DAQ-Board daq_chamber_pressure.h: OMEGA PX309-1KG5V, 0..5 V = 0..1000 psig,
# psi = 200 * V, no offset). It needs no zero: 0 V is 0 psig.
STATION_PT_PSI_PER_V = 200.0
STATION_PT_NAME = "station PX309-1KG5V (200 psi/V)"


class StationPtEval:
    """counts -> psig with the station's PT calibration."""
    valid = True
    station_default = True
    name = STATION_PT_NAME

    def __call__(self, counts: float) -> float:
        return STATION_PT_PSI_PER_V * pt_volts(counts)


class ChannelEval:
    """Fast evaluator for the worker (coefficients and tare precomputed)."""

    def __init__(self, ch: Optional[dict]) -> None:
        self.valid = False
        self._coeffs: list[float] = []
        self._x0 = 0.0
        self._tare = 0.0
        if ch is None:
            return
        poly = _poly_coeffs(ch.get("fit"))
        if poly is not None:
            self._coeffs, self._x0 = poly
        else:
            m = ch.get("linear", {}).get("m")
            if m is None:
                return
            self._coeffs = [float(m), float(ch["linear"].get("b") or 0.0)]
            self._x0 = 0.0
        self.valid = True
        z = ch.get("zero_raw")
        if z is not None:
            self._tare = self._base(z)

    def _base(self, raw: float) -> float:
        x = raw - self._x0
        acc = 0.0
        for c in self._coeffs:
            acc = acc * x + c
        return acc

    def __call__(self, raw: float) -> float:
        if not self.valid:
            return math.nan
        return self._base(raw) - self._tare


def kg1000_with_kg50_unloading(kg1000: float, kg50: float) -> float:
    """The 1000 kg reading outside a fire window (no launch T0), where the GS
    definition reduces to kg1000 + max(0, -kg50). The live value with the
    pre-ignition KG50 reference is thrust_load.ThrustLoad.

    The rocket hangs from the 50 kg cell (ch0), and thrust fully unloads it
    before the 1000 kg cell (ch1) takes any load. So a negative KG50 reading
    is load the stand is carrying through thrust and counts positively toward
    the 1000 kg reading; a positive KG50 reading (the rocket and propellant on
    the hook) adds nothing. With KG50 uncalibrated, the 1000 kg cell alone.
    (The ground station's post-burn report additionally removes the
    propellant burned; that needs the whole burn and is not a live value.)"""
    if not math.isfinite(kg1000):
        return math.nan
    if not math.isfinite(kg50):
        return kg1000
    return kg1000 + max(0.0, -kg50)


# The ground station owns the HTFP's calibration when it has one
# (htfp-live-ingest.md; GET /api/ingest/live/HTFP/calibration): its channel
# for each HTFP channel, in the same shape. Raw units: the cells in AD7193 pin
# volts (as ch1/ch0 here), the PT in volts at the PT connector (pt_volts).
STATION_CHANNELS = {"ch1": "htfp_kg1000", "ch0": "htfp_kg50", "iadc": "htfp_pt"}


class StationChannelPtEval:
    """counts -> psig with the station's htfp_pt channel (on connector volts)."""

    # The station's calibration is the reference: no "needs a zero" prompt.
    station_default = True
    name = "station calibration"

    def __init__(self, ch: Optional[dict]) -> None:
        self._volts = ChannelEval(ch)
        self.valid = self._volts.valid

    def __call__(self, counts: float) -> float:
        return self._volts(pt_volts(counts))


def station_channel(station: Optional[dict], key: str) -> Optional[dict]:
    """The station's channel for an HTFP channel key (ch1/ch0/iadc), or None
    when the station has none (or it holds no usable fit)."""
    chans = (station or {}).get("channels")
    ch = chans.get(STATION_CHANNELS[key]) if isinstance(chans, dict) else None
    if not isinstance(ch, dict):
        return None
    ch = _clean_channel(ch)
    return ch if ChannelEval(ch).valid else None


# --- one calibration on both sides ------------------------------------------
# A load cell channel saved here is kept in the file under SYNC_KEY until the
# station has it too: {key: {"base": the station's channel the edit started
# from (None: none), "base_revision", "saved_at_ms"}}. The PT is not in it: its
# local points are not applied here either (StationPtEval), it is calibrated
# at the station.
SYNC_KEY = "pending_sync"
SYNCED = ("ch1", "ch0")
SEND, CONFIRMED, CONFLICT = "send", "confirmed", "conflict"
_FILE_LOCK = threading.RLock()      # the window saves, the worker marks as synced


def same_channel(a: Optional[dict], b: Optional[dict]) -> bool:
    """The same zero, points and curve. The station keeps single precision."""
    if a is None or b is None:
        return a is None and b is None
    near = lambda x, y, floor: abs(x - y) <= 1e-6 * max(abs(x), abs(y)) + floor  # noqa: E731
    za, zb = a.get("zero_raw"), b.get("zero_raw")
    if (za is None) != (zb is None) or (za is not None and not near(za, zb, 1e-12)):
        return False
    pa, pb = a.get("points") or [], b.get("points") or []
    if len(pa) != len(pb) or not all(near(p["raw"], q["raw"], 1e-12) and near(p["expected"], q["expected"], 1e-9)
                                     for p, q in zip(pa, pb)):
        return False
    ea, eb = ChannelEval(a), ChannelEval(b)
    if ea.valid != eb.valid:
        return False
    if not ea.valid:
        return True
    raws = [p["raw"] for p in pa] + [za or 0.0, (za or 0.0) + 1e-3, (za or 0.0) + 5e-3]
    return all(abs(ea(r) - eb(r)) <= 1e-3 + 1e-5 * abs(ea(r)) for r in raws)


def pending_sync(cfg: Optional[dict]) -> dict:
    d = (cfg or {}).get(SYNC_KEY)
    return {k: v for k, v in d.items() if k in SYNCED and isinstance(v, dict)} if isinstance(d, dict) else {}


def sync_state(cfg: Optional[dict], station: Optional[dict]) -> dict:
    """What each channel saved here still needs: SEND (the station has not
    changed it since), CONFIRMED (the station has the same) or CONFLICT
    (changed on both sides: the operator chooses)."""
    out = {}
    for key, entry in pending_sync(cfg).items():
        here = get_channel(cfg, key)
        if not ChannelEval(here).valid:
            continue
        there = station_channel(station, key)
        base = _clean_channel(entry["base"]) if isinstance(entry.get("base"), dict) else None
        out[key] = (CONFIRMED if same_channel(here, there) else SEND if same_channel(base, there) else CONFLICT)
    return out


def upload_channel(ch: dict) -> dict:
    """The channel as the station's upload takes it."""
    out = {k: copy.deepcopy(ch.get(k)) for k in ("linear", "zero_raw")}
    out["points"] = [{"expected": p["expected"], "raw": p["raw"]} for p in ch.get("points") or []]
    if ch.get("fit"):
        out["fit"] = copy.deepcopy(ch["fit"])
    return out


def mark_sync(path: str | Path, key: str, entry: Optional[dict], saved_at_ms: Optional[int] = None) -> bool:
    """Set (entry) or clear (None) a channel's mark. With saved_at_ms only if
    that save is still the newest. The calibration and its revision stay."""
    with _FILE_LOCK:
        path = Path(path)
        if not path.exists():
            return False
        cfg = migrate(json.loads(path.read_text()))
        marks = pending_sync(cfg)
        if saved_at_ms is not None and (marks.get(key) or {}).get("saved_at_ms") != saved_at_ms:
            return False
        if entry is None:
            marks.pop(key, None)
        else:
            marks[key] = entry
        cfg[SYNC_KEY] = marks
        _atomic_write(path, json.dumps(cfg, indent=2) + "\n")
        return True


def sync_entry(station: Optional[dict], key: str) -> dict:
    """The mark of an edit that started from this station calibration."""
    return {"base": station_channel(station, key), "base_revision": (station or {}).get("revision"),
            "saved_at_ms": time.time_ns() // 1_000_000}


def station_changes(old: Optional[dict], new: Optional[dict]) -> list[str]:
    """What a new station calibration changes, per HTFP channel, for the log:
    "1000 kg re-zeroed (zero_raw a -> b)", "PT fit changed", "50 kg now
    station-owned", "50 kg no longer station-owned (local)"."""
    names = {"ch1": "1000 kg", "ch0": "50 kg", "iadc": "PT"}
    out = []
    for key, name in names.items():
        a, b = station_channel(old, key), station_channel(new, key)
        if a is None and b is None:
            continue
        if a is None:
            out.append(f"{name} now station-owned")
        elif b is None:
            out.append(f"{name} no longer station-owned (local calibration)")
        else:
            za, zb = a.get("zero_raw"), b.get("zero_raw")
            rest_a = {k: v for k, v in a.items() if k != "zero_raw"}
            rest_b = {k: v for k, v in b.items() if k != "zero_raw"}
            if rest_a != rest_b:
                out.append(f"{name} fit changed")
            elif za != zb:
                out.append(f"{name} re-zeroed (zero_raw {za!r} -> {zb!r})")
    return out


class Calibration:
    """What the radio worker needs: ch1/ch0/iadc evaluators.

    station: the ground station's HTFP calibration ({"revision", "channels"}),
    or None. A channel the station calibrates uses the station's; the others
    use the local file (the PT: the station's fixed PX309 line, StationPtEval).
    sources[key] says which: "station" or "local". A load cell saved here and
    still on its way to the station uses the local one (sync: sync_state)."""

    def __init__(self, cfg: Optional[dict], station: Optional[dict] = None) -> None:
        self.cfg = cfg
        self.station = station
        self.sync = sync_state(cfg, station)
        sending = {k for k, v in self.sync.items() if v == SEND}
        st = {k: None if k in sending else station_channel(station, k) for k in STATION_CHANNELS}
        self.ch1 = ChannelEval(st["ch1"] or get_channel(cfg, "ch1"))
        self.ch0 = ChannelEval(st["ch0"] or get_channel(cfg, "ch0"))
        # The file's PT points are kept (iadc_file) but not applied.
        self.iadc_file = ChannelEval(get_channel(cfg, "iadc"))
        self.iadc = StationChannelPtEval(st["iadc"]) if st["iadc"] else StationPtEval()
        self.sources = {k: "station" if st[k] else "local" for k in STATION_CHANNELS}
        # The channels applied; None for the PT: the fixed PX309 line.
        self.used = {"ch1": st["ch1"] or get_channel(cfg, "ch1"), "ch0": st["ch0"] or get_channel(cfg, "ch0"),
                     "iadc": st["iadc"]}
        rev = (station or {}).get("revision")
        # The station revision these values follow (None: none from the station).
        self.station_revision: Optional[int] = (
            int(rev) if any(st.values()) and not sending and isinstance(rev, int) and not isinstance(rev, bool) else None)

    @classmethod
    def load(cls, path: str | Path, station: Optional[dict] = None) -> "Calibration":
        try:
            cfg = load_file(path)
        except Exception:
            cfg = None
        return cls(cfg, station)

    @property
    def loaded(self) -> bool:
        return (self.cfg is not None and (self.ch1.valid or self.ch0.valid or self.iadc_file.valid)) \
            or self.station_revision is not None


def fit_mode_of(ch: Optional[dict]) -> str:
    """The fit mode name a stored fit corresponds to (for display)."""
    if not ch:
        return "none"
    fit = ch.get("fit") or {}
    deg = _DEGREE_FOR_TYPE.get(fit.get("type") or "")
    if ch.get("linear", {}).get("m") is None and not deg:
        return "none"
    name = {1: "linear", 2: "parabolic", 3: "cubic", 4: "quartic"}.get(deg or 1, "linear")
    if fit.get("x0") is not None:
        if deg in (2, 3, 4) and (fit.get(["c", "d", "e"][deg - 2]) or 0.0) == 0.0:
            return name + "_zero"
        if deg in (None, 1) and ch.get("linear", {}).get("b") is not None:
            m, b, x0 = ch["linear"]["m"], ch["linear"]["b"], fit["x0"]
            if m is not None and abs(b + m * x0) <= 1e-9 * max(1.0, abs(b)):
                return "linear_zero"
    return name


def fit_equation(ch: Optional[dict], unit: str = "x") -> str:
    if not ch:
        return "no fit"
    poly = _poly_coeffs(ch.get("fit"))
    if poly is not None:
        coeffs, x0 = poly
        deg = len(coeffs) - 1
        terms = []
        for i, c in enumerate(coeffs):
            p = deg - i
            if p == 0:
                terms.append(f"{c:+.6g}")
            else:
                terms.append(f"{c:+.6g}·u{'^' + str(p) if p > 1 else ''}")
        return "y = " + " ".join(terms) + f",  u = {unit} − {x0:.6g}"
    m, b = ch.get("linear", {}).get("m"), ch.get("linear", {}).get("b")
    if m is None:
        return "no fit"
    return f"y = {m:.6g}·{unit} {b or 0.0:+.6g}"


# ---------------------------------------------------------------------------
# Fitting (least squares via normal equations, AIC model selection)
# ---------------------------------------------------------------------------

def solve_linear_system(a: list[list[float]], b: list[float]) -> list[float]:
    """Gauss-Jordan with partial pivoting (as the GS solve_linear_system)."""
    n = len(a)
    a = [row[:] for row in a]
    b = b[:]
    scale = max((abs(v) for row in a for v in row), default=0.0)
    if n == 0 or scale == 0.0:
        raise ValueError("degenerate system")
    tol = scale * 1e-13
    for i in range(n):
        pivot = max(range(i, n), key=lambda r: abs(a[r][i]))
        if abs(a[pivot][i]) < tol:
            raise ValueError("degenerate points for this fit")
        a[i], a[pivot] = a[pivot], a[i]
        b[i], b[pivot] = b[pivot], b[i]
        pv = a[i][i]
        a[i] = [v / pv for v in a[i]]
        b[i] /= pv
        for r in range(n):
            if r != i and a[r][i] != 0.0:
                f = a[r][i]
                a[r] = [x - f * y for x, y in zip(a[r], a[i])]
                b[r] -= f * b[i]
    return b


def polyfit(xs: Sequence[float], ys: Sequence[float], degree: int, through_zero: bool = False) -> list[float]:
    """Least-squares polynomial, coefficients highest power first. With
    through_zero the constant term is fixed at 0 (returned as 0.0).

    x is scaled to unit range internally: load-cell volts are ~1e-4, so raw
    normal-equation sums of x^8 would underflow any sensible pivot test."""
    powers = list(range(degree, 0 if through_zero else -1, -1))
    if len(xs) < len(powers):
        raise ValueError(f"need at least {len(powers)} points for this fit")
    s = max((abs(x) for x in xs), default=0.0) or 1.0
    us = [x / s for x in xs]
    a = [[sum(u ** (pi + pj) for u in us) for pj in powers] for pi in powers]
    rhs = [sum((u ** pi) * y for u, y in zip(us, ys)) for pi in powers]
    sol = solve_linear_system(a, rhs)
    coeffs = {p: c / (s ** p) for p, c in zip(powers, sol)}
    return [coeffs.get(p, 0.0) for p in range(degree, -1, -1)]


def _polyval(coeffs: Sequence[float], x: float) -> float:
    acc = 0.0
    for c in coeffs:
        acc = acc * x + c
    return acc


def sse(coeffs: Sequence[float], xs: Sequence[float], ys: Sequence[float]) -> float:
    return sum((y - _polyval(coeffs, x)) ** 2 for x, y in zip(xs, ys))


def aic(sse_value: float, n: int, k: int) -> float:
    if n <= 0:
        return math.inf
    return n * math.log(max(sse_value, 1e-18) / n) + 2 * k


def points_for_fit(ch: Optional[dict]) -> list[tuple[float, float]]:
    """(raw, expected) pairs, the zero tare included as (zero_raw, 0)."""
    if not ch:
        return []
    pts = [(p["raw"], p["expected"]) for p in ch.get("points", [])]
    if ch.get("zero_raw") is not None:
        pts.append((ch["zero_raw"], 0.0))
    return pts


@dataclass
class FitCandidate:
    mode: str
    coeffs: list[float]   # highest power first, in u = raw - x0 (x0 = 0 when free)
    x0: Optional[float]
    aic: float
    sse: float


def fit_candidates(pts: Sequence[tuple[float, float]], zero_hint: Optional[float]) -> list[FitCandidate]:
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    n = len(xs)
    out: list[FitCandidate] = []
    for name, deg in _DEGREE.items():
        # free polynomial: degree+1 parameters
        if n >= deg + 1 and n >= 2:
            try:
                c = polyfit(xs, ys, deg)
                e = sse(c, xs, ys)
                out.append(FitCandidate(name, c, None, aic(e, n, deg + 1), e))
            except ValueError:
                pass
        # through the zero: degree parameters (GS minimums: n >= max(2, degree))
        if zero_hint is not None and n >= max(2, deg):
            us = [x - zero_hint for x in xs]
            try:
                c = polyfit(us, ys, deg, through_zero=True)
                e = sse(c, us, ys)
                out.append(FitCandidate(name + "_zero", c, zero_hint, aic(e, n, deg), e))
            except ValueError:
                pass
    return out


def refit_channel(cfg: dict, key: str, mode: str = "best") -> str:
    """Fit the channel's points (zero included) and store the fit. Returns the
    chosen mode. Raises ValueError when the fit cannot be made."""
    ch = channel(cfg, key)
    pts = points_for_fit(ch)
    if len(pts) < 2:
        raise ValueError("need at least 2 points")
    zero_hint = ch.get("zero_raw")
    if zero_hint is None:
        zero_hint = next((x for x, y in pts if abs(y) < 1e-9), None)
    cands = fit_candidates(pts, zero_hint)
    if mode == "best":
        if not cands:
            raise ValueError("no fit candidates")
        chosen = min(cands, key=lambda c: c.aic)
    else:
        if mode not in FIT_MODES:
            raise ValueError(f"unknown fit mode {mode}")
        chosen = next((c for c in cands if c.mode == mode), None)
        if chosen is None:
            if mode.endswith("_zero") and zero_hint is None:
                raise ValueError(f"{mode} needs a zero capture")
            raise ValueError(f"not enough points for a {mode} fit")
    _store_fit(ch, chosen)
    sync_legacy(cfg)
    update_weights(cfg)
    return chosen.mode


def _store_fit(ch: dict, c: FitCandidate) -> None:
    deg = len(c.coeffs) - 1
    fit = {"type": _TYPE_FOR_DEGREE[deg], "a": None, "b": None, "c": None, "d": None, "e": None, "x0": c.x0}
    if deg == 1:
        m, b0 = c.coeffs
        if c.x0 is None:
            ch["linear"] = {"m": m, "b": b0}
        else:
            ch["linear"] = {"m": m, "b": -m * c.x0}
        ch["fit"] = fit
        return
    for name, v in zip(["a", "b", "c", "d", "e"], c.coeffs):
        fit[name] = v
    # The linear mirror carries the GS's first-order stand-in for older tools.
    lin_m = c.coeffs[-2]
    if c.x0 is None:
        ch["linear"] = {"m": lin_m, "b": c.coeffs[-1]}
    else:
        if deg == 2:
            lin_m = c.coeffs[0] + c.coeffs[1]
        ch["linear"] = {"m": lin_m, "b": -lin_m * c.x0}
    ch["fit"] = fit


def set_manual_linear(cfg: dict, key: str, m: float, b: float) -> None:
    ch = channel(cfg, key)
    ch["linear"] = {"m": float(m), "b": float(b)}
    ch["fit"] = {"type": "linear", "a": None, "b": None, "c": None, "d": None, "e": None, "x0": None}
    sync_legacy(cfg)


def clear_fit(cfg: dict, key: str) -> None:
    ch = channel(cfg, key)
    ch["linear"] = {"m": None, "b": None}
    ch["fit"] = None


def refresh_fit(cfg: dict, key: str, mode: str) -> Optional[str]:
    """Refit after an edit; with fewer than 2 points clear the fit. Returns an
    error message or None."""
    if len(points_for_fit(get_channel(cfg, key))) < 2:
        clear_fit(cfg, key)
        sync_legacy(cfg)
        update_weights(cfg)
        return None
    try:
        refit_channel(cfg, key, mode)
    except ValueError as e:
        return str(e)
    return None


@dataclass
class Residual:
    expected: float
    raw: float
    predicted: Optional[float]
    residual: Optional[float]
    is_zero: bool = False


def residuals(ch: Optional[dict]) -> list[Residual]:
    out = []
    if not ch:
        return out
    if ch.get("zero_raw") is not None:
        pred = evaluate(ch, ch["zero_raw"])
        out.append(Residual(0.0, ch["zero_raw"], pred, None if pred is None else pred - 0.0, True))
    for p in sorted(ch.get("points", []), key=lambda p: p["expected"]):
        pred = evaluate(ch, p["raw"])
        out.append(Residual(p["expected"], p["raw"], pred, None if pred is None else pred - p["expected"]))
    return out


def step_consistency_warnings(points: Sequence[tuple[float, float]], unit: str = "kg") -> list[str]:
    """points are (reading, expected). Flags steps whose sensitivity is outside
    0.8-1.25x the least-squares slope."""
    pts = sorted(((float(r), float(k)) for r, k in points if math.isfinite(r) and math.isfinite(k)),
                 key=lambda p: p[1])
    dedup: list[tuple[float, float]] = []
    for p in pts:
        if dedup and abs(p[1] - dedup[-1][1]) < 1e-6:
            continue
        dedup.append(p)
    pts = dedup
    if len(pts) < 3:
        return []
    n = len(pts)
    mk = sum(p[1] for p in pts) / n
    mr = sum(p[0] for p in pts) / n
    sxx = sum((p[1] - mk) ** 2 for p in pts)
    sxy = sum((p[1] - mk) * (p[0] - mr) for p in pts)
    slope = sxy / sxx if sxx else math.nan
    if not math.isfinite(slope) or slope == 0.0:
        return ["The points do not change with load; check the wiring and the load path."]
    out = []
    for (r0, k0), (r1, k1) in zip(pts, pts[1:]):
        ratio = (r1 - r0) / (k1 - k0) / slope
        if not STEP_RATIO_LOW <= ratio <= STEP_RATIO_HIGH:
            out.append(f"Step {k0:.3f} → {k1:.3f} {unit} reads {ratio:.2f}x the fitted sensitivity "
                       f"(expected 1.00). Re-capture after the reading settles; if it repeats, check "
                       f"the mount for binding.")
    return out


# ---------------------------------------------------------------------------
# Point editing (GS points.rs / drafts.rs)
# ---------------------------------------------------------------------------

def set_zero_raw(cfg: dict, key: str, raw: float, preserve_regression: bool) -> None:
    ch = channel(cfg, key)
    prev = ch.get("zero_raw")
    if preserve_regression and prev is not None:
        shift = raw - prev
        if abs(shift) > 0.0:
            for p in ch["points"]:
                p["raw"] += shift
    ch["zero_raw"] = float(raw)


def rezeroed(ch: dict, raw: float) -> dict:
    """The channel with its whole curve moved sideways so that `raw` reads 0: a
    change of the voltage gives the same change in kg as before, also on a
    curved fit. The points move along, so a later fit or a further point keeps
    the slope."""
    out = copy.deepcopy(ch)
    old = ch.get("zero_raw")
    if old is None:
        # No zero so far: where the curve itself reads 0, from `raw` (Newton).
        old = float(raw)
        for _ in range(50):
            h = 1e-6
            y, slope = eval_base(ch, old), (eval_base(ch, old + h) - eval_base(ch, old - h)) / (2 * h)
            if not slope or not math.isfinite(slope):
                raise ValueError("this fit has no zero to move")
            step = y / slope
            old -= step
            if abs(step) < 1e-13:
                break
        else:
            raise ValueError("this fit has no zero to move")
    d = float(raw) - old
    out["zero_raw"] = float(raw)
    for p in out["points"]:
        p["raw"] += d
    lin, fit = out["linear"], out.get("fit")
    if lin.get("m") is not None:
        lin["b"] = (lin.get("b") or 0.0) - lin["m"] * d
    if fit and (fit.get("x0") is not None or _poly_coeffs(fit) is not None):
        fit["x0"] = (fit.get("x0") or 0.0) + d
    return out


def upsert_point(cfg: dict, key: str, expected: float, raw: float, preserve_regression: bool = False) -> None:
    if abs(expected) <= ZERO_TOL:
        set_zero_raw(cfg, key, raw, preserve_regression)
        return
    ch = channel(cfg, key)
    for p in ch["points"]:
        if abs(p["expected"] - expected) < ZERO_TOL:
            p["raw"] = float(raw)
            return
    ch["points"].append({"expected": float(expected), "raw": float(raw)})


def update_point(cfg: dict, key: str, index: int, expected: float, raw: float) -> None:
    ch = channel(cfg, key)
    pts = ch["points"]
    if not 0 <= index < len(pts):
        raise IndexError("no such point")
    if abs(expected) <= ZERO_TOL:
        raise ValueError("use the zero capture for 0; a point needs a non-zero value")
    for i, p in enumerate(pts):
        if i != index and abs(p["expected"] - expected) < ZERO_TOL:
            raise ValueError(f"a point at {expected:g} already exists")
    pts[index] = {"expected": float(expected), "raw": float(raw)}


def remove_point(cfg: dict, key: str, index: int) -> bool:
    ch = channel(cfg, key)
    if 0 <= index < len(ch["points"]):
        del ch["points"][index]
        return True
    return False


def remove_zero(cfg: dict, key: str) -> bool:
    ch = channel(cfg, key)
    had = ch.get("zero_raw") is not None
    ch["zero_raw"] = None
    return had


def reset_channel(cfg: dict, key: str) -> None:
    cfg.setdefault("extra_channels", {}).pop(key, None)
    for legacy in (key, f"{key}_fit", f"{key}_zero_raw", f"points_{key}"):
        if key in ("ch1", "iadc"):
            cfg.pop(legacy, None)
    update_weights(cfg)


SEQUENCE_ZERO = "zero"
SEQUENCE_POINT = "point"


def apply_sequence_capture(cfg: dict, key: str, mode: str, weight: float, raw: float,
                           replace_existing: bool) -> None:
    if not math.isfinite(raw) or (mode == SEQUENCE_POINT and (not math.isfinite(weight) or abs(weight) <= ZERO_TOL)):
        raise ValueError("Capture needs a finite reading and a non-zero point mass.")
    if replace_existing:
        reset_channel(cfg, key)
    if mode == SEQUENCE_ZERO:
        set_zero_raw(cfg, key, raw, False)  # a sequence endpoint is a measured point, not a tare change
    else:
        upsert_point(cfg, key, weight, raw, False)


def railed_entries(cfg: dict, key: str) -> list[str]:
    """Saved points/zero on a clipped AD7193 input (the GS refuses these for
    its load cells). The pressure channel is only rail-checked at capture: a
    manual 0 psi = 0 counts point is legitimate."""
    ch = get_channel(cfg, key)
    if not ch or key == "iadc":
        return []
    g = capture_guard(key)
    out = []
    if ch.get("zero_raw") is not None and g.railed(ch["zero_raw"]):
        out.append(f"zero {g.fmt(ch['zero_raw'])}")
    for p in ch.get("points", []):
        if g.railed(p["raw"]):
            out.append(f"{p['expected']:g} at {g.fmt(p['raw'])}")
    return out


# ---------------------------------------------------------------------------
# Capture
# ---------------------------------------------------------------------------

class CaptureError(Exception):
    pass


@dataclass
class CaptureSummary:
    mean: float
    used: int
    total: int
    rejected: int
    min: float
    max: float
    mad: float
    settle: float

    def stats_text(self, g: CaptureGuard) -> str:
        return f"min {g.fmt(self.min)}, max {g.fmt(self.max)}, MAD {g.fmt_spread(self.mad)}"


def _median_sorted(v: Sequence[float]) -> float:
    n = len(v)
    return (v[n // 2 - 1] + v[n // 2]) * 0.5 if n % 2 == 0 else v[n // 2]


def settle_change(samples: Sequence[float]) -> float:
    third = len(samples) // 3
    if third == 0:
        return 0.0
    return sum(samples[-third:]) / third - sum(samples[:third]) / third


def summarize_capture(samples: Sequence[float], guard: Optional[CaptureGuard]) -> CaptureSummary:
    """Robust average (GS summarize_capture): rail check, median/MAD outliers,
    noise and settling limits, then a 12% trimmed mean."""
    if not samples:
        raise CaptureError("No live samples were available during capture.")
    srt = sorted(samples)
    total = len(srt)
    lo, hi = srt[0], srt[-1]
    if guard is not None:
        railed = sum(1 for v in samples if guard.railed(v))
        if railed:
            raise CaptureError(
                f"Capture rejected: {railed} of {total} samples were at the ADC rail (min {guard.fmt(lo)}, "
                f"max {guard.fmt(hi)}; usable {guard.fmt(guard.low)} to {guard.fmt(guard.high)}). The input "
                f"is clipped. Check the wiring and supply, then capture again. Calibration was not changed.")
    med = _median_sorted(srt)
    mad = _median_sorted(sorted(abs(v - med) for v in srt))
    floor = guard.outlier_floor if guard is not None else 1e-6
    limit = max(mad * OUTLIER_SCALE, floor)
    filtered = [v for v in srt if abs(v - med) <= limit]
    rejected = total - len(filtered)
    settle = 0.0
    if guard is not None:
        stats = f"min {guard.fmt(lo)}, max {guard.fmt(hi)}, MAD {guard.fmt_spread(mad)}"
        if rejected > total * MAX_OUTLIER_FRACTION:
            raise CaptureError(
                f"Capture rejected: {rejected} of {total} samples ({rejected * 100 / total:.0f}%) were outliers; "
                f"at most {MAX_OUTLIER_FRACTION * 100:.0f}% may be ({stats}). Let the load settle and capture "
                f"again. Calibration was not changed.")
        if not mad <= guard.max_mad:
            raise CaptureError(
                f"Capture rejected: too noisy (MAD {guard.fmt_spread(mad)} exceeds "
                f"{guard.fmt_spread(guard.max_mad)}; {stats}). Calibration was not changed.")
        kept = [v for v in samples if abs(v - med) <= limit]
        settle = settle_change(kept)
        if not abs(settle) <= guard.max_settle:
            raise CaptureError(
                f"Capture rejected: the reading was still moving (last third differs from the first by "
                f"{guard.fmt_spread(settle)}, limit {guard.fmt_spread(guard.max_settle)}). Wait for the load to "
                f"settle; if it keeps creeping, check the mount. Calibration was not changed.")
    if not filtered:
        filtered = srt
    trim = int(math.floor(len(filtered) * TRIM_RATIO))
    usable = filtered[trim: len(filtered) - trim] if len(filtered) > trim * 2 + 2 else filtered
    mean = sum(usable) / len(usable)
    return CaptureSummary(mean, len(usable), total, rejected, lo, hi, mad, settle)


class CaptureSession:
    """Collects distinct samples for one capture. feed() takes (sample_id,
    value) pairs; a repeated id is not a new observation. `stalled()` after
    CAPTURE_STALL_S without a new sample."""

    def __init__(self, target: int, clock: Callable[[], float] = time.monotonic) -> None:
        self.target = max(1, min(5000, int(target)))
        self._clock = clock
        self._seen: set = set()
        self.values: list[float] = []
        self.last_progress = clock()

    def feed(self, items) -> None:
        for sid, value in items:
            if self.done:
                return
            if sid in self._seen:
                continue
            v = float(value)
            if not math.isfinite(v):
                continue
            self._seen.add(sid)
            self.values.append(v)
            self.last_progress = self._clock()

    @property
    def done(self) -> bool:
        return len(self.values) >= self.target

    def stalled(self) -> bool:
        return not self.done and self._clock() - self.last_progress >= CAPTURE_STALL_S


# ---------------------------------------------------------------------------
# Saving, backups, drafts
# ---------------------------------------------------------------------------

class StaleCalibration(Exception):
    pass


def _atomic_write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.tmp.{os.getpid()}")
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def backup_dir(path: Path) -> Path:
    return Path(path).parent / "calibration_backups"


def save_channel(path: str | Path, edited: dict, key: str, base_revision: int,
                 station: Optional[dict] = None) -> dict:
    """_save_channel, and mark a load cell for the station: the edit started
    from `station` (its calibration then, None: none known)."""
    with _FILE_LOCK:
        return _save_channel(path, edited, key, base_revision, station)


def _save_channel(path: str | Path, edited: dict, key: str, base_revision: int, station: Optional[dict]) -> dict:
    """Write only `key` from `edited` into the file at `path`. Refuses when the
    file's revision is not `base_revision` (someone saved since it was loaded).
    Backs the old file up to calibration_backups/ and returns the saved data."""
    path = Path(path)
    previous_bytes = path.read_bytes() if path.exists() else None
    current = migrate(json.loads(previous_bytes)) if previous_bytes else default_calibration()
    if int(current.get("revision", 0)) != int(base_revision):
        raise StaleCalibration(
            f"The calibration file changed since it was loaded (loaded revision {base_revision}, file revision "
            f"{current.get('revision', 0)}). Nothing was saved: reload and re-apply your changes.")
    result = copy.deepcopy(current)
    src = get_channel(edited, key)
    if src is None:
        reset_channel(result, key)
        result.setdefault("extra_channels", {})[key] = empty_channel()
    else:
        result["extra_channels"][key] = copy.deepcopy(src)
    bad = railed_entries(result, key)
    if bad:
        raise ValueError("Points at the ADC rail cannot be saved: " + "; ".join(bad))
    if key in SYNCED:
        marks = pending_sync(result)
        old = marks.pop(key, None)
        if ChannelEval(get_channel(result, key)).valid:
            marks[key] = sync_entry(station, key)
            if old is not None and sync_state(current, station).get(key) == SEND:
                # The station never got the last save: still the same start.
                marks[key].update(base=old.get("base"), base_revision=old.get("base_revision"))
        result[SYNC_KEY] = marks
    result["version"] = CALIBRATION_VERSION
    result["revision"] = int(base_revision) + 1
    sync_legacy(result)
    update_weights(result)
    text = json.dumps(result, indent=2)
    if previous_bytes is not None:
        bdir = backup_dir(path)
        bdir.mkdir(parents=True, exist_ok=True)
        (bdir / f"{path.stem}-{time.time_ns()}.json").write_bytes(previous_bytes)
    _atomic_write(path, text + "\n")
    return result


def draft_path(path: str | Path) -> Path:
    p = Path(path)
    return p.with_name(p.name + ".draft.json")


def save_draft(path: str | Path, draft: dict) -> None:
    d = dict(draft)
    d["saved_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
    _atomic_write(draft_path(path), json.dumps(d, indent=1))


def load_draft(path: str | Path) -> Optional[dict]:
    p = draft_path(path)
    if not p.exists():
        return None
    try:
        d = json.loads(p.read_text())
        d["calibration"] = migrate(d.get("calibration"))
        return d
    except Exception:
        return None


def clear_draft(path: str | Path) -> None:
    try:
        draft_path(path).unlink()
    except FileNotFoundError:
        pass
