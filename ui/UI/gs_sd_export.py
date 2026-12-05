"""Write an HTFP launch file in the ground station's external-board SD format
(GroundStation26 docs/integration/external-board-sd-format.md, format=external,
version 1): the DAQ's SD long CSV, one sensor sample per row.

Input: the UI's own launch CSV (recording.CSV_COLUMNS, one row per AD7193
conversion). Output: HTFP_LAUNCH_<n>.CSV next to it, rows

  kg1000_v  every ch1 conversion   value kg, raw_value AD7193 pin volts
  kg50_v    every ch0 conversion   value kg, raw_value AD7193 pin volts
  tank_pressure_v / chamber_pressure_v, load_kg  with every ch1 conversion
            (<= 1 kHz). The PT's sensor follows pressure_role: ox_tank ->
            tank_pressure_v, chamber -> chamber_pressure_v, off -> none.
            Any role but ox_tank also says tank_pressure_disabled=1 (the HTFP
            is no tank PT candidate).

Without a calibrated 50 kg cell (kg50_absent, or no kg50 row at all) the file
has no kg50_v rows, does not declare kg50_v in its records/channel lines and
says kg50_absent=1 on its format line (external-board-sd-format.md 2.2/2.4).

timestamp_ms is the GS network UTC (time_source=network) when the row was on
the GS clock, else the board's uptime ms (time_source=local, kept but never
aligned by the station). Uncalibrated readings are left out.
"""
from __future__ import annotations

import csv
import math
import re
from pathlib import Path
from typing import Optional

COLUMNS = ("timestamp_ms,monotonic_ms,sensor,value,raw_adc_code,raw_value,calibrated_value,time_source,"
           "adc_temperature_c,adc_temperature_code,uptime_ticks,uptime_frequency_hz,record_sequence")
AD_VREF = 3.3
AD_GAIN = 128
IADC_FULL = 4095
IADC_VREF = 3.3
# raw_units V for the PT: volts at the transducer connector (the board's
# R5/R6 divider undone), the same volts the station's PT calibration uses.
from calibration import PT_V_PER_COUNT  # noqa: E402
NAME_RE = re.compile(r"^HTFP_LAUNCH_(\d+)\.CSV$", re.IGNORECASE)


def next_name(directory: Path) -> str:
    n = 0
    if directory.exists():
        for p in directory.iterdir():
            m = NAME_RE.match(p.name)
            if m:
                n = max(n, int(m.group(1)))
    return f"HTFP_LAUNCH_{n + 1:04d}.CSV"


def volts_to_ad_code(v: float) -> int:
    """Inverse of htfp_protocol.ad_code_to_volts."""
    return int(round((1.0 - v * AD_GAIN / AD_VREF) * 8388608.0))


def _num(text: str) -> Optional[float]:
    if text is None or text == "":
        return None
    try:
        v = float(text)
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def _fmt(v: float, digits: int = 6) -> str:
    s = f"{v:.{digits}f}".rstrip("0").rstrip(".")
    return s if s not in ("", "-0") else "0"


def calibration_line(cal_cfg: Optional[dict], pt_name: Optional[str] = "tank") -> str:
    """'# calibration,...' from the UI calibration file (informational). The
    PT's keys are named for its role (tank_ / chamber_), none when it is off."""
    keys = ["loadcell_input=adc_volts"]
    chans = (cal_cfg or {}).get("extra_channels") or {}
    pairs = [("kg1000", chans.get("ch1")), ("kg50", chans.get("ch0"))]
    if pt_name:
        pairs.append((pt_name, chans.get("iadc")))
    for name, ch in pairs:
        if not ch:
            continue
        fit = ch.get("fit") or {}
        lin = ch.get("linear") or {}
        if (fit.get("type") or "linear").startswith("linear") and lin:
            if name == pt_name:
                keys.append(f"{name}_slope_psi_per_code={_fmt(float(lin.get('m', 0)), 9)}")
                keys.append(f"{name}_intercept_psi={_fmt(float(lin.get('b', 0)), 6)}")
            else:
                keys.append(f"{name}_slope={_fmt(float(lin.get('m', 0)), 6)}")
                keys.append(f"{name}_intercept={_fmt(float(lin.get('b', 0)), 6)}")
        if fit:
            keys.append(f"{name}_fit={fit.get('type', 'linear')}")
            for k in ("a", "b", "c", "d", "e", "x0"):
                if fit.get(k) is not None:
                    keys.append(f"{name}_{k}={_fmt(float(fit[k]), 9)}")
        if ch.get("zero_raw") is not None:
            keys.append(f"{name}_tare={_fmt(float(ch['zero_raw']), 9)}")
    return "# calibration," + ",".join(keys)


PT_SENSORS = {"ox_tank": "tank_pressure_v", "chamber": "chamber_pressure_v"}


def export(src: Path, *, out_dir: Optional[Path] = None, cal_cfg: Optional[dict] = None,
           pressure_role: Optional[str] = None, tank_pressure_disabled: bool = False,
           kg50_absent: Optional[bool] = None,
           firmware: str = "", ad_rate_hz: float = 600.0) -> Optional[Path]:
    """Convert one UI launch CSV. Returns the new file, or None when it had no
    calibrated rows (nothing the GS could use). pressure_role ox_tank |
    chamber | off; tank_pressure_disabled=True alone means off. kg50_absent:
    True drops any kg50 rows; None decides from the rows (no calibrated kg50
    reading at all means absent)."""
    role = pressure_role or ("off" if tank_pressure_disabled else "ox_tank")
    if role not in ("ox_tank", "chamber", "off"):
        raise ValueError(f"pressure_role {role!r}")
    pt_sensor = PT_SENSORS.get(role)
    src = Path(src)
    out_dir = Path(out_dir or src.parent)
    out_dir.mkdir(parents=True, exist_ok=True)
    rows: list[str] = []
    seq = 0
    any_network = False

    def row(ts: int, mono: float, ticks: int, sensor: str, value: float, code, raw, source: str) -> None:
        nonlocal seq
        rows.append(",".join((str(ts), _fmt(mono, 3), sensor, _fmt(value), "" if code is None else str(code),
                              "" if raw is None else _fmt(raw, 9), _fmt(value), source, "", "",
                              str(ticks), "1000000", str(seq))))
        seq += 1

    with open(src, newline="") as f:
        for r in csv.DictReader(f):
            try:
                board_us = int(r["board_us"])
                ch = int(r["ad_channel"])
            except (KeyError, ValueError):
                continue
            network = r.get("time_source") == "network"
            utc = _num(r.get("utc_epoch_s"))
            ts = int(round(utc * 1000.0)) if network and utc is not None else board_us // 1000
            source = "network" if network and utc is not None else "local"
            any_network |= source == "network"
            mono = board_us / 1000.0
            if ch == 1:
                kg = _num(r.get("kg1000_kg"))
                v = _num(r.get("ch1_v"))
                if kg is not None:
                    row(ts, mono, board_us, "kg1000_v", kg, None if v is None else volts_to_ad_code(v), v, source)
                psi = _num(r.get("pressure_psi"))
                raw = _num(r.get("pressure_raw"))
                if pt_sensor and psi is not None:
                    row(ts, mono, board_us, pt_sensor, psi, None if raw is None else int(raw),
                        None if raw is None else raw * PT_V_PER_COUNT, source)
                load = _num(r.get("load_kg"))
                if load is not None:
                    row(ts, mono, board_us, "load_kg", load, None, None, source)
            elif ch == 0 and not kg50_absent:
                kg = _num(r.get("kg50_kg"))
                v = _num(r.get("ch0_v"))
                if kg is not None:
                    row(ts, mono, board_us, "kg50_v", kg, None if v is None else volts_to_ad_code(v), v, source)
    if not rows:
        return None
    if kg50_absent is None:
        kg50_absent = not any(",kg50_v," in r for r in rows)

    fmt = "# seds-sd,format=external,version=1,board=HTFP,tick_hz=1000000"
    if firmware:
        fmt += f",firmware={re.sub(r'[^A-Za-z0-9._-]', '', firmware)}"
    if role != "ox_tank":
        fmt += ",tank_pressure_disabled=1"
    if role == "chamber":
        fmt += ",pressure_role=chamber"   # ox_tank / off are what its absence implies
    if kg50_absent:
        fmt += ",kg50_absent=1"
    rate = int(round(ad_rate_hz / 2))
    header = [
        COLUMNS,
        fmt,
        "# seds-sd-records,kg1000_v:v=kg:a=code:r=V:c=kg,"
        + ("" if kg50_absent else "kg50_v:v=kg:a=code:r=V:c=kg,")
        + (f"{pt_sensor}:v=psig:a=code:r=V:c=psig," if pt_sensor else "") + "load_kg:v=kg",
        calibration_line(cal_cfg, {"ox_tank": "tank", "chamber": "chamber"}.get(role)),
        f"# channel=kg1000_v,source_node=HTFP,adc=AD7193,adc_channel=1,raw_units=V,converted_units=kg,sample_rate_hz={rate}",
    ]
    if not kg50_absent:
        header.append(f"# channel=kg50_v,source_node=HTFP,adc=AD7193,adc_channel=0,raw_units=V,"
                      f"converted_units=kg,sample_rate_hz={rate}")
    if pt_sensor:
        header.append(f"# channel={pt_sensor},source_node=HTFP,adc=STM32_ADC,raw_units=V,converted_units=psig,"
                      f"sample_rate_hz={rate}")
    header.append("# channel=load_kg,source_node=HTFP,derived=kg1000_plus_kg50_unloading,converted_units=kg")
    if not any_network:
        header.append("# note,no rows on the GS network clock (the HTFP UI was not synced to a ground station)")
    dst = out_dir / next_name(out_dir)
    tmp = dst.with_suffix(".tmp")
    tmp.write_text("\n".join(header + rows) + "\n", encoding="ascii")
    tmp.replace(dst)
    return dst
