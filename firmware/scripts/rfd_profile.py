#!/usr/bin/env python3
"""Validate config/rfd-profile.json and emit rfd_profile.h for the firmware.

Usage: rfd_profile.py <profile.json> <out.h>
The UI reads the same JSON directly (ui/UI/rfd_modem.py)."""
import json
import sys

SERIAL_CODES = {1200: 1, 2400: 2, 4800: 4, 9600: 9, 19200: 19, 38400: 38, 57600: 57,
                115200: 115, 230400: 230, 460800: 460, 921600: 921}


def load(path: str) -> dict:
    with open(path, encoding="utf-8") as f:
        p = json.load(f)
    if p.get("firmware") != "SiK":
        raise SystemExit(f"{path}: firmware must be SiK")
    name = p.get("name", "")
    if not name or len(name) > 15:
        raise SystemExit(f"{path}: name must be 1..15 characters")
    baud = p.get("serial_baud")
    if baud not in SERIAL_CODES:
        raise SystemExit(f"{path}: serial_baud {baud} is not a SiK speed")
    t = p.get("targets") or {}
    if t.get("SERIAL_SPEED") != SERIAL_CODES[baud]:
        raise SystemExit(f"{path}: targets.SERIAL_SPEED must be {SERIAL_CODES[baud]} for {baud} baud")
    for k, v in t.items():
        if not k.replace("_", "").isalnum() or not k.isupper() or not isinstance(v, int) or v < 0:
            raise SystemExit(f"{path}: bad target {k}={v!r}")
    bauds = p.get("probe_bauds") or []
    if not bauds or bauds[0] != baud or any(b not in SERIAL_CODES for b in bauds):
        raise SystemExit(f"{path}: probe_bauds must start with serial_baud and list SiK speeds")
    for key in ("guard_ms", "reply_timeout_ms"):
        if not isinstance(p.get(key), int) or not 100 <= p[key] <= 5000:
            raise SystemExit(f"{path}: {key} must be 100..5000 ms")
    return p


def header(p: dict) -> str:
    t = p["targets"]
    out = ["/* Generated from config/rfd-profile.json by scripts/rfd_profile.py. Do not edit. */",
           "#ifndef RFD_PROFILE_H", "#define RFD_PROFILE_H", "#include <stdint.h>",
           f'#define RFD_PROFILE_NAME "{p["name"]}"',
           f"#define RFD_PROFILE_BAUD {p['serial_baud']}u",
           f"#define RFD_PROFILE_GUARD_MS {p['guard_ms']}u",
           f"#define RFD_PROFILE_REPLY_MS {p['reply_timeout_ms']}u",
           f"#define RFD_PROFILE_TARGET_COUNT {len(t)}u",
           f"#define RFD_PROFILE_PROBE_COUNT {len(p['probe_bauds'])}u",
           "typedef struct { const char *name; int32_t value; } rfd_profile_target_t;",
           "static const rfd_profile_target_t k_rfd_profile_targets[] = {"]
    out += [f'  {{"{k}", {v}}},' for k, v in t.items()]
    out += ["};", "static const uint32_t k_rfd_profile_probe_bauds[] = {"
            + ", ".join(f"{b}u" for b in p["probe_bauds"]) + "};", "#endif", ""]
    return "\n".join(out)


def main() -> None:
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    text = header(load(sys.argv[1]))
    try:
        with open(sys.argv[2], encoding="utf-8") as f:
            if f.read() == text:
                return
    except FileNotFoundError:
        pass
    with open(sys.argv[2], "w", encoding="utf-8") as f:
        f.write(text)


if __name__ == "__main__":
    main()
