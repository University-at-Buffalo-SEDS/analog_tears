"""Operator choices in the HTFP UI that survive a restart (Qt-free).

Stored per machine in htfp_ui_settings.json next to this file; it is in
.gitignore, so it is never committed.
"""
import json
from pathlib import Path

SETTINGS_PATH = Path(__file__).resolve().parent / "htfp_ui_settings.json"


def load_settings(path: Path = SETTINGS_PATH) -> dict:
    """The saved operator settings; an absent or unreadable file gives {}."""
    try:
        data = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def save_setting(key: str, value, path: Path = SETTINGS_PATH) -> None:
    """Store one operator setting, keeping the others. Never raises: a failed
    write only means the choice is not remembered."""
    data = load_settings(path)
    data[key] = value
    try:
        tmp = Path(path).with_suffix(".tmp")
        tmp.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")
        tmp.replace(path)
    except OSError:
        pass


# What the HTFP's PT measures (GS pressure_role): the ox tank (a candidate for
# the GS tank PT), the combustion chamber (the GS chamber PT), or nothing
# plugged in (stream off).
PT_ROLES = ("ox_tank", "chamber", "off")
PT_ROLE_LABELS = {"ox_tank": "Ox tank PT", "chamber": "Chamber (CC) PT", "off": "Off (no PT on the HTFP)"}


def pt_role_at_start(role_flag: str | None = None, no_tank_pt_flag: bool = False,
                     path: Path = SETTINGS_PATH) -> str:
    """--pt-role wins, then --no-tank-pt (off), then the saved choice (an old
    tank_pt_connected=false means off); default ox_tank."""
    if role_flag in PT_ROLES:
        return role_flag
    if no_tank_pt_flag:
        return "off"
    saved = load_settings(path)
    if saved.get("pt_role") in PT_ROLES:
        return saved["pt_role"]
    if saved.get("tank_pt_connected") is False:
        return "off"
    return "ox_tank"
