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


def tank_pt_connected_at_start(no_tank_pt_flag: bool, path: Path = SETTINGS_PATH) -> bool:
    """--no-tank-pt wins; otherwise the saved choice; default connected."""
    if no_tank_pt_flag:
        return False
    return bool(load_settings(path).get("tank_pt_connected", True))
