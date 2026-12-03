"""The operator's HTFP PT role choice survives a restart."""
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import ui_settings  # noqa: E402


class PtRoleSetting(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = Path(self.dir.name) / "htfp_ui_settings.json"

    def tearDown(self):
        self.dir.cleanup()

    def start(self, flag=None, no_tank_pt=False):
        return ui_settings.pt_role_at_start(flag, no_tank_pt, self.path)

    def test_default_is_ox_tank(self):
        self.assertEqual(self.start(), "ox_tank")

    def test_saved_choice_is_restored(self):
        for role in ui_settings.PT_ROLES:
            ui_settings.save_setting("pt_role", role, self.path)
            self.assertEqual(self.start(), role)

    def test_flags_override_the_saved_choice(self):
        ui_settings.save_setting("pt_role", "chamber", self.path)
        self.assertEqual(self.start(no_tank_pt=True), "off")
        self.assertEqual(self.start("ox_tank", no_tank_pt=True), "ox_tank")

    def test_old_tank_pt_setting_is_honoured(self):
        ui_settings.save_setting("tank_pt_connected", False, self.path)
        self.assertEqual(self.start(), "off")
        ui_settings.save_setting("pt_role", "chamber", self.path)
        self.assertEqual(self.start(), "chamber")

    def test_other_settings_are_kept(self):
        ui_settings.save_setting("other", 3, self.path)
        ui_settings.save_setting("pt_role", "off", self.path)
        self.assertEqual(ui_settings.load_settings(self.path), {"other": 3, "pt_role": "off"})

    def test_unreadable_file_means_defaults(self):
        self.path.write_text("not json")
        self.assertEqual(ui_settings.load_settings(self.path), {})
        self.assertEqual(self.start(), "ox_tank")


if __name__ == "__main__":
    unittest.main()
