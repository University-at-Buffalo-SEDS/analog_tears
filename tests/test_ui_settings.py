"""The operator's "Tank PT connected to the HTFP" choice survives a restart."""
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import ui_settings  # noqa: E402


class TankPtSetting(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = Path(self.dir.name) / "htfp_ui_settings.json"

    def tearDown(self):
        self.dir.cleanup()

    def test_default_is_connected(self):
        self.assertTrue(ui_settings.tank_pt_connected_at_start(False, self.path))

    def test_saved_choice_is_restored(self):
        ui_settings.save_setting("tank_pt_connected", False, self.path)
        self.assertFalse(ui_settings.tank_pt_connected_at_start(False, self.path))
        ui_settings.save_setting("tank_pt_connected", True, self.path)
        self.assertTrue(ui_settings.tank_pt_connected_at_start(False, self.path))

    def test_flag_overrides_the_saved_choice(self):
        ui_settings.save_setting("tank_pt_connected", True, self.path)
        self.assertFalse(ui_settings.tank_pt_connected_at_start(True, self.path))

    def test_other_settings_are_kept(self):
        ui_settings.save_setting("other", 3, self.path)
        ui_settings.save_setting("tank_pt_connected", False, self.path)
        self.assertEqual(ui_settings.load_settings(self.path), {"other": 3, "tank_pt_connected": False})

    def test_unreadable_file_means_defaults(self):
        self.path.write_text("not json")
        self.assertEqual(ui_settings.load_settings(self.path), {})
        self.assertTrue(ui_settings.tank_pt_connected_at_start(False, self.path))


if __name__ == "__main__":
    unittest.main()
