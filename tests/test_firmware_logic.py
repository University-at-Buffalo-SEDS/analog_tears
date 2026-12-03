"""Builds the board's HAL-free logic for the host and runs its checks."""
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class FirmwareLogic(unittest.TestCase):
    def test_host_checks_pass(self):
        cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc")
        if not cc:
            self.skipTest("no host C compiler")
        src = ROOT / "firmware/Core/Src"
        with tempfile.TemporaryDirectory() as d:
            exe = Path(d) / "logic"
            subprocess.run([cc, "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                            "-fsanitize=address,undefined", "-I", str(ROOT / "firmware/Core/Inc"), "-I", str(ROOT / "tests"),
                            str(ROOT / "tests/firmware_logic_test.c"), str(src / "htfp_logic.c"),
                            str(src / "rfd_sik.c"), "-o", str(exe)], check=True)
            out = subprocess.run([str(exe)], capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stdout + out.stderr)


if __name__ == "__main__":
    unittest.main()
