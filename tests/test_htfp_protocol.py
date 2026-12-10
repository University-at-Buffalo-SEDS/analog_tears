"""The UI's decoder against the firmware's encoder (built for the host)."""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import htfp_protocol as P  # noqa: E402


def build_vectors() -> list:
    cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc")
    if not cc:
        raise unittest.SkipTest("no host C compiler")
    with tempfile.TemporaryDirectory() as d:
        exe = Path(d) / "codec_vectors"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT / "firmware/Core/Inc"),
                        str(ROOT / "tests/codec_vectors.c"), str(ROOT / "firmware/Core/Src/htfp_codec.c"),
                        "-o", str(exe)], check=True)
        out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    return json.loads(out)


class CodecVectors(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.vectors = build_vectors()

    def test_every_block_round_trips(self):
        self.assertGreater(len(self.vectors), 20)
        for v in self.vectors:
            with self.subTest(v["name"]):
                frames = list(P.FrameReader().feed(bytes.fromhex(v["frame"])))
                self.assertEqual(len(frames), 1)
                ftype, payload = frames[0]
                self.assertEqual(ftype, P.T_DATA_BLOCK)
                b = P.decode_block(payload)
                self.assertEqual(b.seq, v["seq"])
                self.assertEqual(b.t_first_us, v["t_first_us"])
                self.assertEqual(b.t_first_us + b.span_us, v["t_last_us"])
                self.assertEqual(b.flags, v["flags"])
                self.assertEqual(b.ad_fs, v["ad_fs"])
                self.assertEqual(b.channel, v["channel"])
                self.assertEqual(b.code, v["code"])
                if v["flags"] & P.BLOCK_FLAG_NO_PRESSURE:
                    self.assertEqual(b.iadc, [None] * len(v["channel"]))
                else:
                    self.assertEqual(b.iadc, v["iadc"])
                self.assertEqual(b.times_us()[-1], v["t_last_us"])

    def test_quiet_load_cell_compresses_at_least_2x(self):
        v = next(v for v in self.vectors if v["name"] == "quiet")
        n = len(v["channel"])
        raw = n * 22  # the old link: one 22-byte packet per conversion
        self.assertLess(len(v["frame"]) // 2 * 2, raw)
        self.assertLess(len(v["frame"]) // 2, n * (3 + 2) / 2)  # < half of 3 B code + 2 B pressure

    def test_no_pressure_block_is_smaller(self):
        quiet = next(v for v in self.vectors if v["name"] == "quiet")
        off = next(v for v in self.vectors if v["name"] == "no_pressure")
        self.assertLess(len(off["frame"]), len(quiet["frame"]))

    def test_reader_skips_garbage_and_split_frames(self):
        stream = b"".join(bytes.fromhex(v["frame"]) for v in self.vectors[:5])
        noisy = b"\x00\xa5\x13" + stream[:37] + b"\xa5\x5a\xff\xff" + stream[37:]
        r = P.FrameReader()
        got = []
        for i in range(0, len(noisy), 7):
            got += list(r.feed(noisy[i:i + 7]))
        # The junk inserted mid-frame corrupts that frame only.
        self.assertGreaterEqual(len(got), 4)
        self.assertGreater(r.rejected, 0)
        for _, payload in got:
            P.decode_block(payload)


class Messages(unittest.TestCase):
    def test_commands_and_sync_frame_and_parse(self):
        for data, ftype in ((P.encode_command(7, "I", True), P.T_COMMAND),
                            (P.encode_time_sync(1_764_000_000_123_456), P.T_TIME_SYNC),
                            (P.encode_config(1), P.T_CONFIG)):
            (got,) = list(P.FrameReader().feed(data))
            self.assertEqual(got[0], ftype)
        with self.assertRaises(ValueError):
            P.encode_command(0, "I", True)
        with self.assertRaises(ValueError):
            P.encode_command(1, "X", True)

    def test_status_layout(self):
        raw = P._STATUS.pack(2, 3, 0b0011, 1, 123456789, -5_000, 250, 6500, 13900, 315, 0x7FFF, 3300,
                             10, 1, 99999, 40, 2, 5, 0, 2, 2, 0)
        s = P.decode_status(raw)
        self.assertEqual(s.state_name, "Pilot closed")
        self.assertTrue(s.output_on("I") and s.output_on("P") and not s.output_on("T"))
        self.assertEqual(s.mcu_temp_c, 31.5)
        self.assertIsNone(s.adc_temp_c)
        self.assertTrue(s.time_synced)
        self.assertAlmostEqual(s.battery_v, 13.9)

    def test_volts_match_the_old_firmware(self):
        self.assertAlmostEqual(P.ad_code_to_volts(0x800000), 0.0)
        self.assertAlmostEqual(P.ad_code_to_volts(0x800000 + 0x400000), -0.5 * 3.3 / 128)



class Battery(unittest.TestCase):
    def test_the_old_trim_is_taken_out_up_to_firmware_2_4(self):
        for fw in (None, (2, 1), (2, 4)):
            self.assertAlmostEqual(P.battery_volts(14.0, fw), 13.294, places=3)
        self.assertEqual(P.battery_volts(14.0, (2, 5)), 14.0)
        self.assertEqual(P.battery_volts(0.0, None), 0.0)


if __name__ == "__main__":
    unittest.main()
