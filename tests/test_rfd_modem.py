"""The UI's SiK radio check against a scripted fake modem."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import rfd_modem as R  # noqa: E402

PROFILE = R.RadioProfile.load(ROOT / "config" / "rfd-profile.json")

SPEEDS = {9: 9600, 19: 19200, 38: 38400, 57: 57600, 115: 115200, 230: 230400}

# A typical RFD900 SiK ATI5 (numbers differ between builds; names do not).
DEFAULT_PARAMS = [
    ("FORMAT", 25), ("SERIAL_SPEED", 57), ("AIR_SPEED", 64), ("NETID", 25), ("TXPOWER", 30),
    ("ECC", 1), ("MAVLINK", 1), ("OPPRESEND", 1), ("MIN_FREQ", 915000), ("MAX_FREQ", 928000),
    ("NUM_CHANNELS", 20), ("DUTY_CYCLE", 100), ("LBT_RSSI", 0), ("MANCHESTER", 0), ("RTSCTS", 0),
    ("MAX_WINDOW", 131),
]


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FakeSik:
    """Serial port + SiK modem. Bytes only get through when the port baud
    matches the modem's serial speed."""

    def __init__(self, clock, *, params=None, banner="RFD SiK 2.65 on RFD900X", reject=(), numbering=0,
                 drop_names=()):
        self.clock = clock
        self.banner = banner
        self.reject = set(reject)
        names = [(n, v) for n, v in (params or DEFAULT_PARAMS) if n not in drop_names]
        self.params = {name: [i + numbering, v] for i, (name, v) in enumerate(names)}
        self.saved = {k: list(v) for k, v in self.params.items()}
        self.modem_baud = SPEEDS[self.params["SERIAL_SPEED"][1]]
        self.baudrate = 9600
        self.timeout = 0.1
        self.cmd_mode = False
        self.out = bytearray()
        self.line = bytearray()
        self.writes = []

    # serial API
    def reset_input_buffer(self):
        self.out.clear()

    def read(self, n=1):
        if not self.out:
            self.clock.t += self.timeout or 0.05
            return b""
        data = bytes(self.out[:n])
        del self.out[:n]
        return data

    def write(self, data):
        self.writes.append((self.baudrate, bytes(data)))
        if self.baudrate != self.modem_baud:
            return len(data)
        if not self.cmd_mode:
            if data == b"+++":
                self.cmd_mode = True
                self.out += b"OK\r\n"
            return len(data)
        for b in data:
            if b == 13:
                self._command(self.line.decode())
                self.line.clear()
            else:
                self.line.append(b)
        return len(data)

    def _reply(self, text):
        self.out += text.encode() + b"\r\n"

    def _command(self, cmd):
        self._reply(cmd)  # echo
        if cmd == "AT":
            self._reply("OK")
        elif cmd == "ATI":
            self._reply(self.banner)
        elif cmd == "ATI5":
            for name, (num, val) in self.params.items():
                self._reply(f"S{num}:{name}={val}")
        elif cmd.startswith("ATS") and "=" in cmd:
            num, val = cmd[3:].split("=")
            for name, slot in self.params.items():
                if slot[0] == int(num) and name not in self.reject:
                    slot[1] = int(val)
                    self._reply("OK")
                    return
            self._reply("ERROR")
        elif cmd == "AT&W":
            self.saved = {k: list(v) for k, v in self.params.items()}
            self._reply("OK")
        elif cmd == "ATZ":
            self.cmd_mode = False
            self.params = {k: list(v) for k, v in self.saved.items()}
            self.modem_baud = SPEEDS[self.params["SERIAL_SPEED"][1]]
            self.out.clear()
        elif cmd == "ATO":
            self.cmd_mode = False
        else:
            self._reply("ERROR")

    def value(self, name):
        return self.params[name][1]


def run(modem, clock):
    return R.check_modem(modem, PROFILE, sleep=clock.sleep, clock=clock)


def matched_params():
    return [(n, PROFILE.targets.get(n, v)) for n, v in DEFAULT_PARAMS]


class SikCheck(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()

    def test_parse_ati5_by_name(self):
        got = R.parse_ati5("ATI5\r\nS0:FORMAT=25\r\nS1:SERIAL_SPEED=57\r\nS15:MAX_WINDOW=131\r\n")
        self.assertEqual(got["SERIAL_SPEED"], (1, 57))
        self.assertEqual(got["MAX_WINDOW"], (15, 131))

    def test_already_matching_is_ok(self):
        modem = FakeSik(self.clock, params=matched_params())
        res = run(modem, self.clock)
        self.assertEqual(res.result, R.OK)
        self.assertEqual(res.final_baud, 115200)
        self.assertFalse(modem.cmd_mode)  # ATO sent
        self.assertFalse(any(b"AT&W" in w for _, w in modem.writes))

    def test_57600_modem_is_moved_to_115200_and_verified(self):
        modem = FakeSik(self.clock, numbering=3)  # register numbers shifted: names must be used
        res = run(modem, self.clock)
        self.assertEqual(res.result, R.FIXED, res.log)
        self.assertEqual(res.baud, 57600)
        self.assertEqual(res.final_baud, 115200)
        self.assertEqual(modem.modem_baud, 115200)
        for name, want in PROFILE.targets.items():
            self.assertEqual(modem.value(name), want, name)
        self.assertEqual(res.changed["SERIAL_SPEED"], (57, 115))
        self.assertEqual(modem.value("TXPOWER"), 30)  # report-only, untouched
        self.assertFalse(modem.cmd_mode)

    def test_guard_silence_around_plus(self):
        modem = FakeSik(self.clock, params=matched_params())
        sleeps = []
        orig = self.clock.sleep

        def sleep(s):
            sleeps.append(s)
            orig(s)
        R.check_modem(modem, PROFILE, sleep=sleep, clock=self.clock)
        self.assertEqual(sleeps[:2], [PROFILE.guard_ms / 1000.0] * 2)

    def test_rejected_write_is_mismatch(self):
        modem = FakeSik(self.clock, reject={"NETID"})
        res = run(modem, self.clock)
        self.assertEqual(res.result, R.MISMATCH)
        self.assertIn("NETID", res.mismatches)

    def test_non_sik_banner(self):
        modem = FakeSik(self.clock, banner="RFD900x ASYNC 3.52", params=matched_params())
        res = run(modem, self.clock)
        self.assertEqual(res.result, R.NOT_SIK)
        self.assertFalse(any(b"ATS" in w for _, w in modem.writes))

    def test_no_modem(self):
        class Silent(FakeSik):
            def write(self, data):
                self.writes.append((self.baudrate, bytes(data)))
                return len(data)
        modem = Silent(self.clock)
        modem.baudrate = 115200
        res = run(modem, self.clock)
        self.assertEqual(res.result, R.NO_MODEM)
        probed = []
        for baud, data in modem.writes:
            if data == b"+++" and baud not in probed:
                probed.append(baud)
        import json
        profile = json.loads((ROOT / "config" / "rfd-profile.json").read_text())
        self.assertEqual(probed, profile["probe_bauds"])
        self.assertEqual(modem.baudrate, 115200)  # left where it was

    def test_names_the_modem_does_not_list_are_skipped(self):
        modem = FakeSik(self.clock, params=matched_params(), drop_names={"OPPRESEND", "MAX_WINDOW"})
        res = run(modem, self.clock)
        self.assertEqual(res.result, R.OK)
        self.assertEqual(sorted(res.missing), ["MAX_WINDOW", "OPPRESEND"])

    def test_left_in_command_mode_answers_at(self):
        modem = FakeSik(self.clock, params=matched_params())
        modem.cmd_mode = True
        res = run(modem, self.clock)
        self.assertEqual(res.result, R.OK)


if __name__ == "__main__":
    unittest.main()
