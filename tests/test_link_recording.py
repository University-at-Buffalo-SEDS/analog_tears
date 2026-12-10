"""Link decoding (time map, loss counters) and recording (CSV, spooler, launch files)."""
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import htfp_protocol as P  # noqa: E402
import htfp_sim as S  # noqa: E402
import link as L  # noqa: E402
import recording as R  # noqa: E402


def block_frame(seq, t0=1_000_000, n=4, flags=0):
    payload = S.encode_block(seq, t0, t0 + 1000 * (n - 1), flags, 2, [i & 1 for i in range(n)],
                             [S.volts_to_ad_code(1e-4 * i) for i in range(n)], [100 + i for i in range(n)])
    return P.frame(P.T_DATA_BLOCK, payload)


def status_frame(**kw):
    return P.frame(P.T_STATUS, S.encode_status(**kw))


class Decoder(unittest.TestCase):
    def test_samples_unsynced_use_host_time(self):
        d = L.LinkDecoder()
        (ev,) = d.feed(block_frame(0, flags=P.BLOCK_FLAG_TIME_SYNC), host_utc_us=5_000_000, now_mono=1.0)
        self.assertEqual(ev.kind, "block")
        s = ev.samples
        self.assertEqual(len(s), 4)
        self.assertFalse(any(x.synced for x in s))  # no STATUS offset yet
        self.assertEqual(s[-1].utc_us, 5_000_000)
        self.assertEqual(s[0].utc_us, 5_000_000 - 3000)
        self.assertEqual([x.channel for x in s], [0, 1, 0, 1])
        self.assertAlmostEqual(s[2].volts, 2e-4, delta=1e-9)
        self.assertEqual(s[3].iadc, 103)

    def test_samples_synced_use_board_offset(self):
        d = L.LinkDecoder()
        d.feed(status_frame(sync_flags=1, offset_us=1_700_000_000_000_000, board_us=900_000, sync_age_ms=300), 0, 0.0)
        (ev,) = d.feed(block_frame(1, flags=P.BLOCK_FLAG_TIME_SYNC), host_utc_us=123, now_mono=1.0)
        self.assertTrue(all(x.synced for x in ev.samples))
        self.assertEqual(ev.samples[0].utc_us, 1_700_000_000_000_000 + 1_000_000)
        self.assertEqual(d.time.age_ms, 300)
        # a block taken without valid sync is unsynced even with an offset known
        (ev,) = d.feed(block_frame(2, flags=0), host_utc_us=9_000_000, now_mono=1.0)
        self.assertFalse(ev.samples[0].synced)

    def test_sequence_gaps_and_dropped_flag(self):
        d = L.LinkDecoder()
        data = block_frame(65533) + block_frame(65534) + block_frame(1, flags=P.BLOCK_FLAG_DROPPED) + block_frame(2)
        d.feed(data, 0, 0.0)
        c = d.counters
        self.assertEqual(c.blocks, 4)
        self.assertEqual(c.blocks_lost, 2)  # 65535 and 0 across the wrap
        self.assertEqual(c.dropped_flags, 1)
        self.assertAlmostEqual(c.loss_pct, 100 * 2 / 6)
        # a board restart (board_us going backwards) does not count as loss
        d.feed(status_frame(board_us=10_000_000), 0, 0.0)
        d.feed(status_frame(board_us=1_000), 0, 0.0)
        d.feed(block_frame(0), 0, 0.0)
        self.assertEqual(d.counters.blocks_lost, 2)

    def test_corrupt_frames_counted_not_fatal(self):
        d = L.LinkDecoder()
        good = block_frame(0)
        bad = bytearray(block_frame(1))
        bad[10] ^= 0xFF
        evs = d.feed(bytes(bad) + good + P.frame(0x7F, b"x") + P.frame(P.T_DATA_BLOCK, b"\0" * 5), 0, 0.0)
        self.assertEqual([e.kind for e in evs], ["block"])
        self.assertGreater(d.rejected, 0)
        self.assertEqual(d.counters.unknown_frames, 1)
        self.assertEqual(d.counters.decode_errors, 1)


class Rows(unittest.TestCase):
    def test_columns_and_last_known_channels(self):
        rb = R.RowBuilder()
        s0 = L.Sample(1_764_000_000_123_456, True, 42, 7, 0, 0, 1e-4, 1500)
        s1 = L.Sample(1_764_000_000_125_000, False, 43, 7, 1, 1, 2e-4, 1501)
        line0 = rb.line(s0, float("nan"), 840.5, 2, 3)
        rb.mcu_temp_c, rb.adc_temp_c = 31.54, -2.0
        line1 = rb.line(s1, 31.25, 841.0, 2, 3)
        f0 = dict(zip(R.CSV_COLUMNS, line0.strip().split(",")))
        f1 = dict(zip(R.CSV_COLUMNS, line1.strip().split(",")))
        self.assertEqual(f0["utc_iso"], "2025-11-24T16:00:00.123456Z")
        self.assertEqual(f0["utc_epoch_s"], "1764000000.123456")
        self.assertEqual((f0["time_synced"], f1["time_synced"]), ("1", "0"))
        self.assertEqual(f0["ch1_v"], "")
        self.assertEqual(f0["load_kg"], "")
        self.assertAlmostEqual(float(f1["ch0_v"]), 1e-4)  # carried
        self.assertAlmostEqual(float(f1["ch1_v"]), 2e-4)
        self.assertEqual((f1["ad_channel"], f1["block_seq"], f1["pressure_raw"], f1["state"], f1["outputs"]),
                         ("1", "7", "1501", "2", "3"))
        self.assertEqual((f0["mcu_temp_c"], f0["adc_temp_c"]), ("", ""))          # no STATUS yet
        self.assertEqual((f1["mcu_temp_c"], f1["adc_temp_c"]), ("31.5", "-2.0"))
        self.assertEqual(len(R.CSV_COLUMNS), 18)
        self.assertEqual(line0.count(","), 17)


class Spooler(unittest.TestCase):
    def test_session_writes_header_and_rows(self):
        with tempfile.TemporaryDirectory() as d:
            sp = R.CsvSpooler(Path(d) / "spool.db")
            sp.start()
            out = Path(d) / "s.csv"
            sp.start_session(out)
            sp.enqueue_lines([f"line{i}\n" for i in range(100)])
            sp.stop_session()
            sp.stop()
            sp.cleanup_storage()
            text = out.read_text().splitlines()
            self.assertEqual(text[0], ",".join(R.CSV_COLUMNS))
            self.assertEqual(len(text), 101)
            self.assertEqual(sp.snapshot()["rows"], 100)
            self.assertFalse((Path(d) / "spool.db").exists())

    def test_recovers_unflushed_rows(self):
        import sqlite3
        with tempfile.TemporaryDirectory() as d:
            db = Path(d) / "spool.db"
            out = Path(d) / "crash.csv"
            conn = sqlite3.connect(db)
            R.CsvSpooler._init_db(conn)
            conn.execute("INSERT INTO sessions(csv_path, started_at) VALUES (?, 'x');", (str(out),))
            conn.executemany("INSERT INTO rows(session_id, line) VALUES (1, ?);", [("a\n",), ("b\n",)])
            conn.commit()
            conn.close()
            sp = R.CsvSpooler(db)
            sp.start()
            sp.stop()
            self.assertEqual(out.read_text().splitlines()[1:], ["a", "b"])


class Launch(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.t = [0.0]
        self.events = []
        self.rec = R.LaunchRecorder(Path(self.dir.name), clock=lambda: self.t[0],
                                    utc_now=lambda: 1_764_000_000.0 + self.t[0],
                                    on_event=lambda k, m, e: self.events.append(k))
        self.board_us = 0

    def tearDown(self):
        self.rec.close()
        self.dir.cleanup()

    def feed(self, seconds, rate=100):
        for _ in range(int(seconds * 10)):
            items = []
            for _ in range(rate // 10):
                self.board_us += 1_000_000 // rate
                items.append((self.board_us, f"{self.board_us}\n"))
            self.rec.add_lines(items)
            self.t[0] += 0.1
            self.rec.tick()

    def test_pre_roll_live_and_drain(self):
        self.assertEqual(self.rec.label, "Launch file armed")
        self.feed(30)
        self.rec.trigger("igniter ON acknowledged")
        self.assertEqual(self.rec.label, "Launch file open")
        path = self.rec.path
        self.assertTrue(path.name.startswith("HTF_LAUNCH_20251124_160030_001"))
        self.rec.on_state(1)
        self.feed(10)
        self.rec.on_state(4)
        self.assertEqual(self.rec.label, "Window ended; draining")
        self.feed(19.5)
        self.assertEqual(self.rec.phase, R.DRAINING)
        self.feed(1)
        self.assertEqual(self.rec.label, f"Launch file closed: {path.name}")
        self.assertEqual(self.rec.phase, R.CLOSED)  # board still Complete
        self.rec.on_state(0)
        self.assertEqual(self.rec.phase, R.ARMED)
        lines = path.read_text().splitlines()
        self.assertEqual(lines[0], ",".join(R.CSV_COLUMNS))
        stamps = [int(x) for x in lines[1:]]
        self.assertEqual(stamps, sorted(stamps))
        self.assertAlmostEqual((stamps[-1] - stamps[0]) / 1e6, 15 + 10 + 20, delta=0.3)
        self.assertEqual(self.events, ["launch_file_open", "launch_file_close"])

    def test_state_leaving_idle_triggers_and_cap(self):
        self.feed(2)
        self.rec.on_state(2)
        self.assertEqual(self.rec.phase, R.OPEN)
        self.feed(121)
        self.assertEqual(self.rec.phase, R.CLOSED)
        self.assertIn("cap", self.rec.close_reason)
        # still firing after the cap: no new file until the board is Idle again
        self.rec.on_state(3)
        self.assertEqual(self.rec.phase, R.CLOSED)
        self.rec.on_state(0)
        self.rec.on_state(1)
        self.assertEqual(self.rec.phase, R.OPEN)
        self.assertTrue(self.rec.path.name.endswith("_001.csv") or self.rec.path.name.endswith("_002.csv"))

    def test_back_to_firing_cancels_drain(self):
        self.rec.on_state(1)
        self.rec.on_state(0)
        self.assertEqual(self.rec.phase, R.DRAINING)
        self.feed(5)
        self.rec.on_state(1)
        self.assertEqual(self.rec.phase, R.OPEN)
        self.feed(25)
        self.assertEqual(self.rec.phase, R.OPEN)


if __name__ == "__main__":
    unittest.main()
