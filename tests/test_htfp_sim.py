"""The simulator's Python block encoder and board model."""
import random
import struct
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ui" / "UI"))

import htfp_protocol as P  # noqa: E402
import htfp_sim as S  # noqa: E402


class FakeClock:
    def __init__(self, t: float = 0.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t


def decode_all(data: bytes):
    return list(P.FrameReader().feed(data))


class EncoderRoundTrip(unittest.TestCase):
    def check(self, channel, code, iadc, *, seq=7, t0=123_456_789, span=40_000, flags=4, fs=2):
        payload = S.encode_block(seq, t0, t0 + span, flags, fs, channel, code, iadc)
        ((ftype, got),) = decode_all(P.frame(P.T_DATA_BLOCK, payload))
        self.assertEqual(ftype, P.T_DATA_BLOCK)
        b = P.decode_block(got)
        self.assertEqual((b.seq, b.t_first_us, b.span_us, b.flags, b.ad_fs), (seq, t0, span, flags, fs))
        self.assertEqual(b.channel, list(channel))
        self.assertEqual(b.code, list(code))
        self.assertEqual(b.iadc, list(iadc))

    def test_random_blocks(self):
        rng = random.Random(3)
        for trial in range(300):
            n = rng.randint(1, 48)
            amp = rng.choice([0, 3, 200, 50_000, 0xFFFFFF])
            channel = [rng.choice([0, 1]) if trial % 3 else i & 1 for i in range(n)]
            base = rng.randint(0, 0xFFFFFF)
            code = [(base + rng.randint(-amp, amp)) & 0xFFFFFF for _ in range(n)]
            iadc = [rng.randint(0, 4095) if trial % 2 else 1000 + rng.randint(-3, 3) for _ in range(n)]
            with self.subTest(trial=trial):
                self.check(channel, code, iadc)

    def test_extremes_and_single_conversion(self):
        self.check([1], [0xFFFFFF], [4095])
        self.check([0, 1] * 24, [0, 0xFFFFFF] * 24, [0, 4095] * 24)  # escape path every delta
        self.check([3, 2, 1, 0], [5, 6, 7, 8], [1, 1, 1, 1])

    def test_matches_the_c_encoder_byte_for_byte(self):
        try:
            from test_htfp_protocol import build_vectors
        except ImportError:  # pragma: no cover
            sys.path.insert(0, str(Path(__file__).parent))
            from test_htfp_protocol import build_vectors
        for v in build_vectors():
            with self.subTest(v["name"]):
                payload = S.encode_block(v["seq"], v["t_first_us"], v["t_last_us"], v["flags"], v["ad_fs"],
                                         v["channel"], v["code"], v["iadc"])
                self.assertEqual(P.frame(P.T_DATA_BLOCK, payload).hex(), v["frame"])

    def test_volts_code_inverse(self):
        for volts in (-0.02, -1e-4, 0.0, 3.3e-5, 0.0123):
            self.assertAlmostEqual(P.ad_code_to_volts(S.volts_to_ad_code(volts)), volts, delta=2e-9)

    def test_status_hello_ack_encoders(self):
        st = P.decode_status(S.encode_status(state=2, outputs=3, sync_flags=1, offset_us=-7, battery_v=12.5,
                                             mcu_temp_c=None, adc_temp_c=25.3, radio_result=2))
        self.assertEqual((st.state, st.outputs, st.offset_us, st.radio_result), (2, 3, -7, 2))
        self.assertIsNone(st.mcu_temp_c)
        self.assertAlmostEqual(st.adc_temp_c, 25.3)
        h = P.decode_hello(S.encode_hello(2, 1, 1, 115200, "htfp-sik-250k"))
        self.assertEqual((h.fw_major, h.fw_minor, h.baud, h.profile), (2, 1, 115200, "htfp-sik-250k"))
        a = P.decode_ack(S.encode_ack(9, "T", True, 0, 0))
        self.assertEqual((a.seq, a.cmd, a.pin_on), (9, "T", True))


class Board(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.utc = [1_764_000_000_000_000]
        self.board = S.SimBoard(clock=self.clock, utc_us=lambda: self.utc[0], seed=5)

    def run_for(self, seconds: float, dt: float = 0.05):
        frames = []
        steps = int(round(seconds / dt))
        for _ in range(steps):
            self.clock.t += dt
            self.utc[0] += int(dt * 1e6)
            frames += decode_all(self.board.read())
        return frames

    def statuses(self, frames):
        return [P.decode_status(p) for t, p in frames if t == P.T_STATUS]

    def test_streams_blocks_status_and_hello(self):
        frames = self.run_for(2.0)
        kinds = {t for t, _ in frames}
        self.assertTrue({P.T_DATA_BLOCK, P.T_STATUS, P.T_HELLO} <= kinds)
        blocks = [P.decode_block(p) for t, p in frames if t == P.T_DATA_BLOCK]
        n = sum(b.n for b in blocks)
        self.assertAlmostEqual(n / 2.0, 600, delta=40)
        self.assertEqual([b.seq for b in blocks], list(range(len(blocks))))
        self.assertTrue(all(b.channel[i] != b.channel[i + 1] for b in blocks for i in range(b.n - 1)))

    def test_firing_sequence(self):
        self.run_for(0.5)
        self.board.write(P.encode_command(5, "I", True))
        frames = self.run_for(0.2)
        acks = [P.decode_ack(p) for t, p in frames if t == P.T_ACK]
        self.assertEqual((acks[0].seq, acks[0].cmd, acks[0].pin_on, acks[0].state), (5, "I", True, 1))
        timeline = []
        for _ in range(140):
            for t, p in self.run_for(0.1):
                if t == P.T_STATUS:
                    s = P.decode_status(p)
                    if not timeline or timeline[-1][0] != s.state:
                        timeline.append((s.state, s.outputs, s.fire_ms))
                if t == P.T_ACK:
                    a = P.decode_ack(p)
                    self.assertEqual(a.seq, 0)
        states = [s for s, _, _ in timeline]
        self.assertEqual(states, [1, 2, 3, 4, 0])
        _, out2, ms2 = timeline[1]
        self.assertEqual(out2 & 3, 3)  # igniter + pilot
        self.assertAlmostEqual(ms2 / 1000, 5.0, delta=0.3)
        self.assertEqual(timeline[2][1] & 3, 1)  # pilot closed, igniter on
        self.assertAlmostEqual(timeline[2][2] / 1000, 6.5, delta=0.3)
        self.assertEqual(timeline[3][1] & 3, 0)  # igniter off at complete

    def test_igniter_off_aborts(self):
        self.board.write(P.encode_command(1, "I", True))
        self.run_for(5.5)
        self.board.write(P.encode_command(2, "I", False))
        st = self.statuses(self.run_for(0.3))[-1]
        self.assertEqual((st.state, st.outputs), (0, 0))

    def test_time_sync_offset(self):
        offset = 1_764_000_000_000_000
        for _ in range(5):
            self.run_for(1.0)
            self.board.write(P.encode_time_sync(self.utc[0]))
        st = self.statuses(self.run_for(0.4))[-1]
        self.assertTrue(st.time_synced)
        # utc = board_us + offset, within the simulated radio latency
        self.assertAlmostEqual(st.board_us + st.offset_us, self.utc[0], delta=10_000)
        self.assertLess(abs(st.offset_us - offset), 10_000)

    def test_config_only_when_idle(self):
        self.board.write(P.encode_config(4))
        self.run_for(0.1)
        self.assertEqual(self.board.ad_fs, 4)
        self.board.write(P.encode_command(1, "I", True))
        self.run_for(0.1)
        self.board.write(P.encode_config(1))
        self.run_for(0.1)
        self.assertEqual(self.board.ad_fs, 4)

    def test_loss_sets_dropped_flag_and_gaps(self):
        board = S.SimBoard(clock=self.clock, loss=0.3, seed=2)
        frames = []
        for _ in range(40):
            self.clock.t += 0.05
            frames += decode_all(board.read())
        blocks = [P.decode_block(p) for t, p in frames if t == P.T_DATA_BLOCK]
        seqs = [b.seq for b in blocks]
        self.assertTrue(any(b - a > 1 for a, b in zip(seqs, seqs[1:])))
        for a, b in zip(blocks, blocks[1:]):
            if b.seq - a.seq > 1:
                self.assertTrue(b.flags & P.BLOCK_FLAG_DROPPED)


if __name__ == "__main__":
    unittest.main()
