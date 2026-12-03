# HTFP link protocol (v2)

The hybrid test-fire package (HTFP) board and the HTFP UI talk over a pair of
RFD900 radios running **SiK point-to-point firmware** (synchronous TDM pair, not
the RFD Async mesh firmware the rocket network uses). The same framed stream
can also be read from a serial cable for bench work.

Data rate is the driver, range is not: the radios run the highest air rate with
ECC, MAVLink framing and opportunistic resend off, and the board sends
lossless-compressed sample blocks. Every frame is self-contained, so a lost
frame is a gap, never a desync.

## Radio profile (`config/rfd-profile.json`)

One file, read by both ends:

- the firmware build turns it into `rfd_profile.h` (`firmware/scripts/rfd_profile.py`)
  and the board checks its local modem once per boot;
- the UI loads it and checks its local modem each time it opens the port.

The check is the same on both ends (the same steps the ground-station
repositories use for their Async modems, adapted to SiK):

1. Find the modem: at the profile baud, then the other bauds the profile lists
   (`probe_bauds`), send `+++` with 1.1 s of silence on both sides and wait for `OK`.
2. `ATI` (firmware banner, must contain `SiK`), `ATI5` (parameter list,
   lines `S<n>:<NAME>=<value>`). Registers are matched **by name**, never by
   number, because RFD900 SiK builds number them differently.
3. For every name in `targets` whose value differs: `ATS<n>=<value>`, expect `OK`.
4. If anything changed: `AT&W`, `ATZ` (the modem restarts at the new serial
   speed), then repeat 1-2 at the profile baud and verify every target.
   Otherwise `ATO`.
5. The result is one of: `ok` (already matched), `fixed` (written and
   verified), `no_modem`, `not_sik`, `mismatch` (a write or the verify failed).
   The board reports it in STATUS; the UI shows both ends.

Both radios must end up with the same targets: SiK only links two modems with
the same `NETID`, `AIR_SPEED`, `ECC`, `MIN_FREQ`/`MAX_FREQ`/`NUM_CHANNELS` and
`MAX_WINDOW`.

## Framing (both directions)

```
0xA5 0x5A | type u8 | len u16 | payload[len] | crc u16
```

Little-endian throughout. `crc` is CRC-16/CCITT-FALSE (poly 0x1021, init
0xFFFF, no reflection, no xor-out) over `type`, `len` and `payload`. A reader
that sees a bad CRC or an impossible length discards the first `0xA5` and
scans for the next sync pair. `len` is at most 512.

| type | direction | name |
|---|---|---|
| 0x01 | board → UI | DATA_BLOCK |
| 0x02 | board → UI | STATUS |
| 0x03 | board → UI | ACK |
| 0x04 | board → UI | HELLO |
| 0x81 | UI → board | COMMAND |
| 0x82 | UI → board | TIME_SYNC |
| 0x83 | UI → board | CONFIG |

## Board time and time sync

The board keeps a 64-bit microsecond counter, `board_us`, from boot.

TIME_SYNC is one-way: the UI sends its UTC time about once a second and never
waits for a reply. For each one the board takes
`sample = utc_us − board_us_at_receive`. The radio only ever adds delay, so the
largest sample over the last 16 is the best estimate of the offset (the one
with the shortest path). `utc = board_us + offset_us`. The board reports the
offset, its age and whether it is valid in STATUS, and flags each DATA_BLOCK
taken while it was valid. Accuracy is the radio's minimum latency jitter (a few
ms with SiK), which is the "basic" level wanted here.

## DATA_BLOCK (0x01)

| off | type | field |
|---|---|---|
| 0 | u16 | block sequence (wraps) |
| 2 | u64 | `board_us` of the first conversion |
| 10 | u32 | µs from the first to the last conversion |
| 14 | u8 | n, conversions in the block (1..48) |
| 15 | u8 | flags: 1 AD7193 error status seen, 2 blocks were dropped before this one, 4 time sync valid, 8 no pressure stream (tank PT turned off) |
| 16 | u16 | AD7193 FS (filter word; output rate depends on it) |
| 18 | ... | bitstream |

The bitstream is MSB-first and padded with zeros to a whole byte:

1. n channel ids, 2 bits each: the AD7193 channel of each conversion
   (0 = CH0, 1 = CH1).
2. For each AD7193 channel 0..3 that appears, in channel order: a **stream** of
   that channel's raw 24-bit codes, in conversion order (width 24).
3. Unless flag 8 is set: a stream of the STM32 ADC pressure reading taken at
   each conversion (n values, width 12). The UI turns the tank PT off (CONFIG)
   when the valve board provides the tank pressure.

A stream of m values of width w:

- the first value, w bits;
- if m > 1: k (5 bits), then for each of the m−1 deltas
  `d = v[i] − v[i−1]`, `z = (d << 1) ^ (d >> 31)` (zigzag):
  - `q = z >> k`; if `q < 16`: q one bits, a zero bit, then the low k bits of z;
  - otherwise the escape: 16 one bits, then z in w+1 bits.

The encoder picks k (0..w) per stream to minimise the stream's size.

Conversion i of the block happened at
`t_first + span × i / (n − 1)` (the AD7193 converts at a fixed rate).

Raw code to volts at the ADC pins, as the old firmware did (bipolar, gain 128,
3.3 V reference, sign inverted for the bridge wiring):
`volts = −((code / 2^23) − 1) × 3.3 / 128`.

## STATUS (0x02), 5 Hz, 61 bytes

| off | type | field |
|---|---|---|
| 0 | u8 | protocol version (2) |
| 1 | u8 | state: 0 idle, 1 firing (igniter on, waiting for pilot), 2 pilot open, 3 pilot closed (igniter still on), 4 complete |
| 2 | u8 | outputs read back from the pins: 1 igniter, 2 pilot, 4 tanks, 8 spare |
| 3 | u8 | time sync flags: 1 valid |
| 4 | u64 | `board_us` now |
| 12 | i64 | offset µs (`utc = board_us + offset`), 0 when not valid |
| 20 | u32 | ms since the last TIME_SYNC (0xFFFFFFFF never) |
| 24 | u32 | ms since the igniter was fired (0 when idle) |
| 28 | u16 | battery mV |
| 30 | i16 | STM32 die temperature, 0.1 °C (0x7FFF unknown) |
| 32 | i16 | AD7193 die temperature, 0.1 °C (0x7FFF unknown) |
| 34 | u16 | STM32 VDDA mV (from VREFINT) |
| 36 | u32 | blocks sent |
| 40 | u32 | blocks dropped (TX buffer full) |
| 44 | u32 | bytes queued for TX |
| 48 | u16 | frames received |
| 50 | u16 | frames rejected (CRC / length / unknown) |
| 52 | u16 | commands executed |
| 54 | u16 | AD7193 error conversions |
| 56 | u16 | AD7193 FS |
| 58 | u8 | radio check result: 0 not run, 1 ok, 2 fixed, 3 no modem, 4 not SiK, 5 mismatch |
| 59 | u8 | AD7193 restarts (watchdog) |
| 60 | u8 | configuration flags: 1 tank pressure stream off |

## ACK (0x03)

| off | type | field |
|---|---|---|
| 0 | u8 | command sequence (echoed) |
| 1 | u8 | command (`I`, `P`, `T`, `S`) |
| 2 | u8 | pin state read back (0/1) |
| 3 | u8 | result: 0 done, 1 unknown command, 2 bad value |
| 4 | u8 | state after the command |

The board also sends an unsolicited ACK (sequence 0) when the firing sequence
changes the pilot or igniter by itself.

## HELLO (0x04), at boot and every 10 s

| off | type | field |
|---|---|---|
| 0 | u8 | protocol version (2) |
| 1 | u8 | firmware major |
| 2 | u8 | firmware minor |
| 3 | u8 | radio check result (as STATUS) |
| 4 | u32 | serial baud in use |
| 8 | char[16] | radio profile name, NUL padded |

## COMMAND (0x81)

| off | type | field |
|---|---|---|
| 0 | u8 | sequence (1..255, echoed in the ACK) |
| 1 | u8 | `I` igniter (fires the sequence), `P` pilot, `T` tanks, `S` spare |
| 2 | u8 | 1 on, 2 off (`I` off aborts the sequence) |

## TIME_SYNC (0x82)

| off | type | field |
|---|---|---|
| 0 | u64 | UTC µs since the Unix epoch at send |

## CONFIG (0x83)

| off | type | field |
|---|---|---|
| 0 | u16 | AD7193 FS (1..1023; lower is faster and noisier; 0 keeps the current FS) |
| 2 | u8 | optional flags: 1 tank pressure stream off (absent: unchanged) |

Refused while the firing sequence runs. Changing FS restarts the AD7193
(about 0.9 s without samples); changing only the flags does not.

## Throughput

At 115200 baud the serial side carries 11.5 kB/s. At the default FS 2 the
AD7193 makes about 600 conversions/s; compressed they take roughly 1–2 kB/s
(about 9–12 bits per load-cell sample and 3–5 per pressure sample, plus about
30 bytes per block), so FS 1 (≈1200 conversions/s) also fits with room for
STATUS. The old link sent 22-byte packets and topped out at ~200 per second.
