# HTFP UI

Desktop UI for the hybrid test-fire package (HTFP): live load cell and tank
pressure, board state and outputs, commands, recording, launch files and
calibration. It talks to the board over a pair of RFD900 radios (SiK) or a
serial cable using link protocol v2 ([`docs/link-protocol.md`](../docs/link-protocol.md)).

## Setup and running

```sh
pip install -r requirements.txt          # PyQt6, pyqtgraph, pyserial (numpy comes with pyqtgraph)
cd UI
python3 main.py --port /dev/tty.usbserial-XXXX
python3 main.py dummy                    # simulator, no hardware
```

| option | default | |
|---|---|---|
| `--port` (or positional) | `$ANALOG_TEARS_PORT` | serial port of the local RFD900 or a direct cable; `dummy` / `test` runs the simulator |
| `--baud` | the profile's `serial_baud` (115200) | also `$ANALOG_TEARS_BAUD` |
| `--no-radio-check` | off | do not check or configure the local radio |
| `--radio-profile` | `../../config/rfd-profile.json` | SiK profile both ends check |
| `--csv` | `UI/Data/HTF_Data.csv` | default session file name |
| `--calibration` | `UI/loadcell_calibration.json` | calibration file |
| `--sim-rate-hz`, `--sim-loss` | 1200/FS, 0 | simulator conversion rate and block loss fraction |

`set_igniter_password.py` sets the igniter password (PBKDF2 in `igniter_auth.json`).
Igniter ON asks for it, asks for confirmation, and starts session recording if
it is not running.

## Simulator

`dummy`/`test` replaces the serial port with `htfp_sim.SimBoard`: it streams
real v2 frames (the block encoder is a byte-exact Python mirror of
`firmware/Core/Src/htfp_codec.c`), STATUS at 5 Hz and HELLO every 10 s, answers
commands with ACKs, applies CONFIG and estimates its UTC offset from the UI's
TIME_SYNC with simulated radio latency. Igniter ON runs the firing sequence:
state 1 firing, 2 pilot open at 5 s, 3 pilot closed at 6.5 s, igniter off and
4 complete at 10 s, Idle 2 s later, with a simulated thrust and tank-pressure
curve. The radio check is skipped.

## Radio check

When a real port opens the UI checks its local RFD900 against
`config/rfd-profile.json` (`rfd_modem.py`), the same steps the board runs at
boot: `+++` with the guard silence at the profile baud and then the
`probe_bauds`, `ATI` must say `SiK`, `ATI5` registers are matched by name,
differing targets are written (`ATS<n>=`), saved and the modem rebooted
(`AT&W`, `ATZ`), then verified at the profile baud. The header shows the
result for both ends: **UI radio** (ok / fixed / no modem / not SiK / mismatch /
skipped) and **Board radio** (from STATUS/HELLO). With no modem (a direct cable)
the port stays at `--baud`.

## Header and status strip

Board state and the time since the igniter, outputs I/P/T/S as read back by
the board, link LIVE/STALE/NO DATA, link rate (bytes/s, blocks/s),
samples/s, data loss (missing block sequence numbers; `drop` counts blocks the
board flagged as dropped before sending), last frame age, time sync
(synced/unsynced, offset in the tooltip) and its age, both radio checks,
battery, STM32 and AD7193 temperatures, VDDA, AD7193 FS and firmware version.

Commands get a rolling sequence number 1..255 and are matched to their ACK; no
ACK within 2 s shows "ACK timeout". The board's own sequence ACKs (sequence 0)
update the output indicators. The AD7193 FS (1..1023, default 2) can be changed
only while the board is Idle.

## Time

The UI sends TIME_SYNC (UTC µs) once a second while the port is open and never
waits for a reply. Samples taken while the board reports a valid sync are
stamped `utc = board_us + offset_us` from STATUS; otherwise the host receive
time stands in for the block's last conversion and the rows are marked
`time_synced = 0`.

## Recording

**Session recording** (Start / Pause / Stop / Save last 10 s): rows go to a
SQLite journal (`Data/save_spool_v2.db`) and are appended to the CSV every
0.25 s; a crash loses nothing that reached the journal and unfinished sessions
are flushed on the next start. A JSONL event log is written next to the CSV
(`<csv>.events.log`: commands, ACKs, radio check, calibration, launch files…).
The card shows Writing / Paused / Off, rows, bytes, last write age and write
errors.

**Launch files** (the DAQ's idea, done UI-side because the board has no
storage) run independently of the session: a 15 s pre-roll ring is always
filled ("Launch file armed"); when the igniter ON command is acknowledged or the
board leaves Idle, `Data/LAUNCH/HTF_LAUNCH_<UTC YYYYMMDD_HHMMSS>_<n>.csv` is
opened with the pre-roll and written live ("Launch file open"). When the board
is back to Idle/Complete the file stays open 20 s ("Window ended; draining")
and then closes ("Launch file closed: <name>"); 120 s is a hard cap. Opens and
closes go to the session event log and `Data/LAUNCH/launch_events.log`.

### CSV columns (session and launch files)

One row per AD7193 conversion (≈600/s at FS 2).

| column | |
|---|---|
| `utc_iso` | UTC time, ISO 8601 with µs |
| `utc_epoch_s` | the same as Unix seconds, 6 decimals |
| `time_synced` | 1 when stamped from the board offset, 0 when host receive time |
| `board_us` | board microsecond clock at the conversion |
| `block_seq` | DATA_BLOCK sequence number |
| `ad_channel` | AD7193 channel of this conversion (0 or 1) |
| `ch0_v`, `ch1_v` | AD7193 pin volts, last known value of each channel |
| `kg1000_kg` | calibrated 1000 kg cell (ch1) |
| `kg50_kg` | calibrated 50 kg cell (ch0) |
| `load_kg` | the 1000 kg reading: `kg1000_kg + max(0, −kg50_kg)`. The rocket hangs from the 50 kg cell and thrust unloads it fully before the 1000 kg cell takes load, so a negative KG50 counts toward it (as the ground station and DAQ count it); empty when ch1 is uncalibrated |
| `pressure_raw` | STM32 12-bit tank pressure reading at this conversion |
| `pressure_psi` | calibrated pressure (empty when uncalibrated) |
| `state` | board state: 0 idle, 1 firing, 2 pilot open, 3 pilot closed, 4 complete |
| `outputs` | read-back outputs bit mask: 1 igniter, 2 pilot, 4 tanks, 8 spare |

## Calibration

"Open calibration" opens the calibration window (`calibration_gui.py`; also
runs standalone without live data: `python3 calibration_gui.py [file]`). It is
the ground station's calibration tab without temperature compensation and
takes samples from the radio worker in-process.

- Sensors: **1000 kg load cell** (AD7193 ch1, volts → kg), **Tank pressure**
  (STM32 counts → psi) and the **50 kg load cell** on ch0 (volts → kg; tare it with the rocket hanging empty, so thrust unloading reads negative).
  Load-cell readings are shown and entered in mV and stored in volts.
- Guided sequence: Low → High (zero first, then add weights) or High → Low
  (heaviest first, then "Finish at zero"). "New sequence…" needs the "I
  understand this will replace…" box and wipes the channel on its first
  capture; "Continue existing…" adds points; reusing a mass replaces that point.
  The zero is stored as `zero_raw` (a tare), not as a 0 kg point.
- Capture: 200 distinct samples (1..5000 in Advanced), aborted after 2 s
  without a new sample. Rejected when any sample is at a rail, more than 10 %
  are outliers (median ± max(3.5·MAD, floor)), the MAD is over the sensor's
  limit, or the mean of the last third differs from the first third by more
  than the settle limit; the value is a 12 % trimmed mean.

  | sensor | rails | max MAD | max settle (editable) |
  |---|---|---|---|
  | ch1 / ch0 | \|V\| ≥ 0.98 × 3.3 V/128 (25.3 mV) | 16 µV | 4 µV |
  | tank pressure | ≤ 0 or ≥ 4095 counts | 8 counts | 4 counts |

  The load-cell limits are the ground station's KG1000 limits translated by kg
  equivalent (GS: 4.34 mV ≈ 2.4 kg and 1 mV ≈ 0.55 kg; here ~154 745 kg/V, so
  2.4 kg ≈ 16 µV and 0.55 kg ≈ 4 µV).
- Fits: linear, parabolic, cubic, quartic, each free or through the zero
  (`_zero`), and "best" = lowest AIC (n·ln(SSE/n) + 2k), as the GS. The value is
  f(raw) − f(zero_raw). The table shows each point's residual and warns when a
  step's sensitivity is outside 0.8–1.25× the least-squares slope.
- Advanced: regression and Refit, "Preserve regression when changing zero
  point" (shifts all points by the zero change), manual points, zero capture,
  Reset channel, manual linear m/b.
- Edits are a local draft, autosaved to `<file>.draft.json` and restored after a
  crash, until Save. Save writes only the selected sensor, bumps `revision`,
  refuses if the file's revision changed since it was loaded, and keeps the
  previous file in `calibration_backups/`. The main window reloads it.

File format (version 2, the GS shape without thermal data):

```json
{"version": 2, "revision": 3, "weights_kg": [0.0, 20.4],
 "extra_channels": {"ch1": {"linear": {"m": 154745.2, "b": 19.34}, "zero_raw": -0.000125,
                            "points": [{"expected": 20.4, "raw": 2.18e-06}],
                            "fit": {"type": "linear", "a": null, "b": null, "c": null, "d": null, "e": null, "x0": -0.000125}}},
 "ch1": {}, "ch1_fit": {}, "ch1_zero_raw": -0.000125, "points_ch1": [], "iadc": {}, "...": "legacy mirrors"}
```

Version-1 files (the old editor's) are migrated on load without changing any
calibrated value: their ch1 readings are already AD7193 pin volts, the 0 kg
point that equals the stored zero becomes the tare, and polynomial fits take
`x0 = zero_raw` as the old loader evaluated them. The legacy `ch1*`/`iadc*`
fields are kept up to date for older tools.

## Code map

| file | |
|---|---|
| `main.py` | entry point and `RadioWorker` (port, radio check, decoding, commands, time sync, recording) |
| `gui.py` | main window |
| `calibration_gui.py` | calibration window |
| `theme.py` | GS design tokens, Qt stylesheet, plot theme |
| `htfp_protocol.py` | framing, block/STATUS/ACK/HELLO decoding, command encoding |
| `link.py` | samples, board time → UTC, loss counters |
| `radio.py` | serial port / simulator transport |
| `rfd_modem.py` | SiK radio check |
| `htfp_sim.py` | simulated board and the Python block encoder |
| `recording.py` | CSV rows, session spooler, launch files |
| `calibration.py` | calibration model, fits, capture checks, saving |

Tests live in `../tests` (see the repository README).

## Ground station link

Follows the GS contract (GroundStation26 `docs/integration/htfp-live-ingest.md`
and `docs/integration/external-board-sd-format.md`).

| Option | Use |
|---|---|
| `--gs http://<station>` (or `HTFP_GS_URL`) | the station |
| `--gs-upload-token-file` (or `HTFP_GS_UPLOAD_TOKEN`) | a board data upload token (`gsu1.…`, Admin › Board data upload tokens): live ingest, the launch clock from its replies, network time, launch-file upload |
| `--gs-token-file` (or `HTFP_GS_TOKEN`) | a `view_data` token: launch clock and network time only (polling) when there is no upload token |

Tokens are never logged.

- **Network time.** The UI keeps the GS network clock (shortest round trip of
  the last 10 replies) and sends the board's TIME_SYNC on it, so board
  timestamps are GS network UTC. Rows count as `time_source=network` once that
  clock has been good for 20 s (the board's sync window has followed it).
- **1000 kg load** (`load_kg`): the GS definition, `ui/UI/thrust_load.py`:
  `KG1000 + max(0, KG50_ref − KG50)`, KG50_ref the median KG50 over
  T0 − 3.0 … T0 − 0.2 s while T0 − 0.2 s ≤ t ≤ T0 + 20 s, else 0 (the tare).
  T0 is the GS launch clock's; without a GS the HTFP's own pilot-valve opening
  stands in. A stale KG50 (> 250 ms) makes the load invalid; an HTFP with no
  calibrated 50 kg cell uses the 1000 kg cell alone.
- **Launch file.** The GS launch opens it from T0 − 15 s (with the pre-roll)
  to T0 + 20 s, the DAQ's window, or later while the HTFP sequence runs; a GS
  clock reset keeps the window; a T0 that moves earlier moves the close. On
  close the UI writes `Data/LAUNCH/HTFP_LAUNCH_<n>.CSV` in the GS
  external-board SD format (`ui/UI/gs_sd_export.py`) and, with an upload
  token, uploads it (`POST /api/board_sd/uploads`; `pending` until the GS
  capture is saved, then matched automatically and merged into the burn
  report).
- **Live.** Every 150 ms the UI posts the new samples (1000 kg, 50 kg, load,
  tank psi) to `POST /api/ingest/live/HTFP`; an empty batch is the heartbeat.
  The GS shows them in Data › Loadcell › HTFP and records them.
- **HTFP PT.** The **HTFP PT** selector (or `--pt-role ox_tank|chamber|off`)
  says what the HTFP's PT measures:
  - **Ox tank PT** (default): live `tank_psi` and SD `tank_pressure_v`. The GS
    uses one tank PT per fire: the valve board PT when healthy, else the HTFP's.
  - **Chamber (CC) PT**: live `chamber_psi` with `"pressure_role": "chamber"`,
    SD `chamber_pressure_v` with `pressure_role=chamber`. The GS uses it as the
    chamber PT when no healthy DAQ chamber PT is present. It is never a tank
    candidate (`tank_pressure_disabled` is set).
  - **Off** (`--no-tank-pt` too): nothing is plugged into the HTFP. The board
    stops its PT stream, and the GS records the pressure as disabled at the
    source, not as a fault.

  Every role is display and record only on the GS. `pressure_role` is sent
  only for the chamber role, because stations older than the field refuse
  batches that carry it. The choice is saved in `ui/UI/htfp_ui_settings.json`
  (not committed) and restored at the next start; the flags override it. The
  board's stream change is applied while it is Idle.
- **No calibrated 50 kg cell.** Live batches say `kg50_absent` and leave out
  `kg50`, so `load_kg` = 1000 kg cell.
