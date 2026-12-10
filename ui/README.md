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
curve. The radio check is skipped. Fault injection (tests, rehearsal):
`sim.rail_channel(1, 0)` pins an AD7193 channel at a rail code with the ERR
bit set (the bench's open ch1), `sim.rail_channel(1, None)` releases it, and
`sim.pt_floating = True` makes the PT read like the unplugged J4 input
(~1350 counts ± 70).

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

## Live plots

Three plots on one time axis (the PT plot carries it; panning or zooming one
moves all three in time), each with its own y scale and its own Now / Max /
Min readouts over the plot window:

| plot | calibrated | Show raw |
|---|---|---|
| **50kg Load Cell** | `kg50_kg`, kg (ch0) | ch0 pin voltage, mV |
| **1000kg Load Cell: Weight / Thrust** | `load_kg`, kg (the 1000 kg cell with the KG50 unloading) | ch1 pin voltage, mV |
| **Tank / Chamber Pressure** (PT role) | psi | STM32 counts |

Load plots scale symmetrically about zero when calibrated and min..max in raw
mode; raw volts are shown in mV and recorded in V. A badge over each readout
group gives that sensor's health: **OK**, **NO DATA** (nothing on its channel
for 2 s while others arrive), **FAULT** / **RAILED** (the channel is in fault,
see below; RAILED when the AD7193 input sits at full scale), **RAILED** also
for a single reading at the rail, **BREAK ×N** (a load cell's signal broke off
N times and came back, see below), **NOT CALIBRATED**, **NEEDS ZERO** (the PT
calibration was never zeroed at ambient, below), **INVALID** (no calibrated
value, e.g. the 1000 kg load while the 50 kg cell is stale) or **OFF** (PT
role Off).

### No sensor / fault

Each input is checked continuously (`sensor_fault.py`). A reading is bad when:

| input | bad reading |
|---|---|
| 50 kg (ch0), 1000 kg (ch1) | AD7193 pin voltage at full scale, \|V\| ≥ 0.98 × 25.8 mV (the AD7193 clamps an out-of-range result to code 0 / 0xFFFFFF and sets its ERR bit; the board sends ERR per block, so a block with ERR and no railed conversion marks all its conversions bad) |
| PT | below 0.45 V or above 4.6 V at the transducer (0.5–4.5 V PT; 342 / 3496 counts at 760 counts per PT volt, from the bench's 1.70 V → 1.04 V at PA0), or, while the board is Idle, a block whose counts scatter more than 12 counts (standard deviation about the block's own straight line, so a ramp is not noise; a connected PT is within a few counts, the floating J4 input jumped ±70). In a fire noise neither raises nor clears a fault (a rough chamber PT is real): while the board is not Idle, and from 60 s before to 20 s after the ground station's T0, because the board stays Idle when the station fires. In that window a PT already in fault for noise keeps its warning, but its readings are recorded and sent |

A channel goes into **fault** after 0.5 s (and at least 10 readings) of bad
readings without a good one, and leaves it after 1 s (and 10) of good readings
without a bad one; board time, so radio bursts don't matter. While in fault:
its plot shows **"<sensor>: no sensor / fault"** with the reason, its readouts
show "—" and its badge FAULT or RAILED; Show raw still plots the raw channel
(mV or counts) so the wiring can be checked. Its calibrated column in the CSV
and launch files is empty (raw volts and counts are still written), and no
value of it goes to the ground station (a faulted 50 kg cell counts as not
fitted: `kg50_absent`, `load_kg` = 1000 kg cell). A single bad reading gets no
calibrated value either, before the fault qualifies. Start and end of every
fault are in the event log (`sensor_fault_start` / `sensor_fault_end`, with
channel and reason) and the footer.

A loose lead often opens for less than the 0.5 s a fault needs. Each time a load
cell that read clean for 1 s has a bad reading counts as one **break**: it goes
to the event log (`sensor_fault_break`) and the badge shows **BREAK ×N** until
it is clicked.

**Hardware note (J4 PT_IN):** the PT input has no pull-down, so with the PT
unplugged PA0 floats (the bench read 1284–1419 counts, ~728 psi). The noise
check catches that; the next board revision should add a pull-down (for
example 100 kΩ from PT_IN to GND, a suggestion only), so an open input reads
0 V and fails the range check outright.

With no 50 kg calibration loaded (the GS stream then says `kg50_absent` and
`load_kg` is the 1000 kg cell alone) the 50 kg plot shows **50 kg cell not
calibrated** instead of a curve and its readouts show "—". Show raw still plots
its ch0 volts, so a fitted but uncalibrated cell can be checked before
calibrating it. Without a 1000 kg calibration the 1000 kg plot likewise shows
**1000 kg cell not calibrated**. A fault (above) takes precedence over both.

Live curves are drawn with 1 px pens. Wider antialiased pens cost Qt about 100x more per frame (the GUI fell to ~1 fps at 1200 Hz); `tests/test_gui.py` fails if a live curve gets a wider pen or a full 10 s window takes more than 150 ms to repaint.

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
| `kg1000_kg` | calibrated 1000 kg cell (ch1); empty while ch1 is in fault or this reading is at the rail |
| `kg50_kg` | calibrated 50 kg cell (ch0); empty while ch0 is in fault |
| `load_kg` | the 1000 kg reading: `kg1000_kg + max(0, −kg50_kg)`. The rocket hangs from the 50 kg cell and thrust unloads it fully before the 1000 kg cell takes load, so a negative KG50 counts toward it (as the ground station and DAQ count it); empty when ch1 is uncalibrated |
| `pressure_raw` | STM32 12-bit tank pressure reading at this conversion |
| `pressure_psi` | calibrated pressure (empty when uncalibrated or the PT is in fault) |
| `state` | board state: 0 idle, 1 firing, 2 pilot open, 3 pilot closed, 4 complete |
| `outputs` | read-back outputs bit mask: 1 igniter, 2 pilot, 4 tanks, 8 spare |
| `mcu_temp_c`, `adc_temp_c` | STM32 and AD7193 chip temperature, °C, from the newest STATUS (empty when unknown) |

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
  Its Calibration section lists which channels the loaded file covers
  (1000 kg, 50 kg, PT); each load cell is calibrated and tared on its own.
- **PT zero at ambient.** A 0.5–4.5 V PT reads ~380 counts at 0 psig. A PT
  calibration that maps 0 counts to 0 psi (b = 0, as the committed file's
  m = 0.5618 psi/count, which reads ~214 psi at ambient) or reads more than
  25 psi at 380 counts was never zeroed: the main window's Calibration section
  shows "PT needs a zero at ambient", the PT badge says NEEDS ZERO, and the
  calibration window (Tank pressure) shows the same warning with **Capture
  ambient zero**. Vent the PT to ambient and press it: the capture becomes the
  tare and the stored points move with it, so the slope is kept (as "Preserve
  regression"). With no zero stored before, the capture joins the fit as a
  0 psi point instead (the status says so; check the fit).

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
| `sensor_fault.py` | per-channel fault detection (load-cell rail / ERR, PT range and noise, hysteresis), the PT zero check |
| `plot_overlay.py` | the "no sensor / fault", "not calibrated" boxes over the plots |
| `calibration_gui.py` | calibration window |
| `theme.py` | GS design tokens, Qt stylesheet, plot theme |
| `htfp_protocol.py` | framing, block/STATUS/ACK/HELLO decoding, command encoding |
| `link.py` | samples, board time → UTC, loss counters |
| `radio.py` | serial port / simulator transport |
| `rfd_modem.py` | SiK radio check |
| `htfp_sim.py` | simulated board and the Python block encoder |
| `recording.py` | CSV rows, session spooler, launch files |
| `calibration.py` | calibration model, fits, capture checks, saving |
| `gs_link.py` | ground station client: live ingest, launch clock, network time, uploads, TLS modes |
| `gs_pairing.py` | pairing (`POST /api/pairing/claim`), the 0600 pairing store, link setup from flags + pairing |
| `gs_panel.py` | the Ground station section and the Pair dialog |
| `gs_sd_export.py` | launch files in the GS external-board SD format |

Tests live in `../tests` (see the repository README).

## Ground station link

Follows the GS contract (GroundStation26 `docs/integration/htfp-live-ingest.md`
and `docs/integration/external-board-sd-format.md`). The HTFP only sends data
to the ground station (live samples and the launch files); the station never
sequences or controls the HTFP.

### Raw volts and the station's calibration

- **Raw volts.** To a station that lists `raw_volts` in its reply `features`,
  every live sample also carries `kg1000_v` and `kg50_v` (AD7193 pin volts)
  and `pt_v` (volts at the PT connector), also for a channel with no
  calibration or in fault: the station can calibrate the HTFP from them. An
  older station never sees these fields (it refuses unknown ones).
- **Chip temperatures.** To a station that lists `chip_temps`, every batch with
  samples also carries `mcu_temp_c` and `adc_temp_c` (°C, the STM32's and the
  AD7193's own sensors, not the load cells'), as known at its newest sample.
  An unknown one, or one outside -40 to 125, is left out.
- **The station owns the calibration.** A station that lists
  `htfp_calibration` names its HTFP calibration revision in every reply; on a
  new revision the UI fetches `GET /api/ingest/live/HTFP/calibration`
  (channels `htfp_kg1000`, `htfp_kg50`, `htfp_pt`, the calibration file's
  shape; the PT channel on connector volts) and applies it at once. A channel
  the station calibrates uses the station's; the others keep the local file
  (the PT: the fixed PX309 line). Batches computed with it say
  `calibration_revision`. The header's calibration line shows `station rN`
  for such a channel; local edits to it are not applied while the station has
  one.
- The last station calibration is kept in `Data/station_calibration.json`
  with its station URL and used from the start for that station (before it
  answers). Losing the station, or a station that drops the feature, changes
  nothing; pairing with another station uses that station's (or none).
- The field, route and feature names are the contract proposed to the station
  (2026-12-07) and live in `gs_link.py` (`RAW_FIELDS`, `HTFP_CAL_ROUTE`,
  `HTFP_CAL_REVISION_KEY`, `FEATURES`) and `calibration.py`
  (`STATION_CHANNELS`).

### Setting up the ground station link

1. **Pair.** In the GS app open **Settings › Ground Station › Pair extra
   hardware**; it shows an 8-character code (`XXXX-XXXX`). In the HTFP UI's
   **Ground station** section select **Pair with station…**, enter the
   station URL `http://<station>:3000`, the code (case and dashes do not
   matter) and a name for this HTFP (default: the host name), then **Pair**.
   Headless: `python3 main.py --gs http://<station>:3000 --gs-pair ABCD-EF12
   [--gs-device-name NAME]` pairs, prints the station and expiry, and exits.
2. **TLS.** Pairing over `http://<station>:3000` is the simple way: the
   station's reply carries its https certificate's SHA-256 fingerprint and
   https port, and the link then moves to `https://<station>:<https port>`
   pinned to that certificate (accepted only when the fingerprint matches,
   whatever its CA or host name). Untick **Then use https with the station's
   pinned certificate** to stay on http. Pairing over `https://` directly
   needs the station's CA (`--gs-ca-file`) or **Ignore certificate**; the
   certificate it used is then pinned.
3. **PT role.** Choose what the HTFP's PT measures (**HTFP PT** selector, or
   `--pt-role ox_tank|chamber|off`), below.
4. **Start.** With a pairing stored, start the UI without `--gs`: it streams
   to the paired station and uploads the launch files automatically. The
   status shows *connected; streaming starts when the station clock is settled
   (~20 s)* until the network clock has settled, then *streaming*.

The section shows the paired station and URL, the token's expiry (warned
within 7 days: **Re-pair…** with a new code), how the certificate is checked,
**Re-pair…** and **Forget** (removes the token; streaming and uploads stop).
The pairing (token, URL, fingerprint, station name, expiry) and this
machine's stable random `device_id` are stored in
`ui/UI/htfp_gs_pairing.json` with mode 0600 (not committed). The token is
never logged or shown.

**Certificate checks** for an `https://` station, in order:

| | when | |
|---|---|---|
| Ignore certificate (insecure) | the **Ignore station certificate** box (remembered) or `--gs-insecure-tls` | any certificate is accepted; a warning is shown and logged. Only for a station you cannot pair over http |
| Pinned | a pairing for that host with a fingerprint | accepted iff the leaf certificate's SHA-256 matches; a changed certificate shows "certificate does not match the paired station (re-pair?)" |
| Verified | otherwise | the system CAs, or `--gs-ca-file CA.pem` |

`http://` URLs have no certificate. The same rules apply to live streaming and
to the launch-file upload.

| Option | Use |
|---|---|
| `--gs http://<station>:3000` (or `HTFP_GS_URL`) | the station; without it the paired station is used |
| `--gs-pair CODE`, `--gs-device-name NAME` | pair headless with `--gs`, store it and exit |
| `--gs-forget` | forget the stored pairing and exit |
| `--gs-insecure-tls` | do not check the station's https certificate (insecure) |
| `--gs-ca-file CA.pem` | verify the station's https certificate against this CA |
| `--gs-upload-token-file` (or `HTFP_GS_UPLOAD_TOKEN`) | manual fallback: a board data upload token (`gsu1.…`, Admin › Board data upload tokens) instead of pairing; it wins over the paired token |
| `--gs-token-file` (or `HTFP_GS_TOKEN`) | a `view_data` token: launch clock and network time only (polling) when there is no upload token |

With `--gs` naming another host than the paired station, the pairing's token
and pin are not used.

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
  **Pacing:** the station takes at most 20 batches and 2500 samples per
  second. The UI sends at most 2000 samples/s (a token bucket with 0.2 s of
  credit, so no second carries more than 2400) and at most one batch per
  150 ms; a reply that advertises `limits: {batches_per_s, samples_per_s}`
  replaces those with 80 % of the station's figures (batches capped at 10/s).
  A backlog drains at that pace instead of 1000-sample batches.
  Backoff: after `429` ("GS rate limit; resending") or `503` ("GS recorder
  busy; resending") the UI keeps its buffer and resends after
  `retry_after_ms` (or `Retry-After`), else after 250 ms doubling up to 4 s.
  **Outages:** the buffer keeps every sample the station still takes, up to
  its `limits.max_late_ms` behind network time (30 s when the station does
  not say; 120 000 samples at most), and backfills it in time order once the
  station answers again (it drops what it already has). Older samples are
  dropped and counted (`too_late`); a full buffer drops the oldest (counted).
  The HTTP timeout is 5 s (the station's replies have taken 2.3 s).
- **Time check.** Samples count as GS network time (and stream) while the
  board's time agrees with the station's (`time_check.py`), judged per
  block from how late its newest sample arrives: within −250 ms..+1 s, or,
  once the UI's network clock has been steady for 140 s (every sync the
  board holds was sent on it), anything the station takes (−2 s up to its
  lateness limit), since then lateness is only the radio delivering late.
  Five blocks in a row flip it either way. (Before 2026-12-07 a radio running
  over 1 s behind stopped the stream and those samples were never sent: the
  station's 98 s and 110 s gaps that evening.)
- **GS link log.** `Data/gs_link.log` (always on, 2 MB × 5) has every GS
  status change, every time-check change with the lateness that caused it,
  the buffer depth and totals every 10 s, and dropped samples. After `409 stream_conflict`
  (another HTFP is already streaming to the station; only one at a time) it
  shows "another HTFP is streaming to this station; retrying", keeps its
  buffer and tries again after `retry_after_ms` (2 s). Launch-file uploads
  honour the same retry hints.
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
  `kg50`, so `load_kg` = 1000 kg cell. The SD launch file then says
  `kg50_absent=1` on its format line, does not declare `kg50_v` in its
  `# seds-sd-records` and `# channel=` lines, and has no `kg50_v` rows.
- **Station features.** The newer sample shape below goes only to a
  station whose ingest replies list it in `features`: `kg1000_absent` (the
  flag, and samples without `kg1000` / `load_kg` while it is true),
  `pressure_absent` (the flag) and `per_field_validation` (samples that
  leave out a single non-finite value). Until the first reply, and again
  after a connection error, the UI sends heartbeats only. A station without
  `features` (older, it refuses unknown fields and samples without `kg1000`)
  gets exactly the older shape: no new flags, only complete samples, so
  nothing while the 1000 kg cell is in fault; samples it cannot take are
  dropped and counted, never retried.
- **Absent channels** (stations with the features). Every batch carries
  three flags: `kg50_absent` (no
  calibrated 50 kg cell, or it is in fault), `kg1000_absent` (no calibrated
  1000 kg cell, or it is in fault) and `pressure_absent` (the PT is in fault;
  false with the PT role Off, which is `tank_pressure_disabled`). An absent
  channel's fields are left out of every sample of that batch: `kg50`;
  `kg1000` and `load_kg`; `tank_psi` / `chamber_psi`. A batch never mixes
  flag states: it ends where a channel's absence changes and the rest goes in
  the next one. A heartbeat carries the current flags. With both cells absent
  the stream is PT only; a sample with no value at all (both cells absent and
  the PT off or faulted) is not sent.
- **One bad value never costs the sample.** One sample goes per ch1
  conversion; a value that is not finite (a single reading at the rail before
  the fault qualifies, a stale 50 kg cell) is left out of that sample and the
  other fields still go. No value of a channel in fault is ever sent (Live
  plots › No sensor / fault).
- **Station nulled.** When a reply reports fields it nulled as out of range
  (`kg1000_out_of_range`, `kg50_out_of_range`, `psi_out_of_range`,
  `load_out_of_range` counters, or the same names in `flags`), the GS status
  says e.g. *streaming; station nulled: KG1000 out of range* for 3 s after
  the last such reply. Unknown flags are ignored.
- **SD launch file** rows written while a channel was in fault have empty
  calibrated columns, so the export has no `kg1000_v` / `load_kg` (or
  `kg50_v`, or PT) rows for them; the header is unchanged.
