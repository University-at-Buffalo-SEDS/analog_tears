# Analog Tears: hybrid test-fire package (HTFP)

UB SEDS test-stand DAQ: an STM32F103 board that reads the 1000 kg load cell
(AD7193) and tank pressure (STM32 ADC), runs the igniter/pilot firing sequence,
and streams to a PyQt6 desktop UI over a pair of RFD900 radios (SiK) or a
serial cable. Board and UI ship together.

| directory | |
|---|---|
| `firmware/` | STM32CubeMX/CMake project for the board (`firmware/build.py` builds and flashes; CI runs it) |
| `ui/` | desktop UI: live plots, commands, recording, launch files, calibration ([`ui/README.md`](ui/README.md)) |
| `config/` | `rfd-profile.json`, the SiK radio profile both ends check and configure |
| `docs/` | [`link-protocol.md`](docs/link-protocol.md), the link v2 wire format (authoritative) |
| `tests/` | Python unit tests for the protocol (against the C encoder), the UI and the simulator |

## Running the UI

```sh
pip install -r ui/requirements.txt
python3 ui/UI/main.py --port /dev/tty.usbserial-XXXX   # real radio or cable
python3 ui/UI/main.py dummy                             # simulated board
```

To send the data to a ground station, pair once (GS app: Settings › Ground
Station › Pair extra hardware shows a code; HTFP UI: Ground station › Pair
with station…, URL `http://<station>:3000`). See
[`ui/README.md`](ui/README.md#ground-station-link) for the TLS options and
`--pt-role`.

## Tests

From the repository root:

```sh
python3 -m unittest discover -s tests
```

`test_htfp_protocol.py` and part of `test_htfp_sim.py` compile
`firmware/Core/Src/htfp_codec.c` with the host C compiler (`cc`, or `$CC`) and
are skipped without one. `test_gui.py` runs the UI offscreen against the
simulator and is skipped when PyQt6/pyqtgraph are not installed; set
`QT_QPA_PLATFORM=offscreen` when running it on a machine without a display
(the test sets it if unset).
`test_gs_pairing.py` runs the ground-station TLS and pairing checks against a
local fake station; its https cases make a throwaway self-signed certificate
with `openssl` and are skipped without it.

## Building the firmware

```sh
cd firmware
./build.py build --release
./build.py flash --release --method st-flash   # or dfu-util, st-util, ...
```

The build turns `config/rfd-profile.json` into `rfd_profile.h`
(`firmware/scripts/rfd_profile.py`), so the board checks its radio against the
same profile as the UI.
