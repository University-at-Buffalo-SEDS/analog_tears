# HTFP firmware notes

STM32F103C8 ("blue pill", 64 KB flash, 20 KB RAM, 72 MHz), bare metal.

| Module | What it does |
|---|---|
| `Core/Src/htfp_app.c` | Sampling, blocks, STATUS/HELLO, commands, time sync, temperatures, AD7193 watchdog |
| `Core/Src/htfp_board.c` | 64-bit µs clock (DWT), USART1 driver: RX interrupt ring with a timestamp per byte, TX DMA ring (DMA1 channel 4) |
| `Core/Src/htfp_codec.c` | Framing, frame reader, block compression (shared with the host tests) |
| `Core/Src/htfp_logic.c` | Firing sequence and time-sync estimator (no HAL; host-tested) |
| `Core/Src/rfd_sik.c` | SiK modem check against `config/rfd-profile.json` (no HAL; host-tested against a fake modem) |
| `Core/Src/ad7193.c` | AD7193 driver (unchanged) |

`main.c` keeps the CubeMX initialisation and calls `htfp_app_init()` /
`htfp_app_poll()`. Two things are set up in user code rather than the `.ioc`,
so regenerating from CubeMX keeps them:

- ADC1 is re-initialised by `adc1_start()` to scan IN0 (tank pressure), IN16
  (die temperature, 239.5-cycle sample time) and IN17 (VREFINT) by DMA.
- USART1 interrupts go to `htfp_uart_irq()` (`stm32f1xx_it.c`, USER CODE
  section) and never reach the HAL; TX uses DMA1 channel 4 directly.

## Boot

1. Outputs off.
2. SiK radio check (`HTFP_RADIO_CHECK`, default on). In the board simulation
   boot (check plus AD7193 start) takes 9.6 s for a factory radio at 57600
   that has to be fixed; with no radio answering (two tries, 1.5 s apart) it
   gives up after about 23 s. Every wait in the check has a hard deadline, so
   the UI already running (a TIME_SYNC every second, never a second of quiet)
   cannot hold boot: fw 2.3 and earlier could wait in the check forever. The
   result is in every STATUS and HELLO.
3. ADC calibration, AD7193 start (FS `HTFP_AD7193_DEFAULT_FS`, default 2).

## Timing and safety

- The firing sequence is unchanged: igniter on, pilot open at 5 s for 1.5 s,
  igniter off after 10 s; `I` off aborts (igniter and pilot off). "Complete"
  is now held for 2 s so the UI sees it.
- Nothing that blocks runs while the sequence is active: the AD7193 die
  temperature read (every 5 s, a few ms gap), the AD7193 watchdog restart
  (a few ms, at most every 5 s) and CONFIG (FS change) only run when idle.
- A full TX ring drops whole blocks (counted, and the next block carries the
  DROPPED flag); commands, ACKs and STATUS are small and go first in practice.

## Sizes

Release about 29.5 KB flash / 13.4 KB static RAM; Debug about 57 KB flash
(89 %), so new features should be measured against the Debug build.

## Testing without hardware

`python3 -m unittest discover -s tests` from the repository root runs three
levels, all on the host (no ST-Link, no Renode). The firmware has no dynamic
allocation, so host runs exercise the same code paths and buffers as the
board.

- `test_htfp_protocol.py`: the C encoder against the UI's Python decoder.
- `test_firmware_logic.py`: the firing sequence, time sync and the SiK check
  (against `tests/host/fake_sik.h`), with ASan/UBSan.
- `test_board_sim.py`: the whole firmware (`htfp_app.c`, `htfp_board.c`,
  `ad7193.c`, codec, logic, SiK check) built against `tests/host/stm32f1xx_hal.h`
  and run by `tests/host/board_sim.c` in simulated time, with an SPI-level
  AD7193 model (continuous read, single conversions, temperature sensor,
  reset, FS timing, DOUT/RDY edges), ADC1 scan DMA, USART1 RX interrupts and
  DMA TX at the baud rate, and a factory SiK modem. A 36 s scenario (time
  sync, commands, a bad-CRC "fire" in garbage, FS change, a fire, a refused
  FS change while firing, an unknown command, an AD7193 stall, a second fire
  and abort) is decoded with the UI's decoder and checked: every streamed
  conversion arrives exactly, timestamps within 4 ms, the pins follow the
  5 s / 1.5 s / 10 s sequence to 2 ms, the time-sync offset to 2 µs of the
  best path, temperatures, VDDA, battery, throughput and recovery.

What the host runs do not prove: real interrupt latencies, the AD7193's analog
behaviour, the RFD900's real timing and the electrical outputs; check those on
the bench once an ST-Link is free.
