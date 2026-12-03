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
2. SiK radio check (`HTFP_RADIO_CHECK`, default on): about 3 s with a radio
   that is already set up, ~6 s when it has to be fixed, up to ~10 s when no
   radio answers. The result is in every STATUS and HELLO.
3. ADC calibration, AD7193 start (FS `HTFP_AD7193_DEFAULT_FS`, default 2).

## Timing and safety

- The firing sequence is unchanged: igniter on, pilot open at 5 s for 1.5 s,
  igniter off after 10 s; `I` off aborts (igniter and pilot off). "Complete"
  is now held for 2 s so the UI sees it.
- Nothing that blocks runs while the sequence is active: the AD7193 die
  temperature read (every 5 s, a few ms gap), the AD7193 watchdog restart
  (~0.9 s, at most every 5 s) and CONFIG (FS change) only run when idle.
- A full TX ring drops whole blocks (counted, and the next block carries the
  DROPPED flag); commands, ACKs and STATUS are small and go first in practice.

## Sizes

Release about 29.5 KB flash / 13.4 KB static RAM; Debug about 57 KB flash
(89 %), so new features should be measured against the Debug build.
