# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

ISO 7816 smart card scanner/emulator running Zephyr 4.4.99 on WeAct BlackPill F411CE (STM32F411CE).

All application code lives in `project/src/main.c`. No other source files.

## Commands

```sh
# Build (pristine)
west build -p -b blackpill_f411ce project/

# Build (incremental)
west build project/

# Flash
west flash
```

`west` lives in `.venv/bin/west`. Activate venv first or use full path.

Toolchain: `/Users/user/zephyr-sdk-1.0.1`  
Zephyr base: `zephyr/` (local checkout, not system-installed)  
Board def: `zephyr/boards/weact/blackpill_f411ce/`

## Hardware Pinout

| Pin | Role |
|-----|------|
| PA4 | RST from reader — EXTI rising edge triggers ATR send |
| PA5 | SPI1_SCK — CLK from reader |
| PA6 | SPI1_MISO — ISO 7816 I/O line (BIDIMODE, bidirectional) |

## Architecture

SPI1 slave in BIDIMODE on PA6. Reader provides CLK on PA5.

**Idle:** BIDIOE=0 — PA6 in input, line held high by pull-up.

**ATR trigger:** RST rising edge (PA4 EXTI) → sets flag → main loop calls `spi_send_atr()`.

**ATR send:** flip BIDIOE=1, DMA2 Stream3 clocks out 21 ATR bytes at reader's CLK rate (LSB first), flip back to BIDIOE=0.

## Kconfig

`project/prj.conf`:
- Power management disabled (`CONFIG_PM=n`, `CONFIG_PM_DEVICE=n`) — avoids clock gating interfering with TIM2
- `CONFIG_STM32_ENABLE_DEBUG_SLEEP_STOP=y` — keeps debug interface alive
- `CONFIG_DEBUG=y`