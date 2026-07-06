# CLAUDE.md

Guidance for Claude Code (claude.ai/code) working in this repo.

## Project

ISO 7816 T=0 smart-card emulator on Zephyr, WeAct BlackPill F411CE (STM32F411CE).
It emulates a card to a reader over the ISO 7816 I/O line, and mirrors that
traffic to a browser over WebUSB.

## Commands

```sh
west build -p .      # pristine build (board defaults to blackpill_f411ce in CMakeLists)
west build .         # incremental
west flash
```

`west` lives in `.venv/bin/west` — activate the venv or use the full path.
Zephyr base is the local `zephyr/` checkout (not system-installed).

## Layout

App code is layered, not one file. Layer numbers are in each source's header:

| File | Layer | Role |
|------|-------|------|
| `src/main.c` | — | entry: `sim_init` + `apdu_webusb_init`, then loops `sim_step`; shell cmd registration |
| `drivers/usart-spi/spi.c` | 1 | SPI1 slave + DMA: oversample the I/O line (RX ring), drive it (TX) |
| `src/iso7816.c` | 2 | T=0 codec: waveform ⇄ bytes ⇄ command frames |
| `src/sim.c` (`card_apdu`) | 3 | card brain — response APDU for a command (currently a `6D 00` stub) |
| `src/sim.c` | 4 | session FSM: RST → ATR → RX command → reply; owns the RST GPIO (PA4 ISR) |
| `src/commands.c` | — | bench shell handlers only (PA7 card-present, `send_atr`) |
| `src/bridge.c` | — | host⇄device protocol framing (`specs/protocol*.md`) |
| `drivers/apdu-webusb/` | — | WebUSB vendor-class transport (bulk OUT/IN) |

The two `drivers/` dirs are out-of-tree Zephyr modules (see the top-level
`CMakeLists.txt` `EXTRA_ZEPHYR_MODULES`), not app subdirectories.

Data flow: reader I/O → spi → iso7816 → sim → `card_apdu` → iso7816 → spi → reader.
sim also mirrors each command/response up to the browser via `bridge_*` →
`apdu_webusb_emit` (async bulk IN). The browser's OUT packets go to
`bridge_handle` (HELLO, SET_ATR).

## Hardware Pinout (boards/blackpill_f411ce.overlay)

| Pin | Role |
|-----|------|
| PA4 | Card RST from reader — rising edge (gpio ISR) triggers ATR / re-ATR |
| PA5 | SPI1_SCK — clock from reader (also polled to count etus) |
| PA6 | SPI1_MISO — ISO 7816 I/O line, open-drain + external pull-up, half-duplex RX/TX |
| PA7 | card-present (wired in overlay; not read by the FSM) |

## Kconfig (prj.conf)

- `CONFIG_PM=n` / `CONFIG_PM_DEVICE=n` — no clock gating to disturb SPI/DMA timing
- `CONFIG_STM32_ENABLE_DEBUG_SLEEP_STOP=y` — keeps the debug interface alive
- `CONFIG_USB_DEVICE_STACK_NEXT=y` — the WebUSB transport uses the new USB stack
- `CONFIG_SHELL=y` — serial console + bench commands (`card_insert`, `send_atr`, …)
