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
| `src/main.c` | — | entry: inits `iso7816_io` + `iso7816_session`, then hands the session to `bridge_init` and returns (pumps run on) |
| `drivers/iso7816-io/iso7816_io_decode.c` | 1 | char/bit decoder: oversampled waveform → framed byte |
| `drivers/iso7816-io/iso7816_io.c` | 1/2 | SPI1 slave + DMA byte transceiver: oversample the I/O line (RX ring), drive it (TX) |
| `drivers/iso7816-io/iso7816_session.c` | 2 | session FSM: RST → ATR → relay bytes both ways; owns the RST GPIO (PA4 ISR). Never parses APDUs — a dumb byte relay |
| `src/proto_encode.c` / `src/proto_decode.c` | — | pure device↔host wire codecs (`specs/protocol*.md`), no hardware/USB |
| `src/bridge.c` | — | composition root: uplink/downlink pump threads coupling the session ↔ WebUSB |
| `drivers/apdu-webusb/apdu_webusb.c` | — | WebUSB vendor-class transport (bulk OUT/IN) |

The two `drivers/` dirs are out-of-tree Zephyr modules (see the top-level
`CMakeLists.txt` `EXTRA_ZEPHYR_MODULES`), not app subdirectories.

The device is a dumb byte relay — the browser is the card brain and decides all
meaning; nothing on-device parses APDUs.

Data flow up: reader I/O → `iso7816_io` → `iso7816_session` → event → bridge
uplink → `proto_encode` → `apdu_webusb_send` (async bulk IN) → browser.
Data flow down: browser OUT → `apdu_webusb_recv` → bridge downlink →
`proto_decode` → session (`send` / `set_atr` / `set_pps`).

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
- `CONFIG_SHELL=y` — serial console + log backend (no app-specific bench commands)
