# simsim

ISO 7816 smart card (SIM) emulator running [Zephyr](https://www.zephyrproject.org/)
on a WeAct BlackPill F411CE (STM32F411CE). It presents itself to a reader as a
T=0 card: waits for RST, answers with an ATR, then receives command frames and
replies to them until the next reset.

## How it works

The reader drives everything — it supplies the clock (CLK) and the reset line
(RST), and the emulator is a purely reactive SPI slave. There is no free-running
timer; when the reader stops the clock (power saving between commands), sampling
simply freezes and resumes on its own.

The code is split into layers, bottom to top:

| File | Layer | Responsibility |
|------|-------|----------------|
| `src/reader.c` | 0 | RST line (PA4 EXTI edge, latched) + card-present GPIO |
| `src/spi.c`    | 1 | SPI1 slave clocked by the reader; oversamples the I/O line into a circular DMA buffer (RX) and drives it (TX) |
| `src/iso7816.c`| 2 | T=0 codec: waveform ↔ bytes ↔ command frames |
| `src/apdu.c`, `src/commands.c` | 3 | command frame → reply |
| `src/sim.c`    | 4 | session state machine (RST → ATR → RX/reply loop) tying the layers together |
| `src/main.c`   | — | entry point: `sim_init()` then loop `sim_step()` |

### Session state machine (`sim.c`)

```
WAIT_RST1 ──edge──► WAIT_RST2 ──edge──► SEND_ATR ──► RX_CMD ──┐
    ▲                   │ (1 s timeout)      │                │
    └───────────────────┴────────────────────┴────────────────┘
                     (RST / warm reset → re-ATR)
```

- `WAIT_RST1` / `WAIT_RST2` — the reader probes activation at two voltage
  classes (1.8 V then 3.3 V); each attempt drives an RST edge.
- `SEND_ATR` — emit the ATR once RST is confirmed still deasserted.
- `RX_CMD` — poll for a complete command frame, answer via `apdu_process`. A
  warm reset (RST pulse mid-session) is caught by the latched RST flag and loops
  back to `SEND_ATR`.

## Hardware

WeAct BlackPill F411CE (STM32F411CE).

| Pin | Role |
|-----|------|
| PA4 | RST from reader — EXTI rising edge, latched |
| PA5 | SPI1_SCK — CLK from reader (also the sampling clock) |
| PA6 | SPI1_MISO — ISO 7816 I/O line (open-drain, bidirectional) |

## Build & flash

Board is set via `.env` (`BOARD=blackpill_f411ce`).

```sh
# Pristine build
west build -p -b blackpill_f411ce .

# Incremental build
west build .

# Flash (ST-LINK / stm32cubeprogrammer)
west flash
```

`west` runs from the Zephyr workspace venv — activate it or use the full path.
