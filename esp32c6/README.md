# ESP32-C6 port — ISO-7816 SIM card simulator

This folder is a self-contained Zephyr application that ports the SIM-card
emulator (originally targeting the STM32F411 "blackpill") to the **ESP32-C6**
(`esp32c6_devkitc`).

The port was done with three constraints in mind:

1. **The SPI hack is untouched.** The original STM32 driver (`../src/spi.c`) is
   not modified at all. The ESP32-C6 equivalent lives in its own separate
   driver, `src/spi.c`.
2. **Reuse Zephyr and change as few files as possible.** The hardware-independent
   ISO-7816 codec (`../src/iso7816.c` / `../src/iso7816.h`) and the SPI driver
   contract (`../src/spi.h`) are reused verbatim — they are compiled directly
   from `../src`, not copied. Only two new C files are needed: a portable
   `main.c` and the ESP32-C6 `spi.c`.
3. **Separate driver.** All ESP32-C6-specific register code is isolated in
   `src/spi.c`, implementing the exact same `spi.h` interface.

## Layout

```
esp32c6/
├── CMakeLists.txt                  # reuses ../src/iso7816.c + ../src include dir
├── Kconfig
├── prj.conf                        # Zephyr SPI subsystem intentionally OFF
├── boards/
│   └── esp32c6_devkitc.overlay     # disables Zephyr spi2, defines RST gpio-key
├── src/
│   ├── main.c                      # portable state machine (was STM32 LL reads)
│   └── spi.c                       # NEW ESP32-C6 GPSPI2 + GDMA bit-engine
└── README.md
```

`iso7816.c`, `iso7816.h` and `spi.h` are reused from the repo's `../src`.

## The "SPI hack" on ESP32-C6

The reader supplies a free-running clock (CLK) and one bidirectional data line
(I/O), both timed in ISO-7816 ETUs (1 ETU = 372 CLK cycles). We run a hardware
SPI block as a **slave clocked by the card**, so each card clock shifts one SPI
bit and 372 SPI bits = one ETU. The bitstream is captured by DMA and decoded one
bit at a time by `iso7816.c`.

| Concept                     | STM32F411 (`../src/spi.c`)      | ESP32-C6 (`src/spi.c`)                         |
|-----------------------------|---------------------------------|------------------------------------------------|
| SPI block                   | SPI1 via STM32 LL               | GPSPI2 via Espressif HAL `spi_ll`              |
| RX / TX DMA                 | DMA2 stream2 (circular) / 3     | GDMA RX ch0 / TX ch1                            |
| No chip-select on card bus  | NSS soft                        | CS input tied to GPIO-matrix constant-zero     |
| Single bidirectional I/O    | SPI half-duplex on MISO         | GPSPI `sio` mode on FSPID                       |
| Bit order / mode            | LSB-first, mode 0               | LSB-first, mode 0                               |
| Live RX position (≈ NDTR)   | DMA NDTR                        | `spi_ll_slave_get_rcv_bitlen()`                |
| Continuous capture          | hardware circular DMA           | software re-arm on buffer-full (see below)      |
| ETU/edge timing             | poll PA5 (SCK) edges            | poll CLK GPIO edges (`wait_clocks`)            |

## Pin map (`esp32c6_devkitc`)

| Signal     | GPIO  | Routing                                             |
|------------|-------|-----------------------------------------------------|
| Card CLK   | GPIO6 | GPIO matrix → `FSPICLK_IN`                           |
| Card I/O   | GPIO7 | GPIO matrix ↔ `FSPID_IN` / `FSPID_OUT` (sio)        |
| Card RST   | GPIO4 | plain GPIO input + rising-edge IRQ (Zephyr)         |

All three are routed through the GPIO matrix, so the pins are easy to change in
`src/spi.c` (`CARD_CLK_GPIO`, `CARD_IO_GPIO`) and the overlay (RST). Level-shift
the card's 1.8 V/3 V I/O to the ESP32-C6's 3.3 V domain as appropriate.

## Build & flash

```sh
west build -b esp32c6_devkitc esp32c6
west flash
west espressif monitor   # or: west build -t monitor
```

(`west` must be run from the workspace that has Zephyr + `hal_espressif`
fetched; this folder is the application directory.)

## Known difference vs. STM32 — continuous capture

The STM32 SPI shifts forever with a circular DMA and has no notion of transfer
"length". The ESP32-C6 GPSPI slave + GDMA capture a bounded number of bits per
arm. We emulate the circular behaviour by re-arming when the buffer fills
(`spi_rx_bits_written()`), advancing a monotonic bit counter by exactly
`RX_BUF_SIZE * 8` each wrap so the `(pos % RX_BUF_SIZE)` indexing stays valid.

With CLK in the MHz range a full 4 KB buffer takes milliseconds to fill while the
polling main loop detects "full" in microseconds, so the re-arm gap is sub-ETU
and lands in the reader's inter-byte idle time. If you ever see lost command
bytes, increase `RX_BUF_SIZE` in `src/spi.c`.

## Bring-up notes

This port was written without an ESP32-C6 board or a Zephyr/ESP toolchain
available in the build environment, so it has **not yet been hardware- or
compile-verified**. The register intent is documented at every step in
`src/spi.c` to make on-hardware bring-up straightforward. Two spots to validate
first:

1. **Espressif HAL signatures.** The code targets the `hal_espressif` shipped
   with current Zephyr (ESP-IDF v5.x: `spi_ll`, `gdma_ll`, `gpio_ll`). If a
   specific revision renamed an LL helper, the fix is mechanical — each call is
   commented with what register it touches.
2. **TX completion.** TX done is detected by counting `len*8` card-clock edges
   (deterministic, independent of any transaction-done flag, which may not fire
   while CS is tied low). Confirm the response is fully clocked out and the I/O
   line is released back to RX in time for the next command.
