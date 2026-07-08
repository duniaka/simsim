# Device → host event stream

Little-endian. Every packet is the **envelope**, then a `TYPE` **extension**.
Both below as field / width / notes. Host → device: [protocol-client.md](protocol-client.md).

The device is a dumb byte relay: it never parses commands. Every byte that
crosses the I/O line is reported one at a time (`RX_BYTE` / `TX_BYTE`); the
browser reassembles APDUs and decides meaning. Direct convention (TS `0x3B`),
T=0 char timing only, in this protocol version.

## Envelope

Single timeline: `CORE_TIME`, the device's free-running CPU counter in **20 MHz
ticks** (50 ns/tick). There is no card-clock (SPI) timestamp — the absolute sample
count isn't reliable in this hardware config, and the CPU clock never freezes when
the reader stops clocking, so it times the whole stream (bytes and events) on its own.

| Field       | Width  | Notes                                                             |
|-------------|--------|-------------------------------------------------------------------|
| `ID`        | uint32 | frame counter; a jump means events were dropped on the USB path   |
| `CORE_TIME` | uint64 | event capture time, in 20 MHz ticks (50 ns); ×50 ns for wall time |
| `TYPE`      | uint8  | selects the extension                                             |

## Extensions

### `0x01` HELLO

| Field       | Width         | Notes                                                 |
|-------------|---------------|-------------------------------------------------------|
| `LEN`       | uint16        | extension length in bytes                             |
| `PROTO_VER` | uint16        | device protocol version; host aborts if ≠ expected    |
| `FW`        | `LEN−2` bytes | firmware version (`git describe`), not NUL-terminated |

### `0x02` RESET_COLD

| Field | Width | Notes                                    |
|-------|-------|------------------------------------------|
| —     | —     | power applied, reader's first RST assert |

### `0x03` RESET_SOFT

| Field | Width | Notes                                             |
|-------|-------|---------------------------------------------------|
| —     | —     | reader re-asserts RST while powered (warm reset)  |

### `0x04` READY

| Field | Width | Notes                                    |
|-------|-------|------------------------------------------|
| —     | —     | ATR sent; card now relaying bytes        |

### `0x05` MODE_UPDATE

| Field | Width  | Notes                                                        |
|-------|--------|--------------------------------------------------------------|
| `F`   | uint16 | samples per etu now in effect (372 default). Ack of `SET_MODE` / PPS — only the etu changed; the reader owns the clock, the device never touches it |

### `0x06` IGNORE_1V8

| Field | Width | Notes                                                       |
|-------|-------|-------------------------------------------------------------|
| —     | —     | reader's 1.8 V class-probe RST; skipped (no VCC sensing)    |

### `0x07` RX_BYTE

| Field   | Width | Notes                                                         |
|---------|-------|---------------------------------------------------------------|
| `BYTE`  | uint8 | one byte framed off the line, reader → card                   |
| `VALID` | uint8 | `1` = parity ok · `0` = parity failed (`BYTE` is the raw value) |

### `0x08` TX_BYTE

| Field  | Width | Notes                                      |
|--------|-------|--------------------------------------------|
| `BYTE` | uint8 | one byte clocked onto the line, card → reader |

### `0x09` START_CLOCKING

| Field | Width | Notes                                    |
|-------|-------|------------------------------------------|
| —     | —     | reader began clocking — card powered up  |

### `0x0A` STOP_CLOCKING

| Field | Width | Notes                                         |
|-------|-------|-----------------------------------------------|
| —     | —     | reader stopped clocking — card unpowered/gone |

### `0x0B` EVT_OVR_HW

| Field | Width | Notes                                                             |
|-------|-------|-------------------------------------------------------------------|
| —     | —     | SPI overrun, ≥1 sample lost; should never fire (DMA/bus misconfig) |

### `0x0C` EVT_RING_LAP

| Field | Width | Notes                                |
|-------|-------|--------------------------------------|
| —     | —     | decoder fell a full DMA ring behind  |

### `0x0D` ATR_SET

| Field | Width  | Notes                                                          |
|-------|--------|----------------------------------------------------------------|
| `LEN` | uint16 | stored ATR byte count; ack of `SET_ATR`, effective next reset  |
