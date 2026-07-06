# Device → host event stream

Little-endian. Every packet is the **envelope**, then a `TYPE` **extension**.
Both below as field / width / notes. Host → device: [protocol-client.md](protocol-client.md).

## Envelope

| Field       | Width  | Notes                                                                                                                                                                      |
|-------------|--------|----------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `ID`        | uint32 | frame counter; a jump means events were dropped on the USB path                                                                                                            |
| `UART_TIME` | uint64 | amount of SPI line clocks since session start, card-clock timeline (`sample_idx / clk_hz`, see [bit-decoding.md](bit-decoding.md)); frozen when the reader supplies no CLK |
| `CORE_TIME` | uint64 | Time based on the internal CPU clocks                                                                                                                                      |
| `TYPE`      | uint8  | selects the extension                                                                                                                                                      |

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
| —     | —     | ATR sent; card now sampling for commands |

### `0x05` MODE_UPDATE

| Field    | Width  | Notes                                                  |
|----------|--------|--------------------------------------------------------|
| `F`      | uint16 | samples per etu (372 default)                          |
| `clk_hz` | uint32 | reader CLK frequency, Hz                               |
| `proto`  | uint8  | `0` = T=0, `1` = T=1; later `TIME` uses the new params |

### `0x06` IGNORE_1V8

| Field | Width | Notes                                                       |
|-------|-------|-------------------------------------------------------------|
| —     | —     | reader's 1.8 V class-probe RST; skipped (no VCC sensing)    |

### `0x07` APDU_REQUEST

| Field     | Width       | Notes                       |
|-----------|-------------|-----------------------------|
| `LEN`     | uint16      | APDU byte count             |
| `PAYLOAD` | `LEN` bytes | APDU bytes, reader → device |

### `0x08` APDU_RESPONSE

| Field     | Width       | Notes                       |
|-----------|-------------|-----------------------------|
| `LEN`     | uint16      | APDU byte count             |
| `PAYLOAD` | `LEN` bytes | APDU bytes, device → reader |

### `0x09` APDU_RESPONSE_INVALID

| Field     | Width       | Notes                                        |
|-----------|-------------|----------------------------------------------|
| `ERR`     | uint8       | `0x01` PARITY · `0x02` TRUNCATED (RST/timeout cut it) |
| `LEN`     | uint16      | bytes captured so far (may be short)         |
| `PAYLOAD` | `LEN` bytes | bytes captured, bad ones included            |

### `0x0A` EVT_OVR_HW

| Field | Width | Notes                                                             |
|-------|-------|-------------------------------------------------------------------|
| —     | —     | SPI overrun, ≥1 sample lost; should never fire (DMA/bus misconfig) |

### `0x0B` EVT_RING_LAP

| Field | Width | Notes                                |
|-------|-------|--------------------------------------|
| —     | —     | decoder fell a full DMA ring behind  |

### `0x0C` ATR_SET

| Field | Width  | Notes                                                          |
|-------|--------|----------------------------------------------------------------|
| `LEN` | uint16 | stored ATR byte count; ack of `SET_ATR`, effective next reset  |
