# Host → device commands

Little-endian. Every command is the **envelope**, then a `TYPE` **extension**.
Both below as field / width / notes. Device → host: [protocol.md](protocol.md).

The browser is the card brain: it watches the relayed byte stream, reassembles
APDUs itself, and drives the reply with `SEND_BYTES`. The device parses nothing.

## Envelope

| Field  | Width  | Notes                    |
|--------|--------|--------------------------|
| `ID`   | uint32 | host-side frame counter  |
| `TYPE` | uint8  | selects the extension    |

## Extensions

### `0x01` SEND_BYTES

| Field     | Width       | Notes                                                          |
|-----------|-------------|----------------------------------------------------------------|
| `LEN`     | uint16      | byte count to clock out                                        |
| `PAYLOAD` | `LEN` bytes | raw bytes driven onto the I/O line, card → reader, in order    |

### `0x02` SET_MODE

| Field | Width  | Notes                                                        |
|-------|--------|--------------------------------------------------------------|
| `F`   | uint16 | samples per etu; `0` = keep. Device replies `MODE_UPDATE`. Only the etu changes — the reader owns the clock |

### `0x03` SET_ATR

| Field     | Width       | Notes                                                     |
|-----------|-------------|-----------------------------------------------------------|
| `LEN`     | uint16      | ATR byte count (must include TS; truncated to 33)         |
| `PAYLOAD` | `LEN` bytes | raw ATR sent on the next reset; device replies `ATR_SET`  |
