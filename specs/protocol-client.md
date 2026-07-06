# Host → device commands

Little-endian. Every command is the **envelope**, then a `TYPE` **extension**.
Both below as field / width / notes. Device → host: [protocol.md](protocol.md).

## Envelope

| Field  | Width  | Notes                    |
|--------|--------|--------------------------|
| `ID`   | uint32 | host-side frame counter  |
| `TYPE` | uint8  | selects the extension    |

## Extensions

### `0x01` APDU_REPLY

| Field     | Width       | Notes                                                    |
|-----------|-------------|----------------------------------------------------------|
| `LEN`     | uint16      | response APDU byte count                                 |
| `PAYLOAD` | `LEN` bytes | response APDU (data + SW1 SW2); one at a time after an `APDU_REQUEST` |

### `0x02` SET_MODE

| Field   | Width  | Notes                                                   |
|---------|--------|---------------------------------------------------------|
| `F`     | uint16 | samples per etu; `0` = keep                             |
| `proto` | uint8  | `0` = T=0, `1` = T=1; `0xFF` = keep; device replies `MODE_UPDATE` |

### `0x03` SET_ATR

| Field     | Width       | Notes                                                          |
|-----------|-------------|----------------------------------------------------------------|
| `LEN`     | uint16      | ATR byte count (must include TS)                               |
| `PAYLOAD` | `LEN` bytes | raw ATR sent on the next reset; device replies `ATR_SET`      |
