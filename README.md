# simsim

A hardware ISO 7816 T=0 card emulator, running [Zephyr](https://www.zephyrproject.org/)
on a $5 WeAct BlackPill F411CE (STM32F411CE). It plugs into a real card reader
in place of a SIM/smart card, and mirrors every byte and timing event on the
wire to a browser tab over WebUSB — so the actual "card" logic can live in
JavaScript instead of firmware.

## Why

Building or reverse-engineering anything that talks to a smart card (SIMs,
EMV cards, PIV/CAC, access badges) usually means one of:

- soldering onto a real card, which you can't reprogram, and which the reader
  will happily lock/brick if you send it garbage;
- writing and reflashing firmware for every experiment, on hardware that only
  gives you a UART println to debug with;
- a card simulator that only speaks APDUs, hiding the electrical/timing
  details (ATR quirks, PPS, parity errors, guard time) that real integrations
  trip over.

simsim gives you a real electrical card in the socket, but puts the part you
actually want to iterate on — what the card says back — in a browser tab: hot
reload, breakpoints, `console.log`, and no reflashing to change a response.

## How it works

The board is wired straight to the reader's ISO 7816 contacts and is a pure
electrical slave — it never owns the clock or the reset line, so it can't get
the session timing wrong:

| Pin | Role |
|-----|------|
| PA4 | RST from reader — rising edge triggers a (re-)ATR |
| PA5 | SPI1_SCK — CLK from reader; also the sampling clock, no free-running timer |
| PA6 | SPI1_MISO — the ISO 7816 I/O line, open-drain + external pull-up, half-duplex |

**The device is a byte relay.** It decodes the oversampled I/O line into
T=0 characters (start bit, 8 data bits LSB-first, parity, direct convention)
and re-encodes bytes back onto the line — nothing more. It never parses a
command, never decides an ATR, never computes a response. Every byte it sees
or sends, plus every session event (cold/warm reset, clock start/stop, mode
change), is timestamped against its free-running CPU counter and streamed to
the browser over WebUSB as it happens.

**The browser is the card.** It watches that byte stream, reassembles APDUs
itself, and decides what the card says: it sets the ATR before the next reset
(`SET_ATR`) and streams back the reply bytes to clock onto the line
(`SEND_BYTES`). Because a reader's worst-case wait time for a T=0 reply is
close to a second and a USB round trip is tens of milliseconds, the browser
has an entire character-gap window to compute a reply without the reader ever
seeing a timeout.

```
reader ⇄ (RST/CLK/I-O) ⇄ [ STM32F411CE: iso7816-io driver ] ⇄ WebUSB ⇄ browser
                             (electrical decode/encode only)      (card brain: ATR, APDUs, replies)
```

The wire protocol between device and browser is documented in
[`specs/protocol.md`](specs/protocol.md) (device → host events: `RX_BYTE`,
`TX_BYTE`, resets, clocking, `ATR_SET`, ...) and
[`specs/protocol-client.md`](specs/protocol-client.md) (host → device
commands: `SET_ATR`, `SEND_BYTES`, `SET_MODE`). The technique for decoding the
oversampled line without ever buffering a full APDU burst — SPI-clocked DMA,
word-at-a-time edge finding, majority-vote sampling — is written up in
[`specs/bit-decoding.md`](specs/bit-decoding.md).

## Layout

Out-of-tree Zephyr modules under `drivers/` own everything electrical; the app
under `src/` is just the composition root and the two host-protocol codecs:

| Path | Role |
|------|------|
| `drivers/iso7816-io/` | char decoder + SPI/DMA byte transceiver + card-session FSM |
| `drivers/apdu-webusb/` | WebUSB vendor-class transport (bulk OUT/IN) |
| `src/main.c` | entry point, wires the driver modules together |
| `src/bridge.c` | composition root: driver events ⇄ host protocol |
| `src/proto_encode.c` / `src/proto_decode.c` | pure codecs for `specs/protocol*.md` |
