# TODO — ISO 7816-3 T=0 card emulator

## Electrical (do first)
- [x] Set PA6 to open-drain (`LL_GPIO_SetPinOutputType(... LL_GPIO_OUTPUT_OPENDRAIN)`) so "transmit 1" = release line, not drive high.
- [ ] Add external pull-up (~10 kohm) on I/O to VCC; don't rely on internal ~40k.
- [ ] Verify idle / post-frame state is high-Z (released), not push-pull-high.

## Protocol (T=0)
- [ ] Parity: check parity bit on RX (decoder currently ignores it).
- [ ] Error signaling: pull I/O low at 10.5 etu on parity error; react to reader doing the same (retransmit).
- [ ] TPDU state machine: parse 5-byte header (CLA INS P1 P2 P3) instead of blind frame-end.
- [ ] Procedure bytes: send ACK (INS / INS^FF), 0x60 NULL, SW1; real data phase (Lc/Le).
- [ ] Replace fixed `6D 00` reply with actual command handling.

## Timing
- [ ] Enforce Work Waiting Time (WWT) timeout on RX.
- [ ] Honor extra guard time (TC1/N from ATR) instead of fixed 12 etu.

## Convention / rates
- [ ] Support inverse convention (TS=0x3F, MSB-first, inverted) — currently direct-only.
- [ ] Parse F/D from TA1; derive etu instead of hardcoded ETU_CLOCKS.
- [ ] PPS negotiation (handle reader's protocol/param request).

## Reset / class
- [ ] Distinguish cold vs warm reset.
- [ ] Real voltage/class negotiation (replace the 1.8V-probe skip heuristic).
