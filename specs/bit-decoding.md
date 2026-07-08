# ISO-7816 I/O decoding on Cortex-M4 (SPI oversample) — rev. corrected

How to continuously read the SPI-oversampled I/O line and decode T=0 chars
without ever buffering the whole burst.

> **Changelog vs prior rev**
> 1. **Edge scan fixed:** `__RBIT` → `__REV`. Little-endian load + MSB-first
     >    byte packing means the earliest sample is in the *low* byte; a byte-swap
     >    (not a bit-reverse) is what makes the word monotonic for `CLZ`. Removed
     >    the dead `falling` line and the `__CLZ(~inv)` double-negation.
> 2. **Character frame:** T=0 char is start + 8 data + parity, then the line is
     >    held high for the stop bit and guard time (≥2 etu, so ≥12 etu between
     >    start edges). Added the T=0 parity error-signal path.
> 3. **`decode_bit` widened:** old 2-byte slice + byte LUT overflow silently
     >    for `w>8` (the F=372 case). Now 4-byte load + `__builtin_popcount`.
> 4. **Buffer sizing** corrected (~1.1 MB, not 144 KB) — strengthens the
     >    "cannot buffer" conclusion.
> 5. Added **HT/TC straddle** handling note. Added a short **encode (TX)**
     >    section since this is a codec, not decode-only.
> 6. Clarified that `F` here is the etu length in card clocks = `Fi/Di`.

## The stream

- SPI clocked **externally** by card CLK. 1 SPI sample = 1 card clock.
- `F` = samples per etu (bit) = etu length in card clocks = **`Fi/Di`**
  (not `Fi` alone). Default `Fi/Di = 372/1 = 372`. Tight design target `F≈16`
  (small etu; check the achievable `Fi/Di` against your ISO-7816-3 tables).
- Idle line = high = `0xFF` bytes forever. Data = first non-`0xFF` byte.
- Memory is byte-packed, MSB-first per byte. Bit `n` lives at
  `buf[n>>3]`, bit `n&7` (bit 7 = first/earliest sample in the byte).

A 258-byte response (256 data + SW1 SW2), at 12 etu/char and `F=372`
samples/etu, is ≈ `258 × 12 × 372 ≈ 1.15M` samples ≈ **1.1 MB** raw ≫ 128 KB
RAM. **Cannot buffer whole.** Decode on the fly. (Even the fast `F=16` case is
~48 KB per burst and grows with `F`.)

## Pipeline

```
SPI ──DMA(circular)──> ring buf ──HT/TC IRQ──> decode word-at-a-time
```

- Circular DMA, half-transfer (HT) + transfer-complete (TC) IRQ →
  double-buffer. Decode the half the DMA is not writing.
- **Sample index is used only *locally*** — inside a character, to march bit
  centers (`S + f/2 + k*f`). It is **not** an absolute wire clock: the running
  count across DMA laps isn't reliable here, so we do **not** derive timestamps
  from it. Each framed byte instead gets a **CPU cycle-counter stamp** (`core_time`,
  the only timeline reported upstream — see specs/protocol.md).
- **Straddle:** a character spans up to ~12·F samples and will cross the
  HT/TC boundary. The decoder must be allowed to read a few bytes *into the
  next half* (safe as long as it stays behind the DMA write pointer), or carry
  the running anchor `S` across the boundary. Do **not** hard-stop decoding at
  the exact half boundary — you will chop characters.

## Skip idle fast (word scan)

Read the ring as `uint32_t`. Idle = `0xFFFFFFFF`. Skip 4 bytes per compare
(endianness is irrelevant for all-ones):

```c
while (p < end && *(uint32_t*)p == 0xFFFFFFFFu) p += 4;
// p now points at the word holding the first edge
```

`0x00000000` bursts (long low) use the same trick against `0`, but I/O idle is
high so `0xFF` is the common case.

## Find edge S — REV + CLZ  (**not** RBIT here)

The M4 has no bit-scan-forward, but has `REV` (byte reverse), `RBIT` (bit
reverse) and `CLZ` (count leading zeros). For the **word-level edge scan** the
correct primitive is `REV`, because:

- `*(uint32_t*)p` is a **little-endian** load: `buf[p+0]` (earliest samples)
  lands in the word's **low** byte.
- Samples are **MSB-first within a byte** (sample 0 = bit 7).

So within each byte the sample order is already right; you only need to put the
earliest *byte* at the top. `__REV` (byte swap) does exactly that and leaves the
word monotonic — bit 31 = sample 0, bit 0 = sample 31. `__RBIT` would instead
put sample *7* at the MSB, i.e. wrong sample under `CLZ`.

```c
uint32_t v     = *(uint32_t*)p;   // little-endian load
uint32_t X     = __REV(v);        // byte-swap -> sample0 at bit31, monotonic
int      lead1 = __CLZ(~X);       // leading idle-high (1) run = phase
int      S     = (int)(p - buf)*8 + lead1;   // abs sample index of first edge
```

`__CLZ(~X)` counts the leading idle-high samples; that boundary is `S`. Anchor
there. (On a big-endian core the raw load is already monotonic and you drop the
`__REV`.)

> `RBIT` is still the right tool — just later, for LSB-first byte assembly
> (see "Assemble char"). Reaching for the `RBIT`+`CLZ` "count-trailing-zeros"
> idiom in the word scan is the trap; the packing here needs `REV`.

## March centers, vote — mask + AND + popcount

Center of bit `k` = `S + F/2 + k*F`. Window `w` (odd, e.g. 5) around center.
Extract the window from a 4-byte slice so it never falls off an edge and so it
still works when you widen `w` for large `F`:

```c
// Big-endian view within the helper: sample (byte*8) sits at bit31.
uint8_t decode_bit(const uint8_t *buf, int center, int w) {
    int p    = center - w/2;          // window start, abs sample idx
    int byte = p >> 3;
    int off  = p & 7;                 // bits into first byte
    uint32_t v = ((uint32_t)buf[byte]   << 24)
               | ((uint32_t)buf[byte+1] << 16)
               | ((uint32_t)buf[byte+2] <<  8)
               |  (uint32_t)buf[byte+3];
    uint32_t slice = v >> (32 - off - w);          // window down to bit0
    slice &= (w < 32) ? ((1u << w) - 1) : ~0u;     // keep w bits
    int ones = __builtin_popcount(slice);          // see popcount note
    return ones > (w >> 1);                         // majority
}
```

**Vote is AND-mask + popcount, not XOR.** XOR counts transitions, wrong answer.

Width limit: the 4-byte load supports `off + w ≤ 32`, i.e. `w ≤ 25`. For a very
wide window at `F=372` (`w≈F/8≈46`) load 8 bytes / `uint64_t` and use a 64-bit
popcount.

### popcount on M4

No hardware popcount. For `w ≤ 8`, a 256-entry byte LUT is fastest:

```c
static const uint8_t popcnt8[256] = { /* precomputed bits-set per byte */ };
```

The LUT only indexes **8 bits** — for `w > 8` (large `F`) either sum several
LUT lookups over the byte lanes or use `__builtin_popcount` (compiler emits a
small sequence). Don't feed a `>8`-bit `slice` straight into `popcnt8`.

## Assemble char (T=0)

**Character:** start(0) + 8 data + even-parity, then the line is held **high**
for the stop bit and guard time. That trailing high is ≥ 2 etu (extra guard
time extends it — e.g. 1 stop + 2 guard), making the minimum interval between
consecutive *start* edges **≥ 12 etu**. Per char:

1. Confirm start bit `0` at center 0.
2. Decode data bits 1..8 → byte.
3. **LSB-first**: ISO direct convention sends LSB first. Build LSB-first
   directly (`b |= bit << k`), or flip a fully-assembled byte with
   `__RBIT(b) >> 24`.
4. **Parity** (even): `__builtin_parity(byte ^ parity_bit) == 0`. XOR-reduce.
   XOR belongs here, not in voting.
5. **Parity fail (this device):** we do **not** NAK and do **not** de-dup. The
   framed byte goes up as `RX_BYTE` with `VALID=0` (raw value); if the reader
   retransmits, that copy goes up as another `RX_BYTE`. The browser is the brain
   — retransmit/NAK policy lives there, not on the wire.
6. **Re-anchor `S` at every char** from that char's own start edge — clock
   drift accumulates otherwise.

## Encode (TX) — mirror of decode

Timing is generated the same way from stream position (1 etu = `F` card
clocks). Direct convention, per byte:

1. Drive I/O **low** for 1 etu (start).
2. For `k = 0..7`: drive data bit `k` **LSB first**, `H=1 / L=0`, 1 etu each.
3. Drive **even parity** = XOR-reduce of the 8 data bits, 1 etu.
4. Release **high** for ≥ 2 etu (stop bit + guard).
5. TX-NAK is **not handled** this version: we clock out the staged bytes as-is.
   A reader pulling I/O low during guard (parity NAK) is ignored — the browser
   drives any resend by staging the bytes again.

## Convention

**Direct only (`TS = 0x3B`): `H=1`, LSB-first, even parity.** Inverse (`0x3F`,
logic inverted + MSB-first) is out of scope this version. If it's ever added,
apply it **after** decode by remapping through a 256-entry LUT (true =
bit-reverse of the inverted 8 bits) so the hot loop never branches.

## Where each op belongs

| Op | Instruction | Job |
|----|-------------|-----|
| skip idle | word `== 0xFFFFFFFF` | skip 4 bytes/cmp |
| find edge S | **`REV`+`CLZ`** | anchor (byte-swap, *not* `RBIT`) |
| vote | AND mask + popcount | majority sample |
| LSB flip | `RBIT` | ISO bit order (byte assembly only) |
| parity | XOR-reduce / `__builtin_parity` | error check |

## Ceilings (tune on real hardware)

- `// ponytail: F/2 center assumes symmetric etu; add per-edge S re-anchor if drift > 1 sample/char`
- Vote width `w=5` fits `F=16`. For `F=372`, widen (`w≈F/8`) — more noise
  immunity, cost is cycles — **and** widen the `decode_bit` load / popcount to
  match (2-byte + byte LUT is `w≤8` only).
- Edge glitch/ringing lands on bit boundaries, never center — center-sample +
  vote is what buys immunity. Don't sample a single center point at low `F`.
- Cross-check exact `Fi`/`Di` combinations and the resulting minimum etu
  against your copy of ISO-7816-3; the values above are the common cases, not
  the full tables.