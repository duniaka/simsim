#ifndef ISO7816_IO_DECODE_H
#define ISO7816_IO_DECODE_H

#include <stdbool.h>
#include <stdint.h>

/*
 * ISO 7816 character bit decoder (layer 1).
 *
 * Pure sample->byte logic, split out of iso7816_io.c so it can be unit-tested on a
 * plain in-RAM buffer with no SPI, no DMA, no hardware. iso7816_io.c owns the
 * oversample ring and calls these; anything above sees whole bytes. This is the
 * character frame only — start/data/parity — which is shared by T=0 and T=1; it
 * knows nothing about commands or APDUs.
 *
 * Sample buffer layout (what the SPI oversample writes): the I/O line at 1
 * sample per reader clock, byte-packed MSB-first. Sample n lives at
 * buf[n>>3], bit 7-(n&7). Idle line is high, so idle == 0xFF bytes.
 *
 * "f" throughout = samples per etu = the etu length in reader clocks (Fi/Di,
 * default 372). It is a runtime value, not a constant: it moves 16..512 as the
 * reader renegotiates Fi/Di over PPS, so it is passed in, never #defined.
 *
 * A character is start(low) + 8 data + even parity, then the line returns high
 * for the stop bit and guard time: at least 2 etu high before the next start
 * (more when the reader adds extra guard time — e.g. 1 stop + 2 guard here), so
 * consecutive start edges sit >=12 etu apart and a longer idle gap is how
 * end-of-frame is spotted upstream. Direct convention only (TS 0x3B): data
 * LSB-first, high = 1. See specs/bit-decoding.md.
 *
 * Sample indices are buffer-relative and signed so -1 can mean "not found".
 * This reads forward only and never past `end`; the caller must keep that span
 * behind the DMA write pointer before scanning it.
 */

/*
 * Absolute sample index of the first start edge (idle-high falling to low) at or
 * after `from`, bounded by `end`. Skips idle a word at a time, then anchors on
 * the exact falling sample. Returns -1 if [from,end) is all idle.
 *
 * Used once, to phase-lock the etu grid onto the reader's first start bit. After
 * that iso7816_io.c free-runs: it samples one point per etu straight off the
 * grid and never re-anchors. It can do that because the reader clocks our
 * sampler (SPI slave), so a sample count *is* an etu count with zero drift, and
 * guard time is a whole number of etus — every later start edge lands on the
 * grid this first edge fixed. See specs/bit-decoding.md.
 */
int iso7816_io_find_edge(const uint8_t *buf, int from, int end);

#endif /* ISO7816_IO_DECODE_H */