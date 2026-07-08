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
 * end-of-frame is spotted upstream. This decoder reads only start..parity; it
 * does not sample the stop/guard tail for the byte value. Direct convention
 * only (TS 0x3B): data LSB-first, high = 1. See specs/bit-decoding.md for the
 * why behind every choice below (REV-not-RBIT anchoring, AND-not-XOR voting).
 *
 * Sample indices are buffer-relative and signed so -1 can mean "not found".
 * These functions read forward only and never past `end` / the char's span; the
 * caller must keep that span behind the DMA write pointer before decoding it.
 */

/*
 * Absolute sample index of the first start edge (idle-high falling to low) at or
 * after `from`, bounded by `end`. Skips idle a word at a time, then anchors on
 * the exact falling sample. Returns -1 if [from,end) is all idle. Re-anchor from
 * this per character — clock drift accumulates otherwise.
 */
int iso7816_io_find_edge(const uint8_t *buf, int from, int end);

/*
 * Majority-vote one bit: sample a window of `w` samples (odd, e.g. 5) centered
 * on `center` and return the dominant level. Voting beats single-point sampling
 * because glitch/ringing lands on bit boundaries, never the center. Callers put
 * the center at S + f/2 + k*f for data bit k. Widen `w` (~f/8) as `f` grows.
 */
bool iso7816_io_decode_bit(const uint8_t *buf, int center, int w);

enum iso7816_io_char {
	ISO7816_IO_CHAR_NONE = 0,  /* char not fully buffered yet (need start..parity) — retry */
	ISO7816_IO_CHAR_OK,        /* *out holds a good byte */
	ISO7816_IO_CHAR_PARITY,    /* framed but even parity failed (*out = raw 8 bits) */
};

/*
 * Decode the one character whose start edge sits at sample `start` (from
 * iso7816_io_find_edge). Votes start + 8 data bits + parity, assembles LSB-first,
 * checks even parity; the vote window scales with f (~f/8, min 5) internally.
 * Needs samples out to the parity center plus vote slack (~start + 10*f) — else
 * ISO7816_IO_CHAR_NONE. The stop/guard tail is not read. On a
 * parity error the byte is returned as-is (CHAR_PARITY); if the reader
 * retransmits, that copy is a separate char — retransmit policy lives upstream.
 */
enum iso7816_io_char iso7816_io_decode_char(const uint8_t *buf, int start, int f,
				uint8_t *out);

#endif /* ISO7816_IO_DECODE_H */