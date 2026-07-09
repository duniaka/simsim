/* ISO 7816 character bit decoder (layer 1) — see iso7816_io_decode.h.
 * Pure sample->byte logic: no SPI, no DMA, no ring wraparound. The caller
 * (iso7816_io.c) is the one with a circular buffer; it hands this file a
 * buffer + indices that are already valid to read linearly (see
 * specs/bit-decoding.md for the algorithm this implements). */
#include "iso7816_io_decode.h"

/* Sample n: byte-packed MSB-first, buf[n>>3] bit 7-(n&7). Idle line is high. */
static inline bool sample_at(const uint8_t *buf, int n)
{
	return (buf[n >> 3] >> (7 - (n & 7))) & 1;
}

int iso7816_io_find_edge(const uint8_t *buf, int from, int end)
{
	int i = from;

	/* bit-at-a-time up to the next 32-sample (4-byte) boundary */
	while (i < end && (i & 31))
		if (!sample_at(buf, i))
			return i;
		else
			i++;

	/* word-skip whole idle spans: idle = 0xFF bytes, order doesn't matter */
	while (i + 32 <= end) {
		uint32_t w;
		__builtin_memcpy(&w, &buf[i >> 3], sizeof w);
		if (w != 0xFFFFFFFFu)
			break;
		i += 32;
	}

	while (i < end) {
		if (!sample_at(buf, i))
			return i;
		i++;
	}

	return -1;
}
