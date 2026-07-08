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

bool iso7816_io_decode_bit(const uint8_t *buf, int center, int w)
{
	int p = center - w / 2;
	int ones = 0;

	for (int i = 0; i < w; i++)
		ones += sample_at(buf, p + i);

	return ones * 2 > w; /* AND/popcount-style majority, not XOR */
}

enum iso7816_io_char iso7816_io_decode_char(const uint8_t *buf, int start, int f,
				uint8_t *out)
{
	int w = f / 8;
	if (w < 5)
		w = 5;
	w |= 1; /* odd, so a vote never ties */

	/* start bit didn't hold to its center -- a glitch, not a real char;
	 * the caller re-seeks find_edge past it (same policy as CHAR_NONE
	 * elsewhere: "not a decoded char here, keep looking"). */
	if (iso7816_io_decode_bit(buf, start + f / 2, w))
		return ISO7816_IO_CHAR_NONE;

	uint8_t byte = 0;
	int ones = 0;

	for (int bit = 0; bit < 8; bit++) {
		bool b = iso7816_io_decode_bit(buf, start + f * (bit + 1) + f / 2, w);
		byte |= (uint8_t)b << bit; /* LSB-first (direct convention) */
		ones += b;
	}

	bool parity_bit = iso7816_io_decode_bit(buf, start + f * 9 + f / 2, w);
	*out = byte;

	return ((ones + parity_bit) & 1) ? ISO7816_IO_CHAR_PARITY : ISO7816_IO_CHAR_OK;
}
