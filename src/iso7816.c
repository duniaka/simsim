/* Layer 2 — T=0 char coding: bytes <-> oversampled I/O waveform.
 * iso7816_encode: bytes  -> waveform (TX).   dec_next: waveform -> byte + parity check (RX).
 * iso7816_frame_poll: waveform -> whole command frame (RX, sits above dec_next). */
#include <stdio.h>
#include <string.h>
#include "iso7816.h"

size_t iso7816_encode(uint8_t *dst, size_t dst_cap,
                      const uint8_t *data, size_t n, int pre_etu)
{
	size_t len = ((pre_etu + (int)n * 13) * ETU_CLOCKS + 7) / 8;
	if (len > dst_cap) return 0;
	memset(dst, 0xFF, len);
	int pos = pre_etu * ETU_CLOCKS;
	for (int i = 0; i < (int)n; i++) {
		uint8_t b = data[i];
		int frame[13] = {
			0,
			(b>>0)&1,(b>>1)&1,(b>>2)&1,(b>>3)&1,
			(b>>4)&1,(b>>5)&1,(b>>6)&1,(b>>7)&1,
			__builtin_parity(b), 1, 1, 1
		};
		for (int j = 0; j < 13; j++) {
			if (!frame[j])
				for (int k = 0; k < ETU_CLOCKS; k++)
					dst[(pos + k) / 8] &= ~(1 << ((pos + k) % 8));
			pos += ETU_CLOCKS;
		}
	}
	return len;
}

/* Value of the ISO line at absolute sample index p (byte-packed, LSB-first,
 * wrapping at the power-of-2 buffer boundary given by bmask = bytes-1). */
static int sample(const uint8_t *buf, uint32_t bmask, uint64_t p)
{
	return (buf[(p >> 3) & bmask] >> (p & 7)) & 1;
}

int dec_next(dec_t *d, const uint8_t *buf, uint32_t bmask, uint64_t wpos)
{
	/* seek to the next start bit: idle line sits high */
	while (d->pos < wpos && sample(buf, bmask, d->pos))
		d->pos++;

	if (d->pos >= wpos) {
		/* caught up. long silence after a byte ends the frame */
		if (d->got && d->pos - d->last_end > (uint64_t)ETU_CLOCKS * 12) {
			d->got = false;
			return ISO_FRAME_END;
		}
		return ISO_NEED_MORE;
	}

	uint64_t start = d->pos;
	/* whole char (through the parity bit) must be buffered before we sample */
	uint64_t parity_at = start + (uint64_t)ETU_CLOCKS * 9 + ETU_CLOCKS / 2;
	if (wpos <= parity_at)
		return ISO_NEED_MORE;

	/* 8 data bits, LSB first, each sampled at its etu midpoint */
	int byte = 0, ones = 0;
	for (int bit = 0; bit < 8; bit++) {
		int s = sample(buf, bmask,
		               start + (uint64_t)ETU_CLOCKS * (bit + 1) + ETU_CLOCKS / 2);
		byte |= s << bit;
		ones += s;
	}
	int pbit = sample(buf, bmask, parity_at);

	/* resume scanning just past the parity etu (stop bits are high) */
	d->pos      = start + (uint64_t)ETU_CLOCKS * 10;
	d->last_end = d->pos;
	d->got      = true;

	/* even parity: data 1s + parity bit must be even */
	return ((ones + pbit) & 1) ? ISO_PARITY_ERR : byte;
}

int iso7816_frame_poll(iso_frame_t *f, const uint8_t *buf, uint32_t bmask,
                       uint64_t wpos)
{
	int r;
	while ((r = dec_next(&f->dec, buf, bmask, wpos)) != ISO_NEED_MORE) {
		if (r >= 0) {
			if (f->len < sizeof f->buf)
				f->buf[f->len++] = r;
			printf("%02x ", r);      /* live per-byte trace for bring-up */
		} else if (r == ISO_PARITY_ERR) {
			printf("!! ");
		} else if (r == ISO_FRAME_END) {
			return 1;
		}
	}
	return 0;
}
