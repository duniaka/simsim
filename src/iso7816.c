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

/* Odd vote window: ~f/8 samples, never below 5. `f` is the *runtime* etu
 * length in card clocks — it moves 16..512 as Fi/Di is renegotiated (PPS), so
 * it can't be a compile-time constant. Odd so majority never ties; the
 * per-sample loop below has no width ceiling, so wide f is fine. */
static int vote_w(int f) { int w = f / 8; return (w < 5 ? 5 : w) | 1; }

/* Majority sample of bit center `c` over a window of `w` samples: edge
 * glitch/ringing lands on bit boundaries, never the center, so voting the
 * center can't flip the decoded bit. This is the spec's mask+popcount vote,
 * done through the wrap-safe sample() because the buffer is a circular DMA
 * ring. ponytail: per-sample loop; swap for a wrap-split uint64 popcount only
 * if it shows up in a profile. */
static int vote(const uint8_t *buf, uint32_t bmask, uint64_t c, int w)
{
	int ones = 0;
	uint64_t p = c - w / 2;
	for (int i = 0; i < w; i++)
		ones += sample(buf, bmask, p + i);
	return ones * 2 > w;
}

int dec_next(dec_t *d, const uint8_t *buf, uint32_t bmask, uint64_t wpos, int f)
{
	int w = vote_w(f);
	for (;;) {
		/* seek to the next start edge: idle line sits high */
		while (d->pos < wpos && sample(buf, bmask, d->pos))
			d->pos++;

		if (d->pos >= wpos) {
			/* caught up. long silence after a byte ends the frame */
			if (d->got && d->pos - d->last_end > (uint64_t)f * 12) {
				d->got = false;
				return ISO_FRAME_END;
			}
			return ISO_NEED_MORE;
		}

		uint64_t start = d->pos;
		/* whole char + vote slack past the parity center must be buffered */
		uint64_t parity_at = start + (uint64_t)f * 9 + f / 2;
		if (wpos <= parity_at + w)
			return ISO_NEED_MORE;

		/* confirm the start bit: a glitch votes high -> step past, re-seek */
		if (vote(buf, bmask, start + f / 2, w)) {
			d->pos++;
			continue;
		}

		/* 8 data bits, LSB first, each majority-voted at its etu midpoint */
		int byte = 0, ones = 0;
		for (int bit = 0; bit < 8; bit++) {
			int s = vote(buf, bmask,
			             start + (uint64_t)f * (bit + 1) + f / 2, w);
			byte |= s << bit;
			ones += s;
		}
		int pbit = vote(buf, bmask, parity_at, w);

		/* re-anchor at this char's start every time: clock drifts otherwise.
		 * resume just past the parity etu (guard/stop bits are high). */
		d->pos      = start + (uint64_t)f * 10;
		d->last_end = d->pos;
		d->got      = true;

		/* even parity: data 1s + parity bit must be even */
		return ((ones + pbit) & 1) ? ISO_PARITY_ERR : byte;
	}
}

int iso7816_frame_poll(iso_frame_t *f, const uint8_t *buf, uint32_t bmask,
                       uint64_t wpos, int etu)
{
	int r;
	while ((r = dec_next(&f->dec, buf, bmask, wpos, etu)) != ISO_NEED_MORE) {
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
