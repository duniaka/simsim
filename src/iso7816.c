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

int dec_feed(dec_t *d, int b)
{
	if (d->state == 0) {
		if (b == 0) {
			d->state = 1; d->clk = 0;
			d->byte = 0; d->bit = 0; d->idle = 0;
			return ISO_NEED_MORE;
		}
		if (d->got && ++d->idle > ETU_CLOCKS * 3)
			return ISO_FRAME_END;
		return ISO_NEED_MORE;
	}
	d->clk++;
	int ready = ISO_NEED_MORE;
	if (d->bit < 8 && d->clk == ETU_CLOCKS * (d->bit + 1) + ETU_CLOCKS / 2) {
		d->byte |= b << d->bit;
		if (++d->bit == 8) { ready = d->byte; d->got = true; }
	}
	if (d->clk >= ETU_CLOCKS * 12) { d->state = 0; d->idle = 0; }
	return ready;
}
