/* Round-trip checks for the T=0 codec: encode bytes to a sampled waveform,
 * decode them back char-by-char (dec_next) and frame-at-a-time
 * (iso7816_frame_poll). Run: west twister -T tests -p unit_testing */
#include <string.h>
#include <zephyr/ztest.h>

#include "iso7816.h"

#define BYTES 8192          /* pow2, plenty for the frame + trailing idle */
#define MASK  (BYTES - 1)

static uint8_t buf[BYTES];
static const uint8_t in[] = { 0x3B, 0xA5, 0x00, 0xFF, 0x01, 0x80 };
static uint64_t wpos;

/* Encode `in` into an idle-high waveform once, shared by both tests. */
static void *encode_setup(void)
{
	memset(buf, 0xFF, sizeof buf);              /* idle line = high */
	size_t len = iso7816_encode(buf, sizeof buf, in, sizeof in, 2 /*pre_etu*/);
	zassert_true(len > 0, "encode overflowed dst");

	/* trailing idle long enough for FRAME_END: >12 etu past the last char */
	wpos = (uint64_t)(len + ETU_CLOCKS * 2) * 8;
	return NULL;
}

ZTEST(iso7816, test_dec_next_roundtrip)
{
	encode_setup();  /* order-independent: other tests mutate shared buf */
	dec_t d = {0};
	int r, got = 0;

	while ((r = dec_next(&d, buf, MASK, wpos, ETU_CLOCKS)) != ISO_NEED_MORE) {
		if (r >= 0) {
			zassert_true(got < (int)sizeof in, "extra byte decoded");
			zassert_equal(r, in[got], "byte %d mismatch", got);
			got++;
		} else if (r == ISO_PARITY_ERR) {
			zassert_true(false, "unexpected parity error");
		} else if (r == ISO_FRAME_END) {
			break;
		}
	}
	zassert_equal(got, (int)sizeof in, "byte count mismatch");
	zassert_equal(r, ISO_FRAME_END, "idle not detected as frame end");
}

ZTEST(iso7816, test_frame_poll_roundtrip)
{
	encode_setup();  /* order-independent: other tests mutate shared buf */
	iso_frame_t f = {0};

	zassert_equal(iso7816_frame_poll(&f, buf, MASK, wpos, ETU_CLOCKS), 1,
		      "no complete frame reported");
	zassert_equal(f.len, sizeof in, "frame length mismatch");
	zassert_mem_equal(f.buf, in, sizeof in, "frame bytes mismatch");

	/* after reset, an empty sample window yields no frame */
	f = (iso_frame_t){0};
	zassert_equal(iso7816_frame_poll(&f, buf, MASK, 0, ETU_CLOCKS), 0,
		      "frame reported from empty window");
}

/* Flip one sample at absolute index p (simulates edge glitch/ringing). */
static void flip(uint64_t p) { buf[(p >> 3) & MASK] ^= 1u << (p & 7); }

/* Glitches on bit boundaries must not flip the decoded byte: that's the whole
 * point of center-window voting over single-point sampling. */
ZTEST(iso7816, test_vote_noise_immunity)
{
	encode_setup();  /* fresh clean waveform; this test corrupts shared buf */

	/* corrupt a few samples right at each etu boundary of the first char.
	 * pre_etu=2, so char 0 starts at sample 2*ETU_CLOCKS. */
	uint64_t s0 = (uint64_t)2 * ETU_CLOCKS;
	for (int bit = 1; bit <= 8; bit++) {
		uint64_t edge = s0 + (uint64_t)ETU_CLOCKS * bit;  /* bit boundary */
		flip(edge - 1);
		flip(edge);
		flip(edge + 1);
	}

	dec_t d = {0};
	int r, got = 0;
	while ((r = dec_next(&d, buf, MASK, wpos, ETU_CLOCKS)) != ISO_NEED_MORE) {
		if (r >= 0) {
			zassert_true(got < (int)sizeof in, "extra byte decoded");
			zassert_equal(r, in[got], "byte %d flipped by boundary glitch", got);
			got++;
		} else if (r == ISO_PARITY_ERR) {
			zassert_true(false, "boundary glitch caused parity error");
		} else if (r == ISO_FRAME_END) {
			break;
		}
	}
	zassert_equal(got, (int)sizeof in, "byte count mismatch under noise");
}

/* Drive one direct-convention T=0 char at an arbitrary etu length `f` into an
 * idle-high buffer: start low, 8 data LSB-first, even parity, guard high. */
static void put_char(uint64_t start, int f, uint8_t v)
{
	int lows[10], n = 0;               /* etu indices to pull low */
	lows[n++] = 0;                     /* start bit */
	for (int bit = 0; bit < 8; bit++)
		if (!((v >> bit) & 1)) lows[n++] = bit + 1;   /* data 0 */
	if (!__builtin_parity(v)) lows[n++] = 9;          /* even-parity bit == 0 */

	for (int i = 0; i < n; i++)
		for (int k = 0; k < f; k++) {
			uint64_t p = start + (uint64_t)f * lows[i] + k;
			buf[(p >> 3) & MASK] &= ~(1u << (p & 7));
		}
}

/* The etu length is renegotiated at runtime (PPS: ~512 down to 16 clocks), so
 * the decoder must take it as an argument, not the compile-time ETU_CLOCKS.
 * encode() is fixed at 372, so build the small-F waveform by hand. */
ZTEST(iso7816, test_runtime_etu)
{
	const int f = 16;
	memset(buf, 0xFF, sizeof buf);
	uint64_t start = (uint64_t)5 * f;
	put_char(start, f, 0xA5);

	dec_t d = {0};
	int r = dec_next(&d, buf, MASK, start + (uint64_t)f * 20, f);
	zassert_equal(r, 0xA5, "runtime-F=%d decode wrong: 0x%02x", f, r);
}

ZTEST_SUITE(iso7816, NULL, encode_setup, NULL, NULL, NULL);
