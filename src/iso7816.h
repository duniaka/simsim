#ifndef ISO7816_H
#define ISO7816_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define ETU_CLOCKS 372

size_t iso7816_encode(uint8_t *dst, size_t dst_cap,
                      const uint8_t *data, size_t n, int pre_etu);

typedef struct {
	uint64_t pos;       /* scan cursor, absolute sample index */
	uint64_t last_end;  /* sample index just past last decoded byte */
	bool     got;       /* decoded at least one byte this frame */
} dec_t;

enum {
	ISO_NEED_MORE  = -1,  /* not enough samples buffered yet */
	ISO_FRAME_END  = -2,  /* line idle > 12 etu after a byte */
	ISO_PARITY_ERR = -3,  /* byte decoded but parity failed */
};

/* Decode the next T=0 char from the circular sample buffer.
 * buf: byte-packed oversamples, bmask = (bytes-1) for wrap (buf size pow2).
 * wpos: total samples written so far (bit index). Returns a byte >=0,
 * ISO_PARITY_ERR (byte in low 8 bits still valid to inspect via caller),
 * ISO_FRAME_END, or ISO_NEED_MORE. */
int dec_next(dec_t *d, const uint8_t *buf, uint32_t bmask, uint64_t wpos);

/* Frame assembler sitting above dec_next: accumulates decoded bytes into one
 * complete T=0 command frame. Reset by zero-initializing: f = (iso_frame_t){0}
 * (required after every completed frame AND whenever the sample counter
 * restarts, e.g. spi_stop_rx/spi_start_rx). */
typedef struct {
	dec_t   dec;       /* char-level decoder state */
	uint8_t buf[261];  /* 5-byte T=0 header + up to 256 data bytes */
	size_t  len;       /* bytes accumulated so far */
} iso_frame_t;

/* Poll for a complete command frame. Same (buf, bmask, wpos) sample window as
 * dec_next; drains all decodable chars from it. Parity-errored chars are
 * skipped (logged as "!! "). Returns 1 when a frame is complete (bytes in
 * f->buf, length in f->len), 0 while more samples are needed. This is the
 * seam between waveform decoding and command processing: callers above it
 * only ever see whole frames. */
int iso7816_frame_poll(iso_frame_t *f, const uint8_t *buf, uint32_t bmask,
                       uint64_t wpos);

#endif
