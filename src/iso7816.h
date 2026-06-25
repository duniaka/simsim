#ifndef ISO7816_H
#define ISO7816_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define ETU_CLOCKS 372

size_t iso7816_encode(uint8_t *dst, size_t dst_cap,
                      const uint8_t *data, size_t n, int pre_etu);

typedef struct {
	int     state;
	int     clk;
	uint8_t byte;
	int     bit;
	int     idle;
	bool    got;
} dec_t;

enum {
	ISO_NEED_MORE = -1,
	ISO_FRAME_END = -2,
};

int dec_feed(dec_t *d, int b);

#endif
