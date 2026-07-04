/* Layer 4 — session state machine (see sim.h for the layer diagram).
 * States: wait for the reader's RST probe, wait for the real RST, send the
 * ATR, then receive command frames and answer them until the next RST. */
#include <stdio.h>
#include <zephyr/kernel.h>

#include "reader.h"
#include "spi.h"
#include "iso7816.h"
#include "apdu.h"
#include "sim.h"

static const uint8_t atr[] = { 0x3B, 0x8E, 0x80, 0x1F, 0x02, 0x80, 0x31, 0xE0, 0x73, 0xFE, 0x21, 0x1B, 0x66, 0xD0, 0x02, 0x40, 0x10, 0x15, 0x00, 0x04 };
#define DELAY_ETU 3

static uint8_t tx_buf[65535];

typedef enum {
	ST_WAIT_RST1,  /* skip the reader's 1.8V probe */
	ST_WAIT_RST2,  /* real 3.3V RST */
	ST_SEND_ATR,
	ST_RX_CMD,
} state_t;

typedef struct {
	iso_frame_t frame;          /* command frame being assembled */
	int64_t     rst2_deadline;  /* give up on the 2nd RST after this uptime */
} sim_ctx_t;

static sim_ctx_t     ctx;
static state_t       state;
static volatile bool force_atr;  /* set by sim_force_atr, consumed by sim_step */

/* Wait for the reader's first (1.8V probe) RST edge. */
static state_t do_wait_rst1(sim_ctx_t *c)
{
	if (!reader_rst_pending()) {
		k_yield();
		return ST_WAIT_RST1;
	}
	reader_rst_ack();
	printf("rst1\n");
	c->rst2_deadline = k_uptime_get() + 1000;
	return ST_WAIT_RST2;
}

/* Wait for the real 3.3V RST; fall back to RST1 after a 1 s timeout. */
static state_t do_wait_rst2(sim_ctx_t *c)
{
	if (!reader_rst_pending()) {
		if (k_uptime_get() >= c->rst2_deadline) {
			printf("rst2 timeout\n");
			return ST_WAIT_RST1;
		}
		k_yield();
		return ST_WAIT_RST2;
	}
	reader_rst_ack();
	printf("rst2\n");
	return ST_SEND_ATR;
}

/* Send the ATR and start sampling for the first command frame. */
static state_t do_send_atr(sim_ctx_t *c)
{
	spi_wait_etu(1);
	if (!reader_rst_is_high())          /* reader dropped RST before we replied */
		return ST_WAIT_RST1;

	size_t len = iso7816_encode(tx_buf, sizeof tx_buf, atr, sizeof atr, DELAY_ETU);
	spi_send(tx_buf, len);
	spi_start_rx();
	reader_rst_ack();
	printf("ATR sent\n");

	c->frame = (iso_frame_t){0};
	return ST_RX_CMD;
}

/* Poll for one complete command frame; answer it via apdu_process. */
static state_t do_rx_cmd(sim_ctx_t *c)
{
	if (reader_rst_pending()) {              /* reader reset us mid-command: re-ATR */
		reader_rst_ack();
		spi_stop_rx();
		c->frame = (iso_frame_t){0};
		return ST_SEND_ATR;
	}

	/* spi_rx_sample_count has a side effect (wrap tally) — exactly once per step */
	if (iso7816_frame_poll(&c->frame, spi_rx_buf(), spi_rx_mask(),
	                       spi_rx_sample_count())) {
		uint8_t reply[261];
		size_t  rn = apdu_process(c->frame.buf, c->frame.len,
		                          reply, sizeof reply);

		spi_stop_rx();
		size_t len = iso7816_encode(tx_buf, sizeof tx_buf, reply, rn, 0);
		spi_send(tx_buf, len);
		spi_start_rx();
		printf("-> reply %u bytes\n", (unsigned)rn);

		/* RX restart reset the sample counter: frame state must follow */
		c->frame = (iso_frame_t){0};
	}
	return ST_RX_CMD;
}

void sim_force_atr(void)
{
	force_atr = true;
}

void sim_init(void)
{
	reader_init();
	spi_init();
	ctx   = (sim_ctx_t){0};
	state = ST_WAIT_RST1;
}

void sim_step(void)
{
	if (force_atr) {
		force_atr = false;
		state = ST_SEND_ATR;
	}
	switch (state) {
	case ST_WAIT_RST1: state = do_wait_rst1(&ctx); break;
	case ST_WAIT_RST2: state = do_wait_rst2(&ctx); break;
	case ST_SEND_ATR:  state = do_send_atr(&ctx);  break;
	case ST_RX_CMD:    state = do_rx_cmd(&ctx);    break;
	}
}
