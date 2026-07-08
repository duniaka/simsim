/* Layer 4 — session state machine (see sim.h for the layer diagram).
 * States: wait for the reader's RST probe, wait for the real RST, send the
 * ATR, then receive command frames and answer them until the next RST. */
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "spi.h"
#include "iso7816.h"
#include "sim.h"
#include "bridge.h"
#include "apdu-webusb.h"

LOG_MODULE_REGISTER(sim, LOG_LEVEL_INF);

/* Reader RST line (PA4): the terminal drives it into our emulated card; a
 * rising edge is the session-start / re-ATR trigger. Polled by the FSM below. */
static const struct gpio_dt_spec rst_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(rst_pin), gpios);
static struct gpio_callback      rst_cb;
static volatile bool             rst_event;

static void rst_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	/* reject runt edges: only count an edge if RST is still high in-ISR */
	if (gpio_pin_get_dt(&rst_pin))
		rst_event = true;
}

static void reader_init(void)
{
	gpio_pin_configure_dt(&rst_pin, GPIO_INPUT);
	gpio_pin_interrupt_configure_dt(&rst_pin, GPIO_INT_EDGE_RISING);
	gpio_init_callback(&rst_cb, rst_isr, BIT(rst_pin.pin));
	gpio_add_callback(rst_pin.port, &rst_cb);
}

static bool reader_rst_pending(void) { return rst_event; }
static void reader_rst_ack(void)     { rst_event = false; }
static bool reader_rst_is_high(void) { return gpio_pin_get_dt(&rst_pin); }

/* ponytail: stub — reply 6D 00 ("instruction not supported") to any command.
 * Real T=0 TPDU handling (parse CLA INS P1 P2 P3, Lc/Le, procedure bytes,
 * per-command replies) goes here; see todo.md. Only the reader path (do_rx_cmd)
 * calls this today; the WebUSB OUT path is wired to bridge_handle, not here. */
size_t card_apdu(const uint8_t *cmd, size_t clen, uint8_t *resp, size_t resp_cap)
{
	(void)cmd;
	(void)clen;

	if (resp_cap < 2)
		return 0;
	resp[0] = 0x6D;
	resp[1] = 0x00;
	return 2;
}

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

	size_t atr_len;
	const uint8_t *atr = bridge_atr(&atr_len);  /* ATR last set over WebUSB */
	size_t len = iso7816_encode(tx_buf, sizeof tx_buf, atr, atr_len, DELAY_ETU);
	spi_send(tx_buf, len);
	spi_start_rx();
	reader_rst_ack();
	printf("ATR sent\n");

	c->frame = (iso_frame_t){0};
	return ST_RX_CMD;
}

/* Poll for one complete command frame; answer it with the stub reply. */
static state_t do_rx_cmd(sim_ctx_t *c)
{
	// reader reset us mid-command: re-ATR
	if (reader_rst_pending()) {
		reader_rst_ack();
		spi_stop_rx();
		c->frame = (iso_frame_t){0};
		return ST_SEND_ATR;
	}

	/* spi_rx_sample_count has a side effect (wrap tally) — exactly once per step */
	if (iso7816_frame_poll(&c->frame, spi_rx_buf(), spi_rx_mask(),
	                       spi_rx_sample_count(), ETU_CLOCKS)) {
		LOG_HEXDUMP_INF(c->frame.buf, c->frame.len, "rx cmd");

		/* Mirror the command to the host (APDU_REQUEST, specs/protocol.md). */
		uint8_t evt[64];
		apdu_webusb_emit(evt, bridge_apdu_request(evt, sizeof evt,
		                                          c->frame.buf, c->frame.len));

		uint8_t reply[261];
		size_t  rn;
		size_t  blen;
		const uint8_t *breply = bridge_reply(&blen);
		if (blen) {                             /* browser latched a reply */
			rn = MIN(blen, sizeof reply);
			memcpy(reply, breply, rn);
		} else {
			rn = card_apdu(c->frame.buf, c->frame.len, reply, sizeof reply);
		}

		spi_stop_rx();
		size_t len = iso7816_encode(tx_buf, sizeof tx_buf, reply, rn, 0);
		spi_send(tx_buf, len);
		spi_start_rx();
		LOG_HEXDUMP_INF(reply, rn, "tx resp");

		/* ...and the response we sent back (APDU_RESPONSE). */
		apdu_webusb_emit(evt, bridge_apdu_response(evt, sizeof evt, reply, rn));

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
