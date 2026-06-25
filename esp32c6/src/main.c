/*
 * ISO-7816 SIM card simulator - application state machine (ESP32-C6 port).
 *
 * This is a portable adaptation of the original STM32 src/main.c. The ONLY
 * change versus the STM32 version is that the direct STM32 LL register reads of
 * the RST pin (PA4) are replaced with the portable Zephyr GPIO API, so the same
 * logic runs on top of the ESP32-C6 SPI bit-engine driver (src/spi.c).
 *
 * The ISO-7816 codec (iso7816.c/.h) and the SPI driver contract (spi.h) are
 * reused unchanged from ../src.
 */

#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

#include "spi.h"
#include "iso7816.h"

static const uint8_t atr[] = { 0x3B, 0x8E, 0x80, 0x1F, 0x02, 0x80, 0x31, 0xE0, 0x73, 0xFE, 0x21, 0x1B, 0x66, 0xD0, 0x02, 0x40, 0x10, 0x15, 0x00, 0x04 };
static const uint8_t sw[]  = { 0x6D, 0x00 };
#define DELAY_ETU 3

static uint8_t tx_buf[65535];

static const struct gpio_dt_spec rst_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(rst_pin), gpios);
static struct gpio_callback      rst_cb;
static volatile bool             rst_event;

/* Portable replacement for LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_4). */
static inline int card_rst_level(void)
{
	return gpio_pin_get_dt(&rst_pin);
}

static void rst_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	if (card_rst_level())
		rst_event = true;
}

typedef enum {
	ST_WAIT_RST1,  /* skip 1.8V probe */
	ST_WAIT_RST2,  /* real 3.3V RST */
	ST_SEND_ATR,
	ST_RX_CMD,
} state_t;

typedef struct {
	dec_t    dec;
	uint64_t rpos;
	int64_t  rst2_deadline;
} sim_ctx_t;

static state_t do_wait_rst1(sim_ctx_t *c)
{
	if (!rst_event) return ST_WAIT_RST1;
	rst_event = false;
	printf("rst1\n");
	c->rst2_deadline = k_uptime_get() + 200;
	return ST_WAIT_RST2;
}

static state_t do_wait_rst2(sim_ctx_t *c)
{
	if (!rst_event) {
		if (k_uptime_get() >= c->rst2_deadline) {
			printf("rst2 timeout\n");
			return ST_WAIT_RST1;
		}
		return ST_WAIT_RST2;
	}
	rst_event = false;
	printf("rst2\n");
	return ST_SEND_ATR;
}

static state_t do_send_atr(sim_ctx_t *c)
{
	printf("send_atr:a rst=%d\n", card_rst_level());
	spi_wait_etu(1);
	printf("send_atr:b rst=%d\n", card_rst_level());
	if (!card_rst_level())
		return ST_WAIT_RST1;
	size_t len = iso7816_encode(tx_buf, sizeof tx_buf, atr, sizeof atr, DELAY_ETU);
	printf("send_atr:c len=%u\n", (unsigned)len);
	spi_send(tx_buf, len);
	printf("send_atr:d\n");
	spi_start_rx();
	rst_event = false;
	printf("ATR sent\n");
	c->dec  = (dec_t){0};
	c->rpos = 0;
	return ST_RX_CMD;
}

static state_t do_rx_cmd(sim_ctx_t *c)
{
	static int dbg = 0;
	if (++dbg == 1) {
		const uint8_t *rb = spi_rx_buf();
		printf("rxcmd ndtr=%u ovr=%d wpos=%llu rpos=%llu rxb=%02x%02x%02x%02x\n",
			(unsigned)spi_rx_ndtr(),
			spi_rx_ovr(),
			(unsigned long long)spi_rx_bits_written(),
			(unsigned long long)c->rpos,
			rb[0], rb[1], rb[2], rb[3]);
	}
	if (rst_event) {
		printf("rst pin:");
		for (int i = 0; i < 10; i++) {
			spi_wait_etu(1);
			printf("%d", card_rst_level());
		}
		printf("\n");
		rst_event = false;
		spi_stop_rx();
		c->dec  = (dec_t){0};
		c->rpos = 0;
		dbg     = 0;
		return ST_SEND_ATR;
	}
	uint64_t wpos = spi_rx_bits_written();
	while (c->rpos < wpos && !rst_event) {
		int r = dec_feed(&c->dec, spi_rx_bit(c->rpos++));
		if (r >= 0) {
			printf("%02x ", r);
		} else if (r == ISO_FRAME_END) {
			printf("\n");
			if (rst_event) break;
			spi_stop_rx();
			size_t len = iso7816_encode(tx_buf, sizeof tx_buf, sw, sizeof sw, 0);
			spi_send(tx_buf, len);
			spi_start_rx();
			printf("SW: 6D 00\n");
			c->dec  = (dec_t){0};
			c->rpos = 0;
		}
	}
	return ST_RX_CMD;
}

int main(void)
{
	gpio_pin_configure_dt(&rst_pin, GPIO_INPUT);
	gpio_pin_interrupt_configure_dt(&rst_pin, GPIO_INT_EDGE_RISING);
	gpio_init_callback(&rst_cb, rst_isr, BIT(rst_pin.pin));
	gpio_add_callback(rst_pin.port, &rst_cb);

	spi_init();

	printf("Card simulator ready (ESP32-C6)\n");

	sim_ctx_t ctx   = {0};
	state_t   state = ST_WAIT_RST1;

	while (1) {
		switch (state) {
		case ST_WAIT_RST1: state = do_wait_rst1(&ctx); break;
		case ST_WAIT_RST2: state = do_wait_rst2(&ctx); break;
		case ST_SEND_ATR:  state = do_send_atr(&ctx);  break;
		case ST_RX_CMD:    state = do_rx_cmd(&ctx);    break;
		}
	}
}
