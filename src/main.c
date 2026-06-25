#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <stm32f4xx_ll_spi.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_dma.h>

/* 3B=direct, 83=K3, 80=compact-TLV, 61 02=class B (3.3V only) */
//static const uint8_t atr[] = { 0x3B, 0x8E, 0x80, 0x1F, 0x02, 0x80, 0x31, 0xE0, 0x73, 0xFE, 0x21, 0x1B, 0x66, 0xD0, 0x02, 0x40, 0x10, 0x15, 0x00, 0x04 };
//static const uint8_t atr[] = { 0x3B, 0x84, 0x80, 0x1F, 0x02, 0x13, 0x37, 0x13, 0x37, 0x19 };

static const uint8_t atr[] = { 0x3B, 0x8E, 0x80, 0x1F, 0x02, 0x80, 0x31, 0xE0, 0x73, 0xFE, 0x21, 0x1B, 0x66, 0xD0, 0x02, 0x40, 0x10, 0x15, 0x00, 0x04 };
#define ATR_LEN     20
#define ETU_CLOCKS  372
#define DELAY_ETU   3

static uint8_t tx_buf[65535];
static size_t  tx_len;

static void expand_bytes(const uint8_t *data, size_t n, int pre_etu)
{
	tx_len = ((pre_etu + (int)n * 13) * ETU_CLOCKS + 7) / 8;
	memset(tx_buf, 0xFF, tx_len);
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
					tx_buf[(pos + k) / 8] &= ~(1 << ((pos + k) % 8));
			pos += ETU_CLOCKS;
		}
	}
}

/* RST on PA4 — rising edge only, ISR just sets flag */
static const struct gpio_dt_spec rst_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(rst_pin), gpios);
static struct gpio_callback      rst_cb;
static volatile bool             rst_event = false;

static void rst_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	if (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_4))
		rst_event = true;
}

/* RX: DMA2 Stream2, circular, SPI1_RX into rx_buf */
#define RX_BUF_SIZE 4096
static uint8_t  rx_buf[RX_BUF_SIZE];
static uint32_t rx_tc        = 0;
static uint32_t rx_ndtr_prev = RX_BUF_SIZE;

static uint64_t rx_write_bits(void)
{
	uint32_t ndtr = LL_DMA_GetDataLength(DMA2, LL_DMA_STREAM_2);
	if (ndtr > rx_ndtr_prev) rx_tc++;
	rx_ndtr_prev = ndtr;
	return ((uint64_t)rx_tc * RX_BUF_SIZE + (RX_BUF_SIZE - ndtr)) * 8;
}

static int rx_get_bit(uint64_t pos)
{
	return (rx_buf[(pos / 8) % RX_BUF_SIZE] >> (pos % 8)) & 1;
}

/* ISO 7816 T=0 bit decoder, one clock at a time */
typedef struct {
	int     state;   /* 0=idle, 1=in-frame */
	int     clk;
	uint8_t byte;
	int     bit;
	int     idle;
	bool    got;
} dec_t;

/* returns 0-255 byte ready, -1 nothing yet, -2 command complete (idle timeout) */
static int dec_feed(dec_t *d, int b)
{
	if (d->state == 0) {
		if (b == 0) {
			d->state = 1; d->clk = 0;
			d->byte = 0; d->bit = 0; d->idle = 0;
			return -1;
		}
		if (d->got && ++d->idle > ETU_CLOCKS * 3)
			return -2;
		return -1;
	}
	d->clk++;
	int ready = -1;
	if (d->bit < 8 && d->clk == ETU_CLOCKS * (d->bit + 1) + ETU_CLOCKS / 2) {
		d->byte |= b << d->bit;
		if (++d->bit == 8) { ready = d->byte; d->got = true; }
	}
	if (d->clk >= ETU_CLOCKS * 12) { d->state = 0; d->idle = 0; }
	return ready;
}

static void spi_start_rx(void)
{
	rx_tc = 0; rx_ndtr_prev = RX_BUF_SIZE;
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_2, (uint32_t)rx_buf);
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_2, RX_BUF_SIZE);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_2);
	LL_SPI_EnableDMAReq_RX(SPI1);  /* last: stream armed before requests can fire */
}

static void spi_stop_rx(void)
{
	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_2);
	while (LL_DMA_IsEnabledStream(DMA2, LL_DMA_STREAM_2));
	LL_SPI_DisableDMAReq_RX(SPI1);
}

static void spi_send_buf(void)
{
	/* ISO 7816 guard: 12 ETU before driving I/O line */
	for (int i = 0; i < 12 * ETU_CLOCKS; i++) {
		while (!LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
		while (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
	}

	LL_APB2_GRP1_ForceReset(LL_APB2_GRP1_PERIPH_SPI1);
	LL_APB2_GRP1_ReleaseReset(LL_APB2_GRP1_PERIPH_SPI1);
	LL_SPI_SetMode(SPI1, LL_SPI_MODE_SLAVE);
	LL_SPI_SetClockPolarity(SPI1, LL_SPI_POLARITY_LOW);
	LL_SPI_SetClockPhase(SPI1, LL_SPI_PHASE_1EDGE);
	LL_SPI_SetDataWidth(SPI1, LL_SPI_DATAWIDTH_8BIT);
	LL_SPI_SetNSSMode(SPI1, LL_SPI_NSS_SOFT);
	LL_SPI_SetTransferBitOrder(SPI1, LL_SPI_LSB_FIRST);
	LL_SPI_SetTransferDirection(SPI1, LL_SPI_HALF_DUPLEX_TX);

	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_3);
	while (LL_DMA_IsEnabledStream(DMA2, LL_DMA_STREAM_3));
	LL_DMA_ClearFlag_TC3(DMA2);
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_3, (uint32_t)(tx_buf + 1));
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_3, tx_len - 1);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_3);

	/* sync to idle CLK=LOW before enabling SPI — avoids 50% phase misalign */
	while (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
	SPI1->DR = tx_buf[0];
	LL_SPI_Enable(SPI1);
	LL_SPI_EnableDMAReq_TX(SPI1);

	while (!LL_DMA_IsActiveFlag_TC3(DMA2));
	while (LL_SPI_IsActiveFlag_BSY(SPI1));

	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_3);
	LL_SPI_Disable(SPI1);
	LL_SPI_DisableDMAReq_TX(SPI1);
	LL_SPI_SetTransferDirection(SPI1, LL_SPI_HALF_DUPLEX_RX);
	LL_SPI_Enable(SPI1);
}

typedef enum {
	ST_WAIT_RST1,  /* skip 1.8V probe */
	ST_WAIT_RST2,  /* real 3.3V RST */
	ST_SEND_ATR,
	ST_RX_CMD,
} state_t;

int main(void)
{
	gpio_pin_configure_dt(&rst_pin, GPIO_INPUT);
	gpio_pin_interrupt_configure_dt(&rst_pin, GPIO_INT_EDGE_RISING);
	gpio_init_callback(&rst_cb, rst_isr, BIT(rst_pin.pin));
	gpio_add_callback(rst_pin.port, &rst_cb);

	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SPI1);
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA2);

	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_5, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_5, LL_GPIO_AF_5);
	LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_5, LL_GPIO_SPEED_FREQ_VERY_HIGH);

	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_6, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_6, LL_GPIO_AF_5);
	LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_6, LL_GPIO_PULL_UP);
	LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_6, LL_GPIO_SPEED_FREQ_VERY_HIGH);

	LL_SPI_SetMode(SPI1, LL_SPI_MODE_SLAVE);
	LL_SPI_SetClockPolarity(SPI1, LL_SPI_POLARITY_LOW);
	LL_SPI_SetClockPhase(SPI1, LL_SPI_PHASE_1EDGE);
	LL_SPI_SetDataWidth(SPI1, LL_SPI_DATAWIDTH_8BIT);
	LL_SPI_SetNSSMode(SPI1, LL_SPI_NSS_SOFT);
	LL_SPI_SetTransferBitOrder(SPI1, LL_SPI_LSB_FIRST);

	LL_DMA_SetChannelSelection(DMA2, LL_DMA_STREAM_2, LL_DMA_CHANNEL_3);
	LL_DMA_SetDataTransferDirection(DMA2, LL_DMA_STREAM_2, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
	LL_DMA_SetStreamPriorityLevel(DMA2, LL_DMA_STREAM_2, LL_DMA_PRIORITY_HIGH);
	LL_DMA_SetMode(DMA2, LL_DMA_STREAM_2, LL_DMA_MODE_CIRCULAR);
	LL_DMA_SetPeriphIncMode(DMA2, LL_DMA_STREAM_2, LL_DMA_PERIPH_NOINCREMENT);
	LL_DMA_SetMemoryIncMode(DMA2, LL_DMA_STREAM_2, LL_DMA_MEMORY_INCREMENT);
	LL_DMA_SetPeriphSize(DMA2, LL_DMA_STREAM_2, LL_DMA_PDATAALIGN_BYTE);
	LL_DMA_SetMemorySize(DMA2, LL_DMA_STREAM_2, LL_DMA_MDATAALIGN_BYTE);
	LL_DMA_SetPeriphAddress(DMA2, LL_DMA_STREAM_2, (uint32_t)&SPI1->DR);

	LL_DMA_SetChannelSelection(DMA2, LL_DMA_STREAM_3, LL_DMA_CHANNEL_3);
	LL_DMA_SetDataTransferDirection(DMA2, LL_DMA_STREAM_3, LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
	LL_DMA_SetStreamPriorityLevel(DMA2, LL_DMA_STREAM_3, LL_DMA_PRIORITY_HIGH);
	LL_DMA_SetMode(DMA2, LL_DMA_STREAM_3, LL_DMA_MODE_NORMAL);
	LL_DMA_SetPeriphIncMode(DMA2, LL_DMA_STREAM_3, LL_DMA_PERIPH_NOINCREMENT);
	LL_DMA_SetMemoryIncMode(DMA2, LL_DMA_STREAM_3, LL_DMA_MEMORY_INCREMENT);
	LL_DMA_SetPeriphSize(DMA2, LL_DMA_STREAM_3, LL_DMA_PDATAALIGN_BYTE);
	LL_DMA_SetMemorySize(DMA2, LL_DMA_STREAM_3, LL_DMA_MDATAALIGN_BYTE);
	LL_DMA_SetPeriphAddress(DMA2, LL_DMA_STREAM_3, (uint32_t)&SPI1->DR);

	LL_SPI_SetTransferDirection(SPI1, LL_SPI_HALF_DUPLEX_RX);
	LL_SPI_Enable(SPI1);

	printf("Card simulator ready\n");

	static const uint8_t sw[] = { 0x6D, 0x00 };
	state_t state = ST_WAIT_RST1;
	dec_t   dec   = {0};
	uint64_t rpos = 0;
	int64_t  rst2_deadline = 0;

	while (1) {
		switch (state) {

		case ST_WAIT_RST1:
			if (!rst_event) break;
			rst_event = false;
			printf("rst1\n");
			rst2_deadline = k_uptime_get() + 200;
			state = ST_WAIT_RST2;
			break;

		case ST_WAIT_RST2:
			if (!rst_event) {
				if (k_uptime_get() >= rst2_deadline) {
					printf("rst2 timeout\n");
					state = ST_WAIT_RST1;
				}
				break;
			}
			rst_event = false;
			printf("rst2\n");
			state = ST_SEND_ATR;
			break;

		case ST_SEND_ATR:
			/* wait 1 ETU on reader CLK before asserting line */
			for (int i = 0; i < ETU_CLOCKS; i++) {
				while (!LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
				while (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
			}
			if (!LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_4)) {
				state = ST_WAIT_RST1; break;
			}
			expand_bytes(atr, ATR_LEN, DELAY_ETU);
			spi_send_buf();
			spi_start_rx();
			rst_event = false; /* discard any glitch during TX */
			printf("ATR sent\n");
			dec  = (dec_t){0};
			rpos = 0;
			state = ST_RX_CMD;
			break;

		case ST_RX_CMD: {
			static int dbg = 0;
			if (++dbg == 1) {
				printf("rxcmd ndtr=%u ovr=%d wpos=%llu rpos=%llu rxb=%02x%02x%02x%02x\n",
					(unsigned)LL_DMA_GetDataLength(DMA2, LL_DMA_STREAM_2),
					LL_SPI_IsActiveFlag_OVR(SPI1),
					(unsigned long long)rx_write_bits(),
					(unsigned long long)rpos,
					rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3]);
			}
			if (rst_event) {
				printf("rst pa4:");
				for (int i = 0; i < 10; i++) {
					for (int j = 0; j < ETU_CLOCKS; j++) {
						while (!LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
						while (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
					}
					printf("%d", LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_4));
				}
				printf("\n");
				rst_event = false;
				spi_stop_rx();
				dec   = (dec_t){0};
				rpos  = 0;
				dbg   = 0;
				state = ST_SEND_ATR;
				break;
			}
			uint64_t wpos = rx_write_bits();
			while (rpos < wpos && !rst_event) {
				int r = dec_feed(&dec, rx_get_bit(rpos++));
				if (r >= 0) {
					printf("%02x ", r);
				} else if (r == -2) {
					printf("\n");
					if (rst_event) break;
					spi_stop_rx();
					expand_bytes(sw, 2, 0);
					spi_send_buf();
					spi_start_rx();
					printf("SW: 6D 00\n");
					dec  = (dec_t){0};
					rpos = 0;
				}
			}
			break;
		}

		}
	}
}
