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
#define ETU_CLOCKS  372
#define DELAY_ETU   3
#define TOTAL_BITS  ((DELAY_ETU + (int)sizeof(atr) * 13) * ETU_CLOCKS)
#define TX_BUF_BYTES ((TOTAL_BITS + 7) / 8)

static uint8_t tx_buf[TX_BUF_BYTES];
static size_t tx_len;

static void expand_bytes(const uint8_t *data, size_t n, int pre_etu)
{
	memset(tx_buf, 0xFF, sizeof(tx_buf));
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
	tx_len = (pos + 7) / 8;
}

static const struct gpio_dt_spec rst = GPIO_DT_SPEC_GET(DT_NODELABEL(rst_pin), gpios);
static struct gpio_callback rst_cb;
static volatile bool send_atr = false;

static void rst_changed(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	if (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_4)) {
		/* rising — RST went HIGH: trigger ATR, arm for next falling */
		send_atr = true;
		gpio_pin_interrupt_configure_dt(&rst, GPIO_INT_EDGE_FALLING);
	} else {
		/* falling — RST went LOW: card reset/removal, arm for rising */
		send_atr = false;
		gpio_pin_interrupt_configure_dt(&rst, GPIO_INT_EDGE_RISING);
	}
}

#define RX_BUF_SIZE 4096
static uint8_t rx_buf[RX_BUF_SIZE];
static int etu = ETU_CLOCKS;

/* Returns total bits received by DMA into rx_buf so far (monotonic, handles circular wraparound). */
static inline uint64_t write_bits(void)
{
	static uint32_t tc_count  = 0;
	static uint32_t prev_ndtr = RX_BUF_SIZE;
	uint32_t ndtr = LL_DMA_GetDataLength(DMA2, LL_DMA_STREAM_2);
	if (ndtr > prev_ndtr) tc_count++;
	prev_ndtr = ndtr;
	return ((uint64_t)tc_count * RX_BUF_SIZE + (RX_BUF_SIZE - ndtr)) * 8;
}

static inline int get_bit(uint64_t pos)
{
	/* LSB_FIRST: bit 0 of each byte is first received */
	return (rx_buf[(pos / 8) % RX_BUF_SIZE] >> (pos % 8)) & 1;
}

static void spi_start_rx(void)
{
	LL_SPI_EnableDMAReq_RX(SPI1);
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_2, (uint32_t)rx_buf);
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_2, RX_BUF_SIZE);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_2);
}

static void spi_reconfigure(void)
{
	LL_SPI_SetMode(SPI1, LL_SPI_MODE_SLAVE);
	LL_SPI_SetClockPolarity(SPI1, LL_SPI_POLARITY_LOW);
	LL_SPI_SetClockPhase(SPI1, LL_SPI_PHASE_1EDGE);
	LL_SPI_SetDataWidth(SPI1, LL_SPI_DATAWIDTH_8BIT);
	LL_SPI_SetNSSMode(SPI1, LL_SPI_NSS_SOFT);
	LL_SPI_SetTransferBitOrder(SPI1, LL_SPI_LSB_FIRST);
}

static void spi_send_buf(void)
{
	LL_APB2_GRP1_ForceReset(LL_APB2_GRP1_PERIPH_SPI1);
	LL_APB2_GRP1_ReleaseReset(LL_APB2_GRP1_PERIPH_SPI1);
	spi_reconfigure();
	LL_SPI_SetTransferDirection(SPI1, LL_SPI_HALF_DUPLEX_TX);

	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_3);
	LL_DMA_ClearFlag_TC3(DMA2);
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_3, (uint32_t)(tx_buf + 1));
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_3, tx_len - 1);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_3);

	/* sync to idle CLK=LOW before enabling SPI — avoids 50% phase misalign */
	while (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
	SPI1->DR = tx_buf[0];
	LL_SPI_Enable(SPI1);
	/* enable DMA req only after SPI is live — prevents premature DMA firing into disabled SPI */
	LL_SPI_EnableDMAReq_TX(SPI1);

	while (!LL_DMA_IsActiveFlag_TC3(DMA2));
	while (LL_SPI_IsActiveFlag_BSY(SPI1));  /* wait for last byte to finish shifting */

	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_3);
	LL_SPI_Disable(SPI1);
	LL_SPI_DisableDMAReq_TX(SPI1);
	LL_SPI_SetTransferDirection(SPI1, LL_SPI_HALF_DUPLEX_RX);
	LL_SPI_Enable(SPI1);
}

static void decode_loop(void)
{
	uint64_t rpos        = 0;
	int      state       = 0;
	int      clk_in_char = 0;
	uint8_t  cur_byte    = 0;
	int      bit_idx     = 0;
	int      idle_clocks = 0;
	bool     got_one     = false;

next_command:
	while (!send_atr) {
		uint64_t wpos = write_bits();
		while (rpos < wpos) {
			int b = get_bit(rpos++);
			if (state == 0) {
				if (b == 0) {
					state       = 1;
					clk_in_char = 0;
					cur_byte    = 0;
					bit_idx     = 0;
					idle_clocks = 0;
				} else if (got_one && ++idle_clocks > etu * 3) {
					static const uint8_t sw[] = { 0x6D, 0x00 };
					printf("\n");
					uint64_t guard_end = rpos + (uint64_t)etu * 12;
					while (write_bits() < guard_end && !send_atr);
					LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_2);
					LL_SPI_DisableDMAReq_RX(SPI1);
					expand_bytes(sw, sizeof(sw), 0);
					spi_send_buf();
					printf("SW: 6D 00\n");
					spi_start_rx();
					rpos = 0; got_one = false; state = 0; idle_clocks = 0;
					goto next_command;
				}
			} else {
				clk_in_char++;
				if (bit_idx < 8 &&
				    clk_in_char == etu * (bit_idx + 1) + etu / 2) {
					cur_byte |= b << bit_idx;
					if (++bit_idx == 8) {
						printf("%02x ", cur_byte);
						got_one = true;
					}
				}
				if (clk_in_char >= etu * 12) {
					state       = 0;
					idle_clocks = 0;
				}
			}
		}
	}
}

int main(void)
{
	expand_bytes(atr, sizeof(atr), DELAY_ETU);

	gpio_pin_configure_dt(&rst, GPIO_INPUT);
	gpio_pin_interrupt_configure_dt(&rst, GPIO_INT_EDGE_RISING);
	gpio_init_callback(&rst_cb, rst_changed, BIT(rst.pin));
	gpio_add_callback(rst.port, &rst_cb);

	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SPI1);
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA2);

	/* PA5 = SCK */
	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_5, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_5, LL_GPIO_AF_5);
	LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_5, LL_GPIO_SPEED_FREQ_VERY_HIGH);

	/* PA6 = MISO — bidirectional I/O line */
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

	/* DMA2 Stream2 Ch3 = SPI1_RX, circular */
	LL_DMA_SetChannelSelection(DMA2, LL_DMA_STREAM_2, LL_DMA_CHANNEL_3);
	LL_DMA_SetDataTransferDirection(DMA2, LL_DMA_STREAM_2, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
	LL_DMA_SetStreamPriorityLevel(DMA2, LL_DMA_STREAM_2, LL_DMA_PRIORITY_HIGH);
	LL_DMA_SetMode(DMA2, LL_DMA_STREAM_2, LL_DMA_MODE_CIRCULAR);
	LL_DMA_SetPeriphIncMode(DMA2, LL_DMA_STREAM_2, LL_DMA_PERIPH_NOINCREMENT);
	LL_DMA_SetMemoryIncMode(DMA2, LL_DMA_STREAM_2, LL_DMA_MEMORY_INCREMENT);
	LL_DMA_SetPeriphSize(DMA2, LL_DMA_STREAM_2, LL_DMA_PDATAALIGN_BYTE);
	LL_DMA_SetMemorySize(DMA2, LL_DMA_STREAM_2, LL_DMA_MDATAALIGN_BYTE);
	LL_DMA_SetPeriphAddress(DMA2, LL_DMA_STREAM_2, (uint32_t)&SPI1->DR);

	/* DMA2 Stream3 Ch3 = SPI1_TX */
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

	while (1) {
		if (send_atr) {
			send_atr = false;
			for (int i = 0; i < ETU_CLOCKS; i++) {
				while (!LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
				while (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
			}
			if (!LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_4))
				continue;
			expand_bytes(atr, sizeof(atr), DELAY_ETU);
			spi_send_buf();
			printf("ATR sent\n");
			spi_start_rx();
			decode_loop();
			LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_2);
			LL_SPI_DisableDMAReq_RX(SPI1);
		}
	}
}
