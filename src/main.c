#include <stdio.h>
#include <zephyr/kernel.h>
#include <stm32f4xx_ll_spi.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_dma.h>

#define BUF_SIZE 4096

static int etu = 372;

static uint8_t buf[BUF_SIZE];
static inline uint64_t write_bits(void)
{
	static uint32_t tc_count  = 0;
	static uint32_t prev_ndtr = BUF_SIZE;
	uint32_t ndtr = LL_DMA_GetDataLength(DMA2, LL_DMA_STREAM_2);
	if (ndtr > prev_ndtr) tc_count++;  /* wrapped */
	prev_ndtr = ndtr;
	return ((uint64_t)tc_count * BUF_SIZE + (BUF_SIZE - ndtr)) * 8;
}

static inline int get_bit(uint64_t pos)
{
	return (buf[(pos / 8) % BUF_SIZE] >> (7 - pos % 8)) & 1;
}

int main(void)
{
	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SPI1);
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA2);

	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_5, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_5, LL_GPIO_AF_5);
	LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_5, LL_GPIO_SPEED_FREQ_VERY_HIGH);

	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_7, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_7, LL_GPIO_AF_5);
	LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_7, LL_GPIO_PULL_UP);

	LL_SPI_SetMode(SPI1, LL_SPI_MODE_SLAVE);
	LL_SPI_SetClockPolarity(SPI1, LL_SPI_POLARITY_LOW);
	LL_SPI_SetClockPhase(SPI1, LL_SPI_PHASE_1EDGE);
	LL_SPI_SetDataWidth(SPI1, LL_SPI_DATAWIDTH_8BIT);
	LL_SPI_SetNSSMode(SPI1, LL_SPI_NSS_SOFT);
	LL_SPI_EnableDMAReq_RX(SPI1);
	LL_SPI_Enable(SPI1);

	LL_DMA_SetChannelSelection(DMA2, LL_DMA_STREAM_2, LL_DMA_CHANNEL_3);
	LL_DMA_SetDataTransferDirection(DMA2, LL_DMA_STREAM_2, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
	LL_DMA_SetStreamPriorityLevel(DMA2, LL_DMA_STREAM_2, LL_DMA_PRIORITY_HIGH);
	LL_DMA_SetMode(DMA2, LL_DMA_STREAM_2, LL_DMA_MODE_CIRCULAR);
	LL_DMA_SetPeriphIncMode(DMA2, LL_DMA_STREAM_2, LL_DMA_PERIPH_NOINCREMENT);
	LL_DMA_SetMemoryIncMode(DMA2, LL_DMA_STREAM_2, LL_DMA_MEMORY_INCREMENT);
	LL_DMA_SetPeriphSize(DMA2, LL_DMA_STREAM_2, LL_DMA_PDATAALIGN_BYTE);
	LL_DMA_SetMemorySize(DMA2, LL_DMA_STREAM_2, LL_DMA_MDATAALIGN_BYTE);
	LL_DMA_SetPeriphAddress(DMA2, LL_DMA_STREAM_2, (uint32_t)&SPI1->DR);
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_2, (uint32_t)buf);
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_2, BUF_SIZE);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_2);

	printf("Decoding ISO 7816-3...\n");

	uint64_t rpos        = 0;
	int      state       = 0; /* 0=IDLE 1=IN_CHAR */
	int      clk_in_char = 0;
	uint8_t  cur_byte    = 0;
	int      bit_idx     = 0;
	uint8_t  tail[4]     = {0};

	static const uint8_t pps_done[4] = {0xff, 0x10, 0x96, 0x79};

	while (1) {
		uint64_t wpos = write_bits();

		while (rpos < wpos) {
			int b = get_bit(rpos++);

			if (state == 0) {
				if (b == 0) {
					state       = 1;
					clk_in_char = 0;
					cur_byte    = 0;
					bit_idx     = 0;
				}
			} else {
				clk_in_char++;
				if (bit_idx < 8 &&
				    clk_in_char == etu * (bit_idx + 1) + etu / 2) {
					cur_byte |= b << bit_idx;
					if (++bit_idx == 8) {
						printf("%02x ", cur_byte);
						tail[0] = tail[1];
						tail[1] = tail[2];
						tail[2] = tail[3];
						tail[3] = cur_byte;
						if (etu == 372 &&
						    tail[0] == pps_done[0] &&
						    tail[1] == pps_done[1] &&
						    tail[2] == pps_done[2] &&
						    tail[3] == pps_done[3]) {
							etu = 16; /* F=512 D=32 */
							printf("\n[ETU -> 16]\n");
						}
					}
				}
				if (clk_in_char >= etu * 12)
					state = 0;
			}
		}
	}
}
