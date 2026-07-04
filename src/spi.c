/* Layer 1 — SPI sampling: SPI1 slave clocked by the reader oversamples the
 * ISO7816 I/O line into a circular DMA buffer (RX), and drives it (TX/spi_send). */
#include <stm32f4xx_ll_spi.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_dma.h>

#include "spi.h"
#include "iso7816.h"

#define RX_BUF_SIZE 4096

static uint8_t  rx_buf[RX_BUF_SIZE];
static uint32_t rx_tc;
static uint32_t rx_ndtr_prev = RX_BUF_SIZE;

void spi_init(void)
{
	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SPI1);
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA2);

	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_5, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_5, LL_GPIO_AF_5);
	LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_5, LL_GPIO_SPEED_FREQ_VERY_HIGH);

	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_6, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_6, LL_GPIO_AF_5);
	// Important to keep on OPENDRAIN, as the reader may pull the line down - possible short.
	LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_6, LL_GPIO_OUTPUT_OPENDRAIN);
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
}

void spi_start_rx(void)
{
	rx_tc = 0; rx_ndtr_prev = RX_BUF_SIZE;
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_2, (uint32_t)rx_buf);
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_2, RX_BUF_SIZE);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_2);
	LL_SPI_EnableDMAReq_RX(SPI1);
}

void spi_stop_rx(void)
{
	LL_DMA_DisableStream(DMA2, LL_DMA_STREAM_2);
	while (LL_DMA_IsEnabledStream(DMA2, LL_DMA_STREAM_2));
	LL_SPI_DisableDMAReq_RX(SPI1);
}

void spi_wait_etu(int etu)
{
	for (int i = 0; i < etu * ETU_CLOCKS; i++) {
		while (!LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
		while (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5));
	}
}

void spi_send(const uint8_t *buf, size_t len)
{
	spi_wait_etu(12);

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
	while (LL_DMA_IsEnabledStream(DMA2, LL_DMA_STREAM_3)) {}
	LL_DMA_ClearFlag_TC3(DMA2);
	LL_DMA_SetMemoryAddress(DMA2, LL_DMA_STREAM_3, (uint32_t)(buf + 1));
	LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_3, len - 1);
	LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_3);

	while (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_5)) {};
	SPI1->DR = buf[0];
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

/* Total oversamples captured since spi_start_rx, as one ever-increasing count.
 * The DMA writes into rx_buf as a ring: NDTR counts DOWN from RX_BUF_SIZE to 0,
 * then reloads to RX_BUF_SIZE and repeats. So NDTR going UP since last call = a
 * wrap just happened; rx_tc tallies wraps. total = wraps*size + bytes-into-lap.
 * ponytail: MUST be polled at least once per wrap, else a lap is missed
 * silently. spi_rx_has_overrun() flags the resulting data loss; shrink RX_BUF_SIZE only
 * if that ever trips. Has a side effect (updates the wrap tally) — call once
 * per loop, not repeatedly. */
uint64_t spi_rx_sample_count(void)
{
	uint32_t ndtr = LL_DMA_GetDataLength(DMA2, LL_DMA_STREAM_2);  /* bytes left before wrap */
	if (ndtr > rx_ndtr_prev) rx_tc++;                            /* went up => wrapped */
	rx_ndtr_prev = ndtr;
	return ((uint64_t)rx_tc * RX_BUF_SIZE + (RX_BUF_SIZE - ndtr)) * 8;  /* *8: bytes -> samples */
}

uint32_t spi_rx_mask(void)
{
	return RX_BUF_SIZE - 1;  /* byte-index wrap mask; RX_BUF_SIZE is pow2 */
}

int spi_rx_has_overrun(void)
{
	return LL_SPI_IsActiveFlag_OVR(SPI1);
}

const uint8_t *spi_rx_buf(void)
{
	return rx_buf;
}
