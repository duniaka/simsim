/* Layer 1 — SPI sampling: an SPI slave clocked by the reader oversamples the
 * ISO7816 I/O line into a circular DMA buffer (RX), and drives it (TX/spi_send). */
#include <stm32f4xx_ll_spi.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_dma.h>

#include <zephyr/drivers/pinctrl.h>

#include "spi.h"

/* --- board/peripheral binding ------------------------------------------------
 * Everything board-specific lives here; retarget by editing this block only.
 * ponytail: not derived from devicetree because the STM32 LL API takes typed
 * peripheral pointers (SPI1, DMA2) and per-stream flag *names* (TC3), not DT
 * handles. SPI_DEV also fixes the bus group used below (SPI1 => APB2): move to
 * an APB1 SPI and the LL_APB2_GRP1_* calls become LL_APB1_GRP1_*. */
#define SPI_DT_NODE     DT_NODELABEL(spi1)
#define SPI_DEV         SPI1
#define SPI_PERIPH      LL_APB2_GRP1_PERIPH_SPI1   /* APB2 clock enable + reset line */
#define DMA_DEV         DMA2
#define DMA_PERIPH      LL_AHB1_GRP1_PERIPH_DMA2
#define DMA_RX_STREAM   LL_DMA_STREAM_2
#define DMA_TX_STREAM   LL_DMA_STREAM_3            /* stream 3 => the TC3 flag macros in spi_send */
#define DMA_REQ_CHANNEL LL_DMA_CHANNEL_3
#define SCK_GPIO        GPIOA                       /* reader clock; polled to count etus */
#define SCK_PIN         LL_GPIO_PIN_5

/* ponytail: mirrors ETU_CLOCKS in src/iso7816.h — the ISO7816 Fi/Di=372/1
 * default etu, a physical-layer constant that never drifts. Kept local so this
 * driver stays a self-contained module (no reach-back into the app's src/). */
#define ETU_CLOCKS 372

PINCTRL_DT_DEFINE(SPI_DT_NODE);
static const struct pinctrl_dev_config *spi1_pcfg =
	PINCTRL_DT_DEV_CONFIG_GET(SPI_DT_NODE);

#define RX_BUF_SIZE 4096

static uint8_t  rx_buf[RX_BUF_SIZE];
static uint32_t rx_tc;
static uint32_t rx_ndtr_prev = RX_BUF_SIZE;

/* Slave, mode 0, 8-bit, soft NSS, LSB-first. Applied on init and re-applied in
 * spi_send after the peripheral force-reset wipes it; direction is set by the
 * caller (RX for sampling, TX for spi_send). */
static void spi_apply_mode(void)
{
	LL_SPI_SetMode(SPI_DEV, LL_SPI_MODE_SLAVE);
	LL_SPI_SetClockPolarity(SPI_DEV, LL_SPI_POLARITY_LOW);
	LL_SPI_SetClockPhase(SPI_DEV, LL_SPI_PHASE_1EDGE);
	LL_SPI_SetDataWidth(SPI_DEV, LL_SPI_DATAWIDTH_8BIT);
	LL_SPI_SetNSSMode(SPI_DEV, LL_SPI_NSS_SOFT);
	LL_SPI_SetTransferBitOrder(SPI_DEV, LL_SPI_LSB_FIRST);
}

void spi_init(void)
{
	LL_APB2_GRP1_EnableClock(SPI_PERIPH);
	LL_AHB1_GRP1_EnableClock(DMA_PERIPH);

	pinctrl_apply_state(spi1_pcfg, PINCTRL_STATE_DEFAULT);

	spi_apply_mode();

	LL_DMA_SetChannelSelection(DMA_DEV, DMA_RX_STREAM, DMA_REQ_CHANNEL);
	LL_DMA_SetDataTransferDirection(DMA_DEV, DMA_RX_STREAM, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
	LL_DMA_SetStreamPriorityLevel(DMA_DEV, DMA_RX_STREAM, LL_DMA_PRIORITY_HIGH);
	LL_DMA_SetMode(DMA_DEV, DMA_RX_STREAM, LL_DMA_MODE_CIRCULAR);
	LL_DMA_SetPeriphIncMode(DMA_DEV, DMA_RX_STREAM, LL_DMA_PERIPH_NOINCREMENT);
	LL_DMA_SetMemoryIncMode(DMA_DEV, DMA_RX_STREAM, LL_DMA_MEMORY_INCREMENT);
	LL_DMA_SetPeriphSize(DMA_DEV, DMA_RX_STREAM, LL_DMA_PDATAALIGN_BYTE);
	LL_DMA_SetMemorySize(DMA_DEV, DMA_RX_STREAM, LL_DMA_MDATAALIGN_BYTE);
	LL_DMA_SetPeriphAddress(DMA_DEV, DMA_RX_STREAM, (uint32_t)&SPI_DEV->DR);

	LL_DMA_SetChannelSelection(DMA_DEV, DMA_TX_STREAM, DMA_REQ_CHANNEL);
	LL_DMA_SetDataTransferDirection(DMA_DEV, DMA_TX_STREAM, LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
	LL_DMA_SetStreamPriorityLevel(DMA_DEV, DMA_TX_STREAM, LL_DMA_PRIORITY_HIGH);
	LL_DMA_SetMode(DMA_DEV, DMA_TX_STREAM, LL_DMA_MODE_NORMAL);
	LL_DMA_SetPeriphIncMode(DMA_DEV, DMA_TX_STREAM, LL_DMA_PERIPH_NOINCREMENT);
	LL_DMA_SetMemoryIncMode(DMA_DEV, DMA_TX_STREAM, LL_DMA_MEMORY_INCREMENT);
	LL_DMA_SetPeriphSize(DMA_DEV, DMA_TX_STREAM, LL_DMA_PDATAALIGN_BYTE);
	LL_DMA_SetMemorySize(DMA_DEV, DMA_TX_STREAM, LL_DMA_MDATAALIGN_BYTE);
	LL_DMA_SetPeriphAddress(DMA_DEV, DMA_TX_STREAM, (uint32_t)&SPI_DEV->DR);

	LL_SPI_SetTransferDirection(SPI_DEV, LL_SPI_HALF_DUPLEX_RX);
	LL_SPI_Enable(SPI_DEV);
}

void spi_start_rx(void)
{
	rx_tc = 0; rx_ndtr_prev = RX_BUF_SIZE;
	LL_DMA_SetMemoryAddress(DMA_DEV, DMA_RX_STREAM, (uint32_t)rx_buf);
	LL_DMA_SetDataLength(DMA_DEV, DMA_RX_STREAM, RX_BUF_SIZE);
	LL_DMA_EnableStream(DMA_DEV, DMA_RX_STREAM);
	LL_SPI_EnableDMAReq_RX(SPI_DEV);
}

void spi_stop_rx(void)
{
	LL_DMA_DisableStream(DMA_DEV, DMA_RX_STREAM);
	while (LL_DMA_IsEnabledStream(DMA_DEV, DMA_RX_STREAM));
	LL_SPI_DisableDMAReq_RX(SPI_DEV);
}

void spi_wait_etu(int etu)
{
	for (int i = 0; i < etu * ETU_CLOCKS; i++) {
		while (!LL_GPIO_IsInputPinSet(SCK_GPIO, SCK_PIN));
		while (LL_GPIO_IsInputPinSet(SCK_GPIO, SCK_PIN));
	}
}

void spi_send(const uint8_t *buf, size_t len)
{
	spi_wait_etu(12);

	LL_APB2_GRP1_ForceReset(SPI_PERIPH);
	LL_APB2_GRP1_ReleaseReset(SPI_PERIPH);
	spi_apply_mode();
	LL_SPI_SetTransferDirection(SPI_DEV, LL_SPI_HALF_DUPLEX_TX);

	LL_DMA_DisableStream(DMA_DEV, DMA_TX_STREAM);
	while (LL_DMA_IsEnabledStream(DMA_DEV, DMA_TX_STREAM)) {}
	LL_DMA_ClearFlag_TC3(DMA_DEV);   /* ponytail: TC3 is bound to DMA_TX_STREAM (stream 3); change both together */
	LL_DMA_SetMemoryAddress(DMA_DEV, DMA_TX_STREAM, (uint32_t)(buf + 1));
	LL_DMA_SetDataLength(DMA_DEV, DMA_TX_STREAM, len - 1);
	LL_DMA_EnableStream(DMA_DEV, DMA_TX_STREAM);

	while (LL_GPIO_IsInputPinSet(SCK_GPIO, SCK_PIN)) {};
	SPI_DEV->DR = buf[0];
	LL_SPI_Enable(SPI_DEV);
	LL_SPI_EnableDMAReq_TX(SPI_DEV);

	while (!LL_DMA_IsActiveFlag_TC3(DMA_DEV));
	while (LL_SPI_IsActiveFlag_BSY(SPI_DEV));

	LL_DMA_DisableStream(DMA_DEV, DMA_TX_STREAM);
	LL_SPI_Disable(SPI_DEV);
	LL_SPI_DisableDMAReq_TX(SPI_DEV);
	LL_SPI_SetTransferDirection(SPI_DEV, LL_SPI_HALF_DUPLEX_RX);
	LL_SPI_Enable(SPI_DEV);
}

/* Total oversamples captured since spi_start_rx, as one ever-increasing count.
 * The DMA writes into rx_buf as a ring: NDTR counts DOWN from RX_BUF_SIZE to 0,
 * then reloads to RX_BUF_SIZE and repeats. So NDTR going UP since last call = a
 * wrap just happened; rx_tc tallies wraps. total = wraps*size + bytes-into-lap.
 * ponytail: MUST be polled at least once per wrap, else a lap is missed
 * silently. Shrink RX_BUF_SIZE only if a wrap is ever missed. Has a side
 * effect (updates the wrap tally) — call once
 * per loop, not repeatedly. */
uint64_t spi_rx_sample_count(void)
{
	uint32_t ndtr = LL_DMA_GetDataLength(DMA_DEV, DMA_RX_STREAM);  /* bytes left before wrap */
	if (ndtr > rx_ndtr_prev) rx_tc++;                             /* went up => wrapped */
	rx_ndtr_prev = ndtr;
	return ((uint64_t)rx_tc * RX_BUF_SIZE + (RX_BUF_SIZE - ndtr)) * 8;  /* *8: bytes -> samples */
}

uint32_t spi_rx_mask(void)
{
	return RX_BUF_SIZE - 1;  /* byte-index wrap mask; RX_BUF_SIZE is pow2 */
}

const uint8_t *spi_rx_buf(void)
{
	return rx_buf;
}
