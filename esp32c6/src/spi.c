/*
 * ESP32-C6 ISO-7816 SPI bit-engine driver.
 *
 * This is a separate driver that reimplements the original STM32 "SPI hack"
 * (repo root src/spi.c) on the ESP32-C6 GPSPI2 peripheral + GDMA. The STM32
 * driver is left completely untouched; this file implements the exact same
 * contract declared in ../src/spi.h.
 *
 * The hack, recapped
 * ------------------
 * The smart-card reader supplies a free-running clock (CLK) and a single
 * bidirectional data line (I/O), both at the ISO-7816 elementary time unit
 * (1 ETU = 372 CLK cycles). We abuse a hardware SPI block in SLAVE mode:
 *
 *   - Card CLK  -> SPI SCK input. Every card clock = one SPI bit. 8 SPI bits
 *                  therefore sample 8 consecutive card-clock instants of I/O,
 *                  i.e. ETU_CLOCKS (372) SPI bits == one ISO-7816 ETU.
 *   - Card I/O  -> single half-duplex data line. On STM32 this was SPI
 *                  half-duplex (BIDIMODE) on MISO. On ESP32-C6 the equivalent
 *                  is GPSPI "sio" mode: the FSPID line is used bidirectionally.
 *   - No chip-select exists on the card bus, so (like NSS-soft on STM32) we tie
 *                  the GPSPI CS input permanently asserted via the GPIO matrix
 *                  constant-zero source, so the slave shifts continuously while
 *                  CLK runs.
 *   - LSB-first, 8-bit, SPI mode 0 (CPOL=0/CPHA=0) - identical to the STM32.
 *
 * RX is captured by GDMA into rx_buf, giving a continuous bit buffer that
 * iso7816.c indexes one bit at a time. TX (ATR / status words) is bit-exact
 * data produced by iso7816_encode() and pushed out of the same I/O line by
 * GDMA while the card clocks it.
 *
 * STM32 -> ESP32-C6 mapping
 * -------------------------
 *   SPI1 (LL)                      -> GPSPI2 (Espressif HAL spi_ll)
 *   DMA2 stream2/3 (circular/norm) -> GDMA rx/tx channels
 *   NSS soft                       -> GPSPI CS input tied to const-zero
 *   half-duplex MISO               -> GPSPI sio mode on FSPID
 *   NDTR live remaining count      -> spi_ll_slave_get_rcv_bitlen() live count
 *   DMA circular wrap (hardware)   -> software re-arm on buffer-full (see below)
 *
 * The one genuine silicon difference is continuous capture. STM32 SPI shifts
 * forever with a circular DMA and never has a "length". The ESP32-C6 GPSPI
 * slave + GDMA capture a bounded number of bits per arm, so we re-arm when the
 * buffer fills to emulate the circular behaviour. With CLK ~ a few MHz and the
 * main loop polling continuously, a full RX_BUF_SIZE buffer takes milliseconds
 * to fill while detection takes microseconds, so the re-arm gap is sub-ETU and
 * falls in the reader's inter-byte idle time. Enlarge RX_BUF_SIZE if needed.
 *
 * NOTE: This targets the Espressif HAL shipped with Zephyr (hal_espressif,
 * ESP-IDF v5.x). The register intent is documented at each step so any LL
 * signature drift in a specific hal_espressif revision is trivial to fix during
 * board bring-up.
 */

#include <zephyr/kernel.h>

#include "hal/spi_ll.h"
#include "hal/gdma_ll.h"
#include "hal/gpio_ll.h"
#include "hal/dma_types.h"
#include "soc/spi_struct.h"
#include "soc/gpio_struct.h"
#include "soc/gdma_struct.h"
#include "soc/gpio_sig_map.h"
#include "soc/gdma_channel.h"
#include "esp_rom_gpio.h"
#include "esp_private/periph_ctrl.h"

#include "spi.h"
#include "iso7816.h"

/* ---- Pin map (see boards/esp32c6_devkitc.overlay) -------------------------
 * Any GPIO works because everything is routed through the GPIO matrix.
 */
#define CARD_CLK_GPIO   6   /* Card CLK -> GPSPI2 SCK input                  */
#define CARD_IO_GPIO    7   /* Card I/O <-> GPSPI2 sio (FSPID) data line     */
/* Card RST is GPIO4, handled as a plain Zephyr GPIO in main.c.              */

#define RX_BUF_SIZE     4096
#define RX_ARMED_BITS   (RX_BUF_SIZE * 8)

#define RX_DMA_CH       0   /* GDMA channel used for the RX (in) direction   */
#define TX_DMA_CH       1   /* GDMA channel used for the TX (out) direction  */

/* Peripheral register blocks. &GPSPI2 / &GDMA / &GPIO come from the SoC
 * struct headers and are the same objects the spi_ll/gdma_ll/gpio_ll helpers
 * operate on. */
#define HW   (&GPSPI2)
#define DMA  (&GDMA)

static uint8_t rx_buf[RX_BUF_SIZE] __attribute__((aligned(4)));

/* GDMA descriptors must live in DMA-capable RAM (all SRAM on the C6) and be
 * word aligned. */
static dma_descriptor_t rx_desc __attribute__((aligned(4)));
static dma_descriptor_t tx_desc __attribute__((aligned(4)));

/* Monotonic bit accounting across re-arms (emulates the circular wrap). Each
 * completed arm contributes exactly RX_ARMED_BITS, keeping rx_base_bits a
 * multiple of RX_ARMED_BITS so the (pos % RX_BUF_SIZE) indexing in
 * spi_rx_bit() stays valid. */
static uint64_t rx_base_bits;

/* ------------------------------------------------------------------------- */

/* Busy-wait that counts `count` full card-clock periods on the CLK pin. Reused
 * by spi_wait_etu() and by the TX path to know when the response has been fully
 * clocked out, exactly like the STM32 driver polled PA5 edges. */
static void wait_clocks(int count)
{
	for (int i = 0; i < count; i++) {
		while (!gpio_ll_get_level(&GPIO, CARD_CLK_GPIO));
		while (gpio_ll_get_level(&GPIO, CARD_CLK_GPIO));
	}
}

void spi_wait_etu(int etu)
{
	wait_clocks(etu * ETU_CLOCKS);
}

/* Configure GPSPI2 base settings shared by RX and TX (slave, mode 0,
 * LSB-first, single bidirectional data line). */
static void spi_configure_common(void)
{
	spi_ll_slave_init(HW);
	spi_ll_set_mode(HW, 0);                 /* CPOL=0, CPHA=0                 */
	spi_ll_set_rx_lsbfirst(HW, true);       /* LL_SPI_LSB_FIRST              */
	spi_ll_set_tx_lsbfirst(HW, true);
	HW->user.sio = 1;                       /* single bidirectional data line */
}

void spi_init(void)
{
	/* Clock + reset the peripherals (LL_*_EnableClock equivalents). */
	periph_module_enable(PERIPH_GPSPI2_MODULE);
	periph_module_enable(PERIPH_GDMA_MODULE);

	/* --- GPIO matrix routing ------------------------------------------- */
	/* Card CLK pin: input, feeds the GPSPI2 SCK-in signal. */
	esp_rom_gpio_pad_select_gpio(CARD_CLK_GPIO);
	gpio_ll_input_enable(&GPIO, CARD_CLK_GPIO);
	esp_rom_gpio_connect_in_signal(CARD_CLK_GPIO, FSPICLK_IN_IDX, false);

	/* Card I/O pin: bidirectional. Routed to the FSPID input AND output
	 * signals; in sio mode the peripheral drives it only while transmitting
	 * (usr_mosi) and tristates it while receiving (usr_miso). */
	esp_rom_gpio_pad_select_gpio(CARD_IO_GPIO);
	gpio_ll_input_enable(&GPIO, CARD_IO_GPIO);
	esp_rom_gpio_connect_in_signal(CARD_IO_GPIO, FSPID_IN_IDX, false);
	esp_rom_gpio_connect_out_signal(CARD_IO_GPIO, FSPID_OUT_IDX, false, false);

	/* No card chip-select: tie the GPSPI CS input permanently asserted
	 * (active-low) using the matrix constant-zero source. This is the ESP32
	 * equivalent of NSS-soft on the STM32 and lets the slave shift forever. */
	esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPICS0_IN_IDX, false);

	spi_configure_common();

	/* Bind the GDMA channels to GPSPI2 once. */
	gdma_ll_rx_connect_to_periph(DMA, RX_DMA_CH, GDMA_TRIG_PERIPH_SPI, SOC_GDMA_TRIG_PERIPH_SPI2);
	gdma_ll_tx_connect_to_periph(DMA, TX_DMA_CH, GDMA_TRIG_PERIPH_SPI, SOC_GDMA_TRIG_PERIPH_SPI2);

	/* Disable RX descriptor owner checking so the single descriptor can be
	 * re-armed freely (we manage the wrap in software). */
	gdma_ll_rx_enable_owner_check(DMA, RX_DMA_CH, false);
}

/* (Re)arm a fresh continuous RX capture from the top of rx_buf. */
static void arm_rx(void)
{
	/* Point GDMA at rx_buf via a single self-contained descriptor. */
	rx_desc.dw0.size    = RX_BUF_SIZE;
	rx_desc.dw0.length  = 0;
	rx_desc.dw0.owner   = 1;   /* DMA owns it */
	rx_desc.dw0.suc_eof = 0;
	rx_desc.buffer      = rx_buf;
	rx_desc.next        = NULL;

	gdma_ll_rx_reset_channel(DMA, RX_DMA_CH);
	spi_ll_dma_rx_fifo_reset(HW);
	spi_ll_slave_reset(HW);            /* clears the slave received-bit counter */

	gdma_ll_rx_set_desc_addr(DMA, RX_DMA_CH, (uint32_t)&rx_desc);
	gdma_ll_rx_start(DMA, RX_DMA_CH);

	/* SPI -> receive on the sio line. */
	spi_ll_enable_mosi(HW, false);
	spi_ll_enable_miso(HW, true);
	spi_ll_slave_set_rx_bitlen(HW, RX_ARMED_BITS);
	spi_ll_dma_rx_enable(HW, true);

	spi_ll_apply_config(HW);
	spi_ll_user_start(HW);             /* slave now waits for card CLK */
}

void spi_start_rx(void)
{
	rx_base_bits = 0;
	arm_rx();
}

void spi_stop_rx(void)
{
	spi_ll_dma_rx_enable(HW, false);
	gdma_ll_rx_stop(DMA, RX_DMA_CH);
}

void spi_send(const uint8_t *buf, size_t len)
{
	/* ISO-7816 turnaround guard before driving the line (STM32 used 12 ETU). */
	spi_wait_etu(12);

	/* Tear down the RX path. */
	spi_ll_dma_rx_enable(HW, false);
	gdma_ll_rx_stop(DMA, RX_DMA_CH);

	/* Describe the bit-exact TX buffer for GDMA. iso7816_encode() already
	 * filled the idle bits with 1s, so any trailing over-clocking is benign. */
	tx_desc.dw0.size    = len;
	tx_desc.dw0.length  = len;
	tx_desc.dw0.owner   = 1;
	tx_desc.dw0.suc_eof = 1;
	tx_desc.buffer      = (void *)buf;
	tx_desc.next        = NULL;

	gdma_ll_tx_reset_channel(DMA, TX_DMA_CH);
	spi_ll_dma_tx_fifo_reset(HW);
	gdma_ll_tx_set_desc_addr(DMA, TX_DMA_CH, (uint32_t)&tx_desc);
	gdma_ll_tx_start(DMA, TX_DMA_CH);

	/* SPI -> drive the sio line. */
	spi_ll_enable_miso(HW, false);
	spi_ll_enable_mosi(HW, true);
	spi_ll_set_mosi_bitlen(HW, len * 8);
	spi_ll_dma_tx_enable(HW, true);

	spi_ll_apply_config(HW);
	spi_ll_user_start(HW);

	/* The card supplies the clock; the response is fully shifted out after
	 * len*8 card clocks. Counting CLK edges is deterministic and avoids
	 * depending on a transaction-done flag that, with CS tied low, may not
	 * fire. A small guard covers FIFO/pipeline latency. */
	wait_clocks(len * 8 + ETU_CLOCKS);

	/* Restore the RX side of the peripheral. */
	spi_ll_dma_tx_enable(HW, false);
	gdma_ll_tx_stop(DMA, TX_DMA_CH);
	spi_ll_enable_mosi(HW, false);
	spi_ll_enable_miso(HW, true);
	spi_ll_apply_config(HW);
	/* main.c calls spi_start_rx() after spi_send() to resume capture. */
}

uint64_t spi_rx_bits_written(void)
{
	/* Live count of bits received in the current arm (analogue of reading
	 * STM32's DMA NDTR). */
	uint32_t cur = spi_ll_slave_get_rcv_bitlen(HW);
	if (cur > RX_ARMED_BITS)
		cur = RX_ARMED_BITS;

	/* Buffer full: account the whole (aligned) buffer and re-arm so capture
	 * continues - the software equivalent of the STM32 circular DMA wrap. */
	if (cur >= RX_ARMED_BITS) {
		rx_base_bits += RX_ARMED_BITS;
		arm_rx();
		cur = spi_ll_slave_get_rcv_bitlen(HW);
		if (cur > RX_ARMED_BITS)
			cur = RX_ARMED_BITS;
	}

	return rx_base_bits + cur;
}

int spi_rx_bit(uint64_t pos)
{
	return (rx_buf[(pos / 8) % RX_BUF_SIZE] >> (pos % 8)) & 1;
}

uint32_t spi_rx_ndtr(void)
{
	/* Remaining bytes in the current arm (debug aid, mirrors STM32 NDTR). */
	uint32_t cur = spi_ll_slave_get_rcv_bitlen(HW);
	if (cur > RX_ARMED_BITS)
		cur = RX_ARMED_BITS;
	return (RX_ARMED_BITS - cur) / 8;
}

int spi_rx_ovr(void)
{
	/* The STM32 SPI OVR flag has no behaviourally-relevant equivalent here
	 * (GDMA owns the FIFO). Reported as 0; left as a hook for bring-up. */
	return 0;
}

const uint8_t *spi_rx_buf(void)
{
	return rx_buf;
}
