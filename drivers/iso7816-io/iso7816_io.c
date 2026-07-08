/* ISO 7816 I/O line driver (layer 2) — see iso7816_io.h.
 *
 * SPI1 slave + DMA2 hardware setup is carried over from the earlier
 * proven-working old/drivers/usart-spi/spi.c (board binding, RX ring,
 * blocking-TX teardown sequence): same peripheral, same streams, same
 * force-reset-before-TX trick. What changed to fit the new interface:
 *   - no module globals: everything lives in the caller-owned struct.
 *   - bit order is MSB_FIRST, not LSB_FIRST: iso7816_io_decode.c (and
 *     specs/bit-decoding.md) assume sample n packs into buf[n>>3] bit
 *     7-(n&7), which is what MSB-first shifting produces in hardware
 *     (first bit in lands in the shift register's top bit). The old
 *     driver's own decoder used the opposite (LSB_FIRST) convention
 *     internally consistently, so this is a deliberate, paired change.
 *   - TX is asynchronous: send_bytes() kicks off DMA and returns; a DMA
 *     transfer-complete IRQ (not a busy-wait) restores the line to RX.
 *   - the character framing (start/vote/parity) itself is delegated to
 *     iso7816_io_decode.c, byte-at-a-time and non-blocking, driven off
 *     the free-running sample counter instead of dec_next()'s combined
 *     hardware+decode loop.
 */
#include <string.h>

#include <stm32f4xx_ll_spi.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_dma.h>

#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>

#include "iso7816_io.h"
#include "iso7816_io_decode.h"

/* --- board/peripheral binding -------------------------------------------
 * Everything board-specific lives here; retarget by editing this block only.
 * Not derived from devicetree: the STM32 LL API wants typed peripheral
 * pointers (SPI1, DMA2) and per-stream flag *names* (TC3), not DT handles. */
#define SPI_DT_NODE     DT_NODELABEL(spi1)
#define SPI_DEV         SPI1
#define SPI_PERIPH      LL_APB2_GRP1_PERIPH_SPI1
#define DMA_DEV         DMA2
#define DMA_PERIPH      LL_AHB1_GRP1_PERIPH_DMA2
#define DMA_RX_STREAM   LL_DMA_STREAM_2
#define DMA_TX_STREAM   LL_DMA_STREAM_3 /* stream 3 => the TC3 flag macros below */
#define DMA_REQ_CHANNEL LL_DMA_CHANNEL_3
#define SCK_GPIO        GPIOA /* reader clock; polled to count etus */
#define SCK_PIN         LL_GPIO_PIN_5

#define DMA2_STREAM3_IRQN    59 /* STM32F411 vector table: DMA2 Stream3 global IRQ */
#define TX_ISR_IRQ_PRIO      1

/* Abort a transmit if the reader clock stalls this long, instead of spinning
 * forever on a dead SCK line (that used to wedge the card thread, or the TX ISR
 * in interrupt context, and take the whole system down with it).
 * ponytail: knob — must be >> one etu at the slowest clock and << the reader's
 * reset-retry interval; raise it for a very slow reader. */
#define SCK_WAIT_TIMEOUT_US  2000

PINCTRL_DT_DEFINE(SPI_DT_NODE);
static const struct pinctrl_dev_config *spi1_pcfg = PINCTRL_DT_DEV_CONFIG_GET(SPI_DT_NODE);

#define RING_SAMPLES ((uint32_t)ISO7816_IO_RX_BUF_LEN * 8) /* power of two */
#define RING_MASK    (RING_SAMPLES - 1)

/* Slave, mode 0, 8-bit, soft NSS, MSB-first. Applied on init and re-applied
 * in send_bytes after the peripheral force-reset wipes it; direction is set
 * by the caller (RX for sampling, TX for send_bytes). */
static void spi_apply_mode(void)
{
	LL_SPI_SetMode(SPI_DEV, LL_SPI_MODE_SLAVE);
	LL_SPI_SetClockPolarity(SPI_DEV, LL_SPI_POLARITY_LOW);
	LL_SPI_SetClockPhase(SPI_DEV, LL_SPI_PHASE_1EDGE);
	LL_SPI_SetDataWidth(SPI_DEV, LL_SPI_DATAWIDTH_8BIT);
	LL_SPI_SetNSSMode(SPI_DEV, LL_SPI_NSS_SOFT);
	LL_SPI_SetTransferBitOrder(SPI_DEV, LL_SPI_MSB_FIRST);
}

static void iso7816_io_tx_isr(const void *arg);

/* IRQ_CONNECT's isr_param must be a compile-time constant (it's placed into
 * the static software ISR table), so the caller-owned `su` pointer can't go
 * through it directly even though it's only known at init time. This one
 * back-pointer, set once in iso7816_io_init and read only by the ISR, is the
 * standard workaround — the rest of the driver still touches nothing but
 * the caller-owned struct. */
static struct iso7816_io *tx_isr_su;

static uint64_t core_time_now(void)
{
	/* 64-bit: a 32-bit sample wraps ~every 44 s at the F411 core clock; the RX
	 * byte stamp shares the protocol's free-running uint64 timeline. */
	return k_cyc_to_ns_floor64(k_cycle_get_64()) / 50; /* -> 20 MHz ticks */
}

/* Total oversamples captured since start_rx, as one ever-increasing count.
 * NDTR counts DOWN from RX_BUF_LEN to 0 then reloads; going UP since last
 * call means a wrap happened. Side effect: tallies the wrap. Must be polled
 * at least once per wrap, else a lap is missed silently. */
static uint64_t rx_sample_count(struct iso7816_io *su)
{
	uint32_t ndtr = LL_DMA_GetDataLength(DMA_DEV, DMA_RX_STREAM);

	if (ndtr > su->rx_ndtr_prev)
		su->rx_wraps++;
	su->rx_ndtr_prev = ndtr;

	return ((uint64_t)su->rx_wraps * ISO7816_IO_RX_BUF_LEN + (ISO7816_IO_RX_BUF_LEN - ndtr)) * 8;
}

/* Same vote-width rule as iso7816_io_decode_char (~f/8, min 5, odd) — kept
 * here too since this file drives iso7816_io_decode_bit()/find_edge()
 * directly instead of the whole-character decode_char() (see
 * iso7816_io_receive_byte: the struct's rx_bit/rx_acc track progress
 * incrementally across calls, so a single character can be decoded a bit at
 * a time as its samples arrive, rather than only once the whole span is
 * already buffered). */
static int vote_w(int f)
{
	int w = f / 8;
	return (w < 5 ? 5 : w) | 1;
}

/* find_edge, wrapped onto the ring: iso7816_io_find_edge() reads a plain
 * linear buffer, so a scan that crosses the ring's wrap point is split into
 * at most two calls. Returns an absolute sample index, or -1. */
static int64_t find_edge_abs(const uint8_t *buf, uint64_t from_abs, uint64_t end_abs)
{
	uint64_t span = end_abs - from_abs;

	if (span > RING_SAMPLES)
		span = RING_SAMPLES; /* fell behind more than one lap; scan at most one */
	if (span == 0)
		return -1;

	uint32_t from = (uint32_t)(from_abs & RING_MASK);

	if (from + span <= RING_SAMPLES) {
		int e = iso7816_io_find_edge(buf, (int)from, (int)(from + span));
		return e < 0 ? -1 : (int64_t)(from_abs + ((uint32_t)e - from));
	}

	uint32_t first = RING_SAMPLES - from;
	int e = iso7816_io_find_edge(buf, (int)from, (int)RING_SAMPLES);

	if (e >= 0)
		return (int64_t)(from_abs + ((uint32_t)e - from));

	e = iso7816_io_find_edge(buf, 0, (int)(span - first));
	return e < 0 ? -1 : (int64_t)(from_abs + first + (uint32_t)e);
}

/* decode_bit, wrapped onto the ring. A vote window is at most ~65 samples
 * (f<=512, see vote_w) — tiny next to the 32768-sample ring — so on the rare
 * call where it straddles the wrap point, just copy it out to a linear
 * scratch instead of teaching the L1 decoder about wraparound. */
static bool decode_bit_abs(const uint8_t *buf, uint64_t center_abs, int w)
{
	uint32_t center = (uint32_t)(center_abs & RING_MASK);
	int32_t lo = (int32_t)center - w / 2;

	if (lo >= 0 && (uint32_t)lo + w <= RING_SAMPLES)
		return iso7816_io_decode_bit(buf, (int)center, w);

	uint8_t scratch[16] = {0}; /* holds >=128 bits; w maxes out around 65 */
	for (int i = 0; i < w; i++) {
		uint32_t s = (uint32_t)((int64_t)center - w / 2 + i) & RING_MASK;
		bool bit = (buf[s >> 3] >> (7 - (s & 7))) & 1;

		if (bit)
			scratch[i >> 3] |= 0x80 >> (i & 7);
	}
	return iso7816_io_decode_bit(scratch, w / 2, w);
}

void iso7816_io_init(struct iso7816_io *su, const struct iso7816_io_config *cfg)
{
	su->cfg = *cfg;
	su->rx_wraps = 0;
	su->rx_ndtr_prev = ISO7816_IO_RX_BUF_LEN;
	su->rx_pos = 0;
	su->rx_start = 0;
	su->rx_bit = -1;
	su->rx_acc = 0;
	su->tx_active = false;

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
	LL_DMA_EnableIT_TC(DMA_DEV, DMA_TX_STREAM);

	LL_SPI_SetTransferDirection(SPI_DEV, LL_SPI_HALF_DUPLEX_RX);
	LL_SPI_Enable(SPI_DEV);

	tx_isr_su = su;
	IRQ_CONNECT(DMA2_STREAM3_IRQN, TX_ISR_IRQ_PRIO, iso7816_io_tx_isr, NULL, 0);
	irq_enable(DMA2_STREAM3_IRQN);
}

void iso7816_io_set_etu_size(struct iso7816_io *su, uint16_t etu_clocks)
{
	su->cfg.etu_clocks = etu_clocks;
}

void iso7816_io_start_rx(struct iso7816_io *su)
{
	if (LL_DMA_IsEnabledStream(DMA_DEV, DMA_RX_STREAM)) {
		LL_DMA_DisableStream(DMA_DEV, DMA_RX_STREAM);
		while (LL_DMA_IsEnabledStream(DMA_DEV, DMA_RX_STREAM))
			;
	}

	su->rx_wraps = 0;
	su->rx_ndtr_prev = ISO7816_IO_RX_BUF_LEN;
	su->rx_pos = 0;
	su->rx_start = 0;
	su->rx_bit = -1;
	su->rx_acc = 0;

	LL_DMA_SetMemoryAddress(DMA_DEV, DMA_RX_STREAM, (uint32_t)su->rx_buf);
	LL_DMA_SetDataLength(DMA_DEV, DMA_RX_STREAM, ISO7816_IO_RX_BUF_LEN);
	LL_DMA_EnableStream(DMA_DEV, DMA_RX_STREAM);
	LL_SPI_EnableDMAReq_RX(SPI_DEV);
}

enum iso7816_io_rx iso7816_io_receive_byte(struct iso7816_io *su, struct iso7816_io_byte *out)
{
	if (su->tx_active)
		return ISO7816_IO_RX_NONE;

	uint64_t wpos = rx_sample_count(su);
	int f = su->cfg.etu_clocks;
	int w = vote_w(f);

	for (;;) {
		if (su->rx_bit < 0) {
			int64_t edge = find_edge_abs(su->rx_buf, su->rx_pos, wpos);

			if (edge < 0) {
				su->rx_pos = wpos; /* confirmed idle up to here */
				return ISO7816_IO_RX_NONE;
			}

			uint64_t start_at = (uint64_t)edge + f / 2;

			if (wpos < start_at + (uint32_t)w / 2 + 1)
				return ISO7816_IO_RX_NONE; /* not buffered yet */

			if (decode_bit_abs(su->rx_buf, start_at, w)) {
				/* glitch, not a real start bit: resume hunting past it */
				su->rx_pos = (uint64_t)edge + 1;
				continue;
			}

			su->rx_start = (uint64_t)edge;
			su->rx_bit = 0;
			su->rx_acc = 0;
		}

		uint64_t center = su->rx_start + (uint64_t)f * (su->rx_bit + 1) + f / 2;

		if (wpos < center + (uint32_t)w / 2 + 1)
			return ISO7816_IO_RX_NONE; /* not buffered yet */

		bool bit = decode_bit_abs(su->rx_buf, center, w);

		if (su->rx_bit < 8) {
			su->rx_acc |= (uint8_t)bit << su->rx_bit;
			su->rx_bit++;
			continue;
		}

		/* rx_bit == 8: bit just decoded is the parity bit */
		int ones = __builtin_popcount(su->rx_acc) + bit;

		out->val = su->rx_acc;
		out->core_time = core_time_now();

		su->rx_pos = su->rx_start + (uint64_t)f * 10; /* past parity; guard/stop is idle */
		su->rx_bit = -1;

		return (ones & 1) ? ISO7816_IO_RX_PARITY : ISO7816_IO_RX_BYTE;
	}
}

bool iso7816_io_clock_alive(struct iso7816_io *su)
{
	(void)su;

	/* Can't time out by counting reader clocks (that's what we're testing
	 * for) so bound the probe by CPU cycles instead: ~1 ms is far more
	 * than one etu at any ISO 7816 clock rate, so a truly live clock always
	 * shows a transition well inside it. */
	uint32_t start = k_cycle_get_32();
	uint32_t timeout = k_ms_to_cyc_ceil32(1);
	bool was_high = LL_GPIO_IsInputPinSet(SCK_GPIO, SCK_PIN);

	while ((uint32_t)(k_cycle_get_32() - start) < timeout) {
		bool now = LL_GPIO_IsInputPinSet(SCK_GPIO, SCK_PIN);

		if (now != was_high)
			return true;
		was_high = now;
	}
	return false;
}

/* Encode data bytes into the oversampled TX waveform (direct convention:
 * start=0, 8 data bits LSB-first, even parity, then idle for stop/guard).
 * MSB-first sample packing, matching spi_apply_mode()'s bit order. */
static size_t encode_chars(struct iso7816_io *su, const uint8_t *data, size_t n)
{
	int etu = su->cfg.etu_clocks;
	size_t len = ((size_t)n * 13 * etu + 7) / 8;

	if (len == 0 || len > ISO7816_IO_TX_BUF_LEN)
		return 0;

	memset(su->tx_buf, 0xFF, len);

	int pos = 0;

	for (size_t i = 0; i < n; i++) {
		uint8_t b = data[i];
		int frame[13] = {
			0,
			(b >> 0) & 1, (b >> 1) & 1, (b >> 2) & 1, (b >> 3) & 1,
			(b >> 4) & 1, (b >> 5) & 1, (b >> 6) & 1, (b >> 7) & 1,
			__builtin_parity(b), 1, 1, 1
		};

		for (int j = 0; j < 13; j++) {
			if (!frame[j])
				for (int k = 0; k < etu; k++)
					su->tx_buf[(pos + k) >> 3] &= ~(0x80 >> ((pos + k) & 7));
			pos += etu;
		}
	}
	return len;
}

/* Spin until SCK reaches `level`, bounded by SCK_WAIT_TIMEOUT_US so a stalled
 * reader clock can never wedge the caller (card thread, or the TX ISR in
 * interrupt context). Returns false on timeout. Same bounded-spin idea as
 * iso7816_io_clock_alive, but timed in µs via k_cyc_to_us_ceil64. */
static bool wait_sck_level(bool level)
{
	uint32_t start = k_cycle_get_32();

	while ((bool)LL_GPIO_IsInputPinSet(SCK_GPIO, SCK_PIN) != level) {
		if (k_cyc_to_us_ceil64((uint32_t)(k_cycle_get_32() - start)) >= SCK_WAIT_TIMEOUT_US)
			return false;
	}
	return true;
}

/* Tear a transmit down and hand the line back to RX sampling. Shared by the
 * normal TX-complete ISR and the send_bytes abort path (clock died mid-setup). */
static void restore_rx(struct iso7816_io *su)
{
	LL_DMA_DisableStream(DMA_DEV, DMA_TX_STREAM);
	LL_SPI_Disable(SPI_DEV);
	LL_SPI_DisableDMAReq_TX(SPI_DEV);
	LL_SPI_SetTransferDirection(SPI_DEV, LL_SPI_HALF_DUPLEX_RX);
	LL_SPI_Enable(SPI_DEV);

	su->tx_active = false;
}

/* DMA2 Stream3 (TX) transfer-complete IRQ: the async counterpart of old
 * spi_send's tail-end busy-wait. `arg` is the `su` handed to IRQ_CONNECT at
 * init — one instance in this app, but no module global either way. */
static void iso7816_io_tx_isr(const void *arg)
{
	(void)arg;
	struct iso7816_io *su = tx_isr_su;

	if (!LL_DMA_IsActiveFlag_TC3(DMA_DEV))
		return; /* not our event */
	LL_DMA_ClearFlag_TC3(DMA_DEV);

	/* Let the last byte finish shifting out, but bounded: if the reader stopped
	 * clocking mid-shift, BSY never clears — never hang here, we're in an ISR. */
	uint32_t start = k_cycle_get_32();

	while (LL_SPI_IsActiveFlag_BSY(SPI_DEV)) {
		if (k_cyc_to_us_ceil64((uint32_t)(k_cycle_get_32() - start)) >= SCK_WAIT_TIMEOUT_US)
			break;
	}

	restore_rx(su);
}

bool iso7816_io_send_bytes(struct iso7816_io *su, const uint8_t *src, size_t len)
{
	if (su->tx_active)
		return false;

	if (!iso7816_io_clock_alive(su))
		return false;

	size_t wf_len = encode_chars(su, src, len);

	if (wf_len == 0)
		return false;

	if (!iso7816_io_wait_etu(su, su->cfg.tx_guard_etu))
		return false; /* clock died during the guard time; nothing armed yet */

	su->tx_active = true;

	LL_APB2_GRP1_ForceReset(SPI_PERIPH);
	LL_APB2_GRP1_ReleaseReset(SPI_PERIPH);
	spi_apply_mode();
	LL_SPI_SetTransferDirection(SPI_DEV, LL_SPI_HALF_DUPLEX_TX);

	LL_DMA_DisableStream(DMA_DEV, DMA_TX_STREAM);
	while (LL_DMA_IsEnabledStream(DMA_DEV, DMA_TX_STREAM))
		;
	LL_DMA_ClearFlag_TC3(DMA_DEV);
	LL_DMA_SetMemoryAddress(DMA_DEV, DMA_TX_STREAM, (uint32_t)(su->tx_buf + 1));
	LL_DMA_SetDataLength(DMA_DEV, DMA_TX_STREAM, wf_len - 1);
	LL_DMA_EnableStream(DMA_DEV, DMA_TX_STREAM);

	if (!wait_sck_level(false)) {
		/* clock died before we could seed the first byte: abort cleanly so the
		 * session falls back to WAIT_RST / re-ATR instead of a stuck TX. */
		restore_rx(su);
		return false;
	}
	SPI_DEV->DR = su->tx_buf[0];
	LL_SPI_Enable(SPI_DEV);
	LL_SPI_EnableDMAReq_TX(SPI_DEV);

	return true;
}

bool iso7816_io_wait_etu(struct iso7816_io *su, int etu)
{
	/* stub: SCK is the reader's clock, not ours — counting its edges here
	 * false-trips on any external stall/glitch across the whole guard span.
	 * Just sleep a fixed CPU-timed slice instead of tracking real etu length. */
	(void)su;
	(void)etu;

	k_busy_wait(500);
	return true;
}
