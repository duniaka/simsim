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

#define DMA2_STREAM2_IRQN    58 /* STM32F411 vector table: DMA2 Stream2 global IRQ (RX) */
#define DMA2_STREAM3_IRQN    59 /* STM32F411 vector table: DMA2 Stream3 global IRQ (TX) */
#define RX_ISR_IRQ_PRIO      1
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
static void iso7816_io_rx_isr(const void *arg);

/* IRQ_CONNECT's isr_param must be a compile-time constant (it's placed into
 * the static software ISR table), so the caller-owned `su` pointer can't go
 * through it directly even though it's only known at init time. These two
 * back-pointers, set once in iso7816_io_init and read only by the ISRs, are the
 * standard workaround — the rest of the driver still touches nothing but
 * the caller-owned struct. */
static struct iso7816_io *tx_isr_su;
static struct iso7816_io *rx_isr_su;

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

/* One sample at absolute index `at`, wrapped onto the ring. The free-running
 * decoder reads a single point per etu (no vote window), so there is nothing to
 * straddle the wrap point — just mask and index. Idle line is high == 1. */
static bool sample_abs(const uint8_t *buf, uint64_t at)
{
	uint32_t s = (uint32_t)(at & RING_MASK);
	return (buf[s >> 3] >> (7 - (s & 7))) & 1;
}

/* First idle-high (== 1) sample at or after from_abs, else -1 if the window is
 * all low. Bounded to one ring lap like find_edge_abs. Used to confirm the line
 * idled high before locking on a start edge (see iso7816_io_receive_byte): a
 * start bit is a 1->0 transition, never a line that was simply parked low. A
 * per-sample scan is fine here — the leading low run it walks is short (the
 * normal idle sample is high, so it returns at from_abs immediately). */
static int64_t find_idle_abs(const uint8_t *buf, uint64_t from_abs, uint64_t end_abs)
{
	uint64_t span = end_abs - from_abs;

	if (span > RING_SAMPLES)
		span = RING_SAMPLES;

	for (uint64_t i = 0; i < span; i++)
		if (sample_abs(buf, from_abs + i))
			return (int64_t)(from_abs + i);

	return -1;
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
	su->wake = NULL;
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
	/* half/full-transfer IRQs are the wake source: they fire as the circular ring
	 * fills, so the caller's pump can sleep on a sem instead of busy-polling. */
	LL_DMA_EnableIT_HT(DMA_DEV, DMA_RX_STREAM);
	LL_DMA_EnableIT_TC(DMA_DEV, DMA_RX_STREAM);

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

	/* SPI itself stays disabled here — see iso7816_io_start_rx(): enabling it
	 * before the RX DMA request is armed lets the shift register free-run
	 * unread and overrun before anything is listening. */
	LL_SPI_SetTransferDirection(SPI_DEV, LL_SPI_HALF_DUPLEX_RX);

	tx_isr_su = su;
	IRQ_CONNECT(DMA2_STREAM3_IRQN, TX_ISR_IRQ_PRIO, iso7816_io_tx_isr, NULL, 0);
	irq_enable(DMA2_STREAM3_IRQN);

	rx_isr_su = su;
	IRQ_CONNECT(DMA2_STREAM2_IRQN, RX_ISR_IRQ_PRIO, iso7816_io_rx_isr, NULL, 0);
	irq_enable(DMA2_STREAM2_IRQN);
}

void iso7816_io_set_wake(struct iso7816_io *su, struct k_sem *wake)
{
	su->wake = wake;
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

	/* Prime the ring to the idle line (high == 0xFF) before any samples land.
	 * A slot the DMA has not written yet then reads as idle, never as a low
	 * start bit. Without this, the buffer's stale contents (BSS-zero on the
	 * first arm = all-low) let the one-time grid lock trip on a phantom start
	 * edge in unwritten memory: the decoder reads ahead of the DMA write point
	 * and frames a bogus 0x00 char — low data, then a real idle-high parity bit
	 * once the writes catch up, which is the tell-tale parity error. */
	memset(su->rx_buf, 0xFF, ISO7816_IO_RX_BUF_LEN);

	LL_DMA_SetMemoryAddress(DMA_DEV, DMA_RX_STREAM, (uint32_t)su->rx_buf);
	LL_DMA_SetDataLength(DMA_DEV, DMA_RX_STREAM, ISO7816_IO_RX_BUF_LEN);
	LL_DMA_EnableStream(DMA_DEV, DMA_RX_STREAM);

	/* Enable SPI only now that the DMA stream is already primed and waiting,
	 * then arm its RX DMA request last. Between a TX finishing (restore_rx)
	 * and this call, SPI is left disabled on purpose: if it were enabled
	 * early, the reader's clock would keep shifting bits into the SPI shift
	 * register with nothing driving DMA yet, RXNE would never get cleared,
	 * and the register would overrun (SPI_SR OVR) before this function ever
	 * runs. Whatever stale/duplicated byte the peripheral was sitting on
	 * then gets handed to DMA the moment EnableDMAReq_RX turns on — with no
	 * corresponding activity on the wire at all, which is why this looked
	 * like 1-2 fabricated bytes ahead of the real reception. Enabling SPI
	 * and the DMA request back-to-back like this leaves no window for that
	 * to build up: the shift register has nothing pending when DMA starts
	 * listening, so there's nothing for it to hand over. */
	LL_SPI_Enable(SPI_DEV);
	LL_SPI_EnableDMAReq_RX(SPI_DEV);
}

/* rx_bit sentinels (rx_bit >= 0 is the next data/parity bit being assembled):
 *   RX_UNLOCKED — never phase-locked yet; find the first start edge (once).
 *   RX_HUNT     — locked; sampling the etu grid one point at a time for the
 *                 next start bit (high = idle/guard, step an etu; low = start). */
#define RX_UNLOCKED (-1)
#define RX_HUNT     (-2)

/*
 * Free-running T=0 decoder. It phase-locks the etu grid exactly once (on the
 * first start edge) and then samples one point per etu straight off that grid,
 * never realigning. This is sound only because the reader clocks our sampler
 * (SPI slave): a sample count is an etu count with zero drift, and ISO 7816
 * guard time is a whole number of etus — so every later start edge falls on the
 * grid the first one fixed, and every advance here is an exact multiple of f,
 * which keeps the grid phase-true even across a garbled byte or a ring overrun.
 * The one thing it does not survive is the reader restarting its clock at a new
 * phase; that needs a re-lock (a fresh iso7816_io_start_rx).
 */
enum iso7816_io_rx iso7816_io_receive_byte(struct iso7816_io *su, struct iso7816_io_byte *out)
{
	if (su->tx_active)
		return ISO7816_IO_RX_NONE;

	uint64_t wpos = rx_sample_count(su);
	int f = su->cfg.etu_clocks;

	/* Hold the write pointer back by one byte (8 samples). NDTR decrements as the
	 * DMA issues a transfer, which can be a beat ahead of the SRAM write becoming
	 * visible to the CPU — so the most-recent byte isn't safe to sample yet.
	 * Without this margin the decoder can read one bit past the true write point
	 * and pick up the idle-primed (0xFF) ring tail as a phantom high bit (e.g. P1
	 * 0x04 -> 0x84 with a parity failure). 8 samples is far below one etu (f), so
	 * the added latency is negligible and the ring can't lap. */
	if (wpos >= 8)
		wpos -= 8;
	else
		wpos = 0;

	for (;;) {
		if (su->rx_bit == RX_UNLOCKED) {
			/* one-time lock: anchor the grid on the first start edge. This
			 * lock is the only one — a bad phase here poisons the whole
			 * session — so it must be a real 1->0 transition, and then the
			 * start bit must still read low at its centre (rejecting a lone
			 * idle glitch) before committing.
			 *
			 * The 1->0 requirement matters because the I/O line can be parked
			 * LOW when the reader's clock stops (open-drain released idles
			 * high, but a clock stopped mid-drive leaves it low), and those
			 * stale low samples are the first thing captured when it resumes.
			 * Locking on the first low would then anchor the grid on a
			 * non-start-bit. So confirm the line idled high first, and take
			 * the falling edge after that. */
			int64_t idle = find_idle_abs(su->rx_buf, su->rx_pos, wpos);

			if (idle < 0) {
				su->rx_pos = wpos; /* still low/unsettled; no idle seen yet */
				return ISO7816_IO_RX_NONE;
			}

			int64_t edge = find_edge_abs(su->rx_buf, (uint64_t)idle, wpos);

			if (edge < 0) {
				su->rx_pos = (uint64_t)idle; /* idle confirmed; edge not here yet */
				return ISO7816_IO_RX_NONE;
			}

			uint64_t center = (uint64_t)edge + f / 2;

			if (wpos <= center)
				return ISO7816_IO_RX_NONE; /* start-bit centre not buffered yet */

			if (sample_abs(su->rx_buf, center)) {
				su->rx_pos = (uint64_t)edge + 1; /* glitch; hunt past it */
				continue;
			}

			su->rx_start = (uint64_t)edge; /* grid anchor + this char's start */
			su->rx_acc = 0;
			su->rx_bit = 0; /* the edge we found IS the start bit; decode data */
		}

		if (su->rx_bit == RX_HUNT) {
			/* locked: one sample at the centre of the next etu's start slot */
			uint64_t center = su->rx_start + (uint32_t)f / 2;

			if (wpos <= center)
				return ISO7816_IO_RX_NONE; /* not buffered yet */

			if (sample_abs(su->rx_buf, center)) {
				su->rx_start += f; /* idle/guard etu; step the grid */
				continue;
			}

			su->rx_acc = 0;
			su->rx_bit = 0; /* start bit on the grid; decode data */
		}

		/* assembling: sample the centre of data bit rx_bit (0..7), then parity (8) */
		uint64_t center = su->rx_start + (uint64_t)f * (su->rx_bit + 1) + f / 2;

		if (wpos <= center)
			return ISO7816_IO_RX_NONE; /* not buffered yet */

		bool bit = sample_abs(su->rx_buf, center);

		if (su->rx_bit < 8) {
			su->rx_acc |= (uint8_t)bit << su->rx_bit;
			su->rx_bit++;
			continue;
		}

		/* rx_bit == 8: bit just sampled is the parity bit */
		int ones = __builtin_popcount(su->rx_acc) + bit;

		out->val = su->rx_acc;
		out->core_time = core_time_now();

		su->rx_start += (uint64_t)f * 10; /* next start slot: past the 10-etu frame */
		su->rx_bit = RX_HUNT;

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

	/* SPI stays disabled here, on purpose — see iso7816_io_start_rx(). It is
	 * only re-enabled there, back-to-back with arming the RX DMA request, so
	 * there is never a window where SPI is listening with nothing draining
	 * it. iso7816_io_start_rx() runs once the caller sees tx_active go
	 * false (session.c's rx_arm_pending), so this handoff is not lost. */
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

/* DMA2 Stream2 (RX) half/full-transfer IRQ: fresh oversamples just landed in the
 * circular ring. It only nudges the caller's wake sem so the pump drains
 * receive_byte instead of busy-polling — it touches no decode state, that all
 * stays on the card thread. NULL wake (set_wake never called) => silent no-op. */
static void iso7816_io_rx_isr(const void *arg)
{
	(void)arg;
	struct iso7816_io *su = rx_isr_su;

	if (LL_DMA_IsActiveFlag_HT2(DMA_DEV))
		LL_DMA_ClearFlag_HT2(DMA_DEV);
	if (LL_DMA_IsActiveFlag_TC2(DMA_DEV))
		LL_DMA_ClearFlag_TC2(DMA_DEV);

	if (su->wake)
		k_sem_give(su->wake);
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
