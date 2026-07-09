/* ISO 7816 card-session relay (layer 2) — see iso7816_session.h.
 *
 * A dumb byte relay wrapped around iso7816_io: wait for the reader's RST, clock
 * out the stored ATR, then relay bytes both ways until the next reset. Owns the
 * RST line (PA4); everything about what the bytes MEAN lives above (the browser).
 *
 * Threading: step() runs the receive/relay side on the card thread and is the
 * sole caller of the iso7816_io transceiver. send()/set_atr()/set_pps() come in
 * from the bridge thread and only stage state behind tx_lock, so a browser reply
 * can never race a receive on the wire. Events flow up through evt_q (k_msgq is
 * the multi-producer lock: step posts wire events, set_pps posts MODE_UPDATE). */
#include "iso7816_session.h"
#include "iso7816_io.h"

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(iso7816_session, LOG_LEVEL_INF);

/* Reader RST line (PA4), from the board overlay. Board binding, so module-static
 * like iso7816_io's SCK/MISO pins — there is exactly one RST pin to own. */
static const struct gpio_dt_spec rst_spec =
	GPIO_DT_SPEC_GET(DT_NODELABEL(rst_pin), gpios);

/* Power-on default so a cold reset before any SET_ATR still answers. Minimal but
 * ISO 7816-3 valid: TS=0x3B (direct convention), T0=0x00 (T=0, no interface or
 * historical bytes). The browser normally overrides this via SET_ATR. */
static const uint8_t default_atr[] = { 0x3B, 0x00 };

/* Calibration knobs for the cold-start reset dance. Many readers assert RST once
 * at a low class voltage to probe, then again at the operating voltage; we can't
 * sense VCC, so we treat the first edge of a cold start as the 1.8 V probe and
 * answer the second. Set RST_SKIP_PROBE 0 for a reader that resets exactly once.
 * PROBE_WINDOW_MS abandons a lone probe edge that never gets its follow-up.
 * ponytail: heuristic tuned to the bench reader; both are knobs, not constants. */
#define RST_SKIP_PROBE   1
#define PROBE_WINDOW_MS  1000

/* Free-running CPU counter normalized to 20 MHz ticks (50 ns), the protocol's one
 * timeline (specs/protocol.md). Used for every event except RX_BYTE, which carries
 * the stamp iso7816_io captured when the byte finished framing. */
static uint64_t core_time_now(void)
{
	/* 64-bit cycle count: a 32-bit sample wraps every ~44 s at the F411 core
	 * clock and would corrupt the protocol's free-running uint64 timeline. */
	return k_cyc_to_ns_floor64(k_cycle_get_64()) / 50;
}

/* Is a send still clocking out of the transceiver? No public predicate for it, so
 * read io's tx_active directly — session and io are one co-designed module.
 * ponytail: intentional cross-layer read; add iso7816_io_tx_busy() if a second
 * caller ever needs it. */
static bool tx_busy(const struct iso7816_session *s)
{
	return s->io->tx_active;
}

/* Queue one event for step() to return. Drops on a full queue rather than blocking
 * the card loop (the client notices via the frame-ID gap; see the header). */
static void post(struct iso7816_session *s, enum iso7816_session_evt type,
		 uint8_t byte, bool valid, uint64_t core_time)
{
	struct iso7816_session_msg msg = {
		.type = type, .byte = byte, .valid = valid, .core_time = core_time,
	};

	k_msgq_put(&s->evt_q, &msg, K_NO_WAIT);
}

/* True once per rising RST edge, oldest first — never merges a probe+reset pair. */
static bool rst_edge(struct iso7816_session *s)
{
	uint32_t now = (uint32_t)atomic_get(&s->rst_edges);

	if (s->rst_edges_seen == now)
		return false;
	s->rst_edges_seen++;
	return true;
}

static void rst_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(pins);
	struct iso7816_session *s = CONTAINER_OF(cb, struct iso7816_session, rst_cb);

	/* Reject runt edges: only count it if RST is still high in-ISR. */
	if (gpio_pin_get_dt(&rst_spec)) {
		atomic_inc(&s->rst_edges);
		if (s->wake)
			k_sem_give(s->wake); /* wake the pump now: ATR window is tight */
	}
}

/* Send whatever is staged in tx_pend, posting a TX_BYTE per byte. Copies out under
 * tx_lock (one memcpy) then transmits unlocked so the bridge's send() isn't held
 * off by the encode. A dead clock drops the reply (nothing else can send it). */
static void flush_tx(struct iso7816_session *s)
{
	if (s->tx_pend_len == 0 || tx_busy(s))
		return;

	k_mutex_lock(&s->tx_lock, K_FOREVER);
	size_t n = s->tx_pend_len;

	memcpy(s->tx_flush, s->tx_pend, n);
	s->tx_pend_len = 0; /* consumed; further send()s gate on tx_busy once TX starts */
	k_mutex_unlock(&s->tx_lock);

	if (iso7816_io_send_bytes(s->io, s->tx_flush, n)) {
		uint64_t t = core_time_now(); /* one stamp for the burst: queued, not clocked */

		for (size_t i = 0; i < n; i++)
			post(s, ISO7816_SESSION_EVT_TX_BYTE, s->tx_flush[i], true, t);
	}
}

/* Clock the stored ATR out, then arm RX for the first command. On success:
 * START_CLOCKING (once), a TX_BYTE per ATR byte, then READY. A dead clock or an
 * empty ATR can't answer — fall back to waiting for the next reset. */
static void send_atr(struct iso7816_session *s)
{
	k_mutex_lock(&s->tx_lock, K_FOREVER);
	size_t n = s->atr_len;

	if (n)
		memcpy(s->tx_flush, s->atr, n);
	k_mutex_unlock(&s->tx_lock);

	if (n && iso7816_io_send_bytes(s->io, s->tx_flush, n)) {
		uint64_t t = core_time_now();

		if (!s->clocking) {
			s->clocking = true;
			post(s, ISO7816_SESSION_EVT_START_CLOCKING, 0, false, t);
		}
		for (size_t i = 0; i < n; i++)
			post(s, ISO7816_SESSION_EVT_TX_BYTE, s->tx_flush[i], true, t);
		post(s, ISO7816_SESSION_EVT_READY, 0, false, core_time_now());

		/* Don't arm RX yet: send_bytes is async, so the ATR is still clocking
		 * out. Arming here anchors the free-running grid across the dirty
		 * TX->RX turnaround (a short line glitch the one-time lock mistakes for
		 * a start bit, plus reading ahead of the DMA write point). Defer the arm
		 * to RELAY, once the send has fully drained. */
		s->rx_arm_pending = true;
		s->state = ISO7816_SESSION_RELAY;
	} else {
		s->state = ISO7816_SESSION_WAIT_RST;
		s->probe_seen = false;
	}
}

/* One FSM tick — may post zero or more events; step() returns them one per call. */
static void advance(struct iso7816_session *s)
{
	switch (s->state) {
	case ISO7816_SESSION_WAIT_RST:
		if (rst_edge(s)) {
			if (RST_SKIP_PROBE && !s->probe_seen) {
				s->probe_seen = true;
				s->probe_deadline = k_uptime_get() + PROBE_WINDOW_MS;
				post(s, ISO7816_SESSION_EVT_IGNORE_1V8, 0, false, core_time_now());
			} else {
				s->probe_seen = false;
				post(s, ISO7816_SESSION_EVT_RESET_COLD, 0, false, core_time_now());
				s->state = ISO7816_SESSION_SEND_ATR;
			}
		} else if (s->probe_seen && k_uptime_get() >= s->probe_deadline) {
			s->probe_seen = false; /* lone probe, no follow-up: wait fresh */
		}
		break;

	case ISO7816_SESSION_SEND_ATR:
		send_atr(s);
		break;

	case ISO7816_SESSION_RELAY: {
		if (rst_edge(s)) { /* reader reset us mid-session: re-ATR */
			post(s, ISO7816_SESSION_EVT_RESET_SOFT, 0, false, core_time_now());
			s->probe_seen = false;
			s->state = ISO7816_SESSION_SEND_ATR;
			break;
		}

		flush_tx(s);

		if (s->rx_arm_pending) {
			/* Wait for the ATR (or a re-ATR) to finish clocking out, then arm RX
			 * on a clean line: start_rx resets the ring + NDTR and primes it to
			 * idle, discarding the turnaround glitch so the grid locks on the
			 * reader's real first start bit. */
			if (tx_busy(s))
				break;
			iso7816_io_start_rx(s->io);
			s->rx_arm_pending = false;
		}

		struct iso7816_io_byte b;
		enum iso7816_io_rx r = iso7816_io_receive_byte(s->io, &b);

		if (r == ISO7816_IO_RX_BYTE) {
			post(s, ISO7816_SESSION_EVT_RX_BYTE, b.val, true, b.core_time);
		} else if (r == ISO7816_IO_RX_PARITY) {
			post(s, ISO7816_SESSION_EVT_RX_BYTE, b.val, false, b.core_time);
		} else if (s->clocking && !iso7816_io_clock_alive(s->io)) {
			/* Idle and the reader stopped clocking: card unpowered/removed. */
			s->clocking = false;
			s->probe_seen = false;
			s->state = ISO7816_SESSION_WAIT_RST;
			post(s, ISO7816_SESSION_EVT_STOP_CLOCKING, 0, false, core_time_now());
		}
		break;
	}
	}
}

void iso7816_session_init(struct iso7816_session *s, struct iso7816_io *io)
{
	s->io = io;
	s->state = ISO7816_SESSION_WAIT_RST;

	memcpy(s->atr, default_atr, sizeof(default_atr));
	s->atr_len = sizeof(default_atr);

	atomic_set(&s->rst_edges, 0);
	s->rst_edges_seen = 0;
	s->wake = NULL;
	s->clocking = false;
	s->probe_seen = false;
	s->rx_arm_pending = false;
	s->tx_pend_len = 0;

	k_msgq_init(&s->evt_q, s->evt_q_buf, sizeof(struct iso7816_session_msg),
		    ARRAY_SIZE(s->evt_q_buf) / sizeof(struct iso7816_session_msg));
	k_mutex_init(&s->tx_lock);

	/* RST idles low (the reader drives it high); without a pull the pin floats
	 * whenever no reader is attached, and noise on it fires rst_isr constantly. */
	gpio_pin_configure_dt(&rst_spec, GPIO_INPUT | GPIO_PULL_DOWN);
	gpio_pin_interrupt_configure_dt(&rst_spec, GPIO_INT_EDGE_RISING);
	gpio_init_callback(&s->rst_cb, rst_isr, BIT(rst_spec.pin));
	gpio_add_callback(rst_spec.port, &s->rst_cb);
}

void iso7816_session_set_wake(struct iso7816_session *s, struct k_sem *wake)
{
	s->wake = wake;
	iso7816_io_set_wake(s->io, wake); /* arm the transceiver's RX wake with the same sem */
}

enum iso7816_session_evt iso7816_session_step(struct iso7816_session *s)
{
	advance(s);

	struct iso7816_session_msg msg;

	if (k_msgq_get(&s->evt_q, &msg, K_NO_WAIT) != 0)
		return ISO7816_SESSION_EVT_NONE;

	s->byte = msg.byte;
	s->byte_valid = msg.valid;
	s->etu = msg.etu;
	s->core_time = msg.core_time;
	return msg.type;
}

void iso7816_session_set_atr(struct iso7816_session *s, const uint8_t *atr, size_t atr_len)
{
	size_t n = MIN(atr_len, sizeof(s->atr));

	k_mutex_lock(&s->tx_lock, K_FOREVER);
	memcpy(s->atr, atr, n);
	s->atr_len = n;
	k_mutex_unlock(&s->tx_lock);
}

bool iso7816_session_send(struct iso7816_session *s, const uint8_t *bytes, size_t len)
{
	if (s->state != ISO7816_SESSION_RELAY)
		return false;
	if (len == 0 || len > sizeof(s->tx_pend))
		return false;
	if (s->tx_pend_len != 0 || tx_busy(s)) /* one reply in flight at a time */
		return false;

	k_mutex_lock(&s->tx_lock, K_FOREVER);
	bool taken = (s->tx_pend_len == 0);

	if (taken) {
		memcpy(s->tx_pend, bytes, len);
		s->tx_pend_len = len;
	}
	k_mutex_unlock(&s->tx_lock);

	return taken;
}

void iso7816_session_set_pps(struct iso7816_session *s, uint16_t etu_clocks)
{
	iso7816_io_set_etu_size(s->io, etu_clocks);

	/* Carry the new etu in the event itself: post() has no etu field, and a
	 * shared out-of-band value would be overwritten by a back-to-back set_pps
	 * before step() drains the first MODE_UPDATE. */
	struct iso7816_session_msg msg = {
		.type = ISO7816_SESSION_EVT_MODE_UPDATE,
		.etu = etu_clocks,
		.core_time = core_time_now(),
	};

	k_msgq_put(&s->evt_q, &msg, K_NO_WAIT);
}
