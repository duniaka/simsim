/* Host <-> device bridge (see bridge.h for the architecture this implements).
 * Composition root only: owns the two pump threads, the outbound frame-ID
 * counter, and the value-level checks the codecs deliberately skip. */
#include "bridge.h"

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <apdu_webusb.h>
#include <iso7816_session.h>

#include "proto_decode.h"
#include "proto_encode.h"

LOG_MODULE_REGISTER(bridge, LOG_LEVEL_INF);

#ifndef FW_VERSION
#define FW_VERSION "unknown" /* CMake injects `git describe`; see CMakeLists.txt */
#endif
#define PROTO_VER 1

/* specs/protocol.md TYPE bytes for the frames this file builds directly
 * (HELLO, ATR_SET) or maps a session event onto. */
enum {
	EVT_HELLO          = 0x01,
	EVT_RESET_COLD     = 0x02,
	EVT_RESET_SOFT     = 0x03,
	EVT_READY          = 0x04,
	EVT_MODE_UPDATE    = 0x05,
	EVT_IGNORE_1V8     = 0x06,
	EVT_RX_BYTE        = 0x07,
	EVT_TX_BYTE        = 0x08,
	EVT_START_CLOCKING = 0x09,
	EVT_STOP_CLOCKING  = 0x0A,
	EVT_OVR_HW         = 0x0B,
	EVT_RING_LAP       = 0x0C,
	EVT_ATR_SET        = 0x0D,
};

#define ETU_MIN 16  /* protocol-client.md SET_MODE range */
#define ETU_MAX 512
#define ATR_MAX 33  /* ISO 7816-3 caps the ATR at 33 bytes */

#define UPLINK_STACK_SIZE   2048
#define DOWNLINK_STACK_SIZE 2048
/* Downlink sits ABOVE uplink on purpose. Uplink now sleeps on uplink_wake between
 * events, but while it's draining the ring it runs without yielding, so keeping
 * downlink higher lets a rare host frame preempt it for bounded, non-blocking
 * staging work; downlink then blocks again in apdu_webusb_recv() at 0% CPU, so
 * uplink still owns the wire the rest of the time.
 * (The device_next USB threads are cooperative, so uplink can't starve them.) */
#define DOWNLINK_PRIO K_PRIO_PREEMPT(1)
#define UPLINK_PRIO   K_PRIO_PREEMPT(2)

K_THREAD_STACK_DEFINE(uplink_stack, UPLINK_STACK_SIZE);
K_THREAD_STACK_DEFINE(downlink_stack, DOWNLINK_STACK_SIZE);
static struct k_thread uplink_thread_data;
static struct k_thread downlink_thread_data;

/* Uplink's wake: the RX DMA half/full-transfer IRQ and the RST ISR give it (via
 * iso7816_session_set_wake), and downlink gives it after staging a reply — so the
 * pump sleeps here instead of busy-polling the wire. Binary (max 1): a burst of
 * gives coalesces into one pending wake, which the drain loop empties. */
static K_SEM_DEFINE(uplink_wake, 0, 1);

/* Lazy liveness tick. The live path is event-driven, but when the reader stops
 * clocking no wake ever comes — so bound how long uplink can sleep before it runs
 * its clock-alive / RST / TX-flush checks anyway. Not latency-critical (a dead
 * clock means the card is idle/removed), so tens of ms is plenty. */
#define UPLINK_IDLE_TICK K_MSEC(20)

/* Frame-ID counter + its lock: both pumps encode (uplink for wire events and
 * HELLO, downlink for the ATR_SET ack), so next_id is shared state. The lock
 * is held only across one proto_encode() call — bounded, like the session's
 * own tx_lock — so it can't turn the uplink loop into a real block. */
static struct proto_encoder encoder;
static struct k_mutex encoder_lock;

/* The one WebUSB interface this app wires up (drivers/apdu-webusb: caller
 * owns the struct, driver has no state of its own). */
static struct apdu_webusb apdu_usb;

/* Last etu the downlink thread applied — its own bookkeeping for the SET_MODE
 * "F=0 keeps current" case. Downlink-thread-only now: the MODE_UPDATE ack's F
 * rides inside the session event (s->etu), not this global, so there is no
 * cross-thread read to race. */
static uint16_t current_etu = 372;

static uint64_t core_time_now(void)
{
	/* Normalize the CPU cycle counter to 20 MHz ticks (50 ns/tick), the one
	 * timeline the protocol uses (specs/protocol.md). k_cyc_to_ns_floor64
	 * already knows the real core clock, so this holds regardless of board
	 * clock config. Only for bridge-level frames (HELLO, ATR_SET) — wire
	 * events use the stamp the session captured at post time instead. */
	return k_cyc_to_ns_floor64(k_cycle_get_64()) / 50;
}

static void encode_and_send(const struct proto_evt *evt, uint64_t core_time)
{
	struct proto_env env = { .core_time = core_time };
	uint8_t buf[APDU_WEBUSB_MAX_FRAME];
	size_t n;

	k_mutex_lock(&encoder_lock, K_FOREVER);
	n = proto_encode(&encoder, &env, evt, buf, sizeof(buf));
	k_mutex_unlock(&encoder_lock);

	if (n) {
		apdu_webusb_send(&apdu_usb, buf, n);
	}
}

static void send_hello(void)
{
	struct proto_evt evt = {
		.type = EVT_HELLO,
		.hello = {
			.proto_ver = PROTO_VER,
			.fw = FW_VERSION,
			.fw_len = strlen(FW_VERSION),
		},
	};

	encode_and_send(&evt, core_time_now());
}

static void send_atr_set(uint16_t stored_len)
{
	struct proto_evt evt = {
		.type = EVT_ATR_SET,
		.atr_set = { .stored_len = stored_len },
	};

	encode_and_send(&evt, core_time_now());
}

/* Map one session event onto its wire TYPE + payload. Returns false for
 * EVT_NONE (queue empty, nothing to send). */
static bool session_evt_to_proto(const struct iso7816_session *s,
				  enum iso7816_session_evt evt, struct proto_evt *out)
{
	switch (evt) {
	case ISO7816_SESSION_EVT_RESET_COLD:
		out->type = EVT_RESET_COLD;
		return true;
	case ISO7816_SESSION_EVT_RESET_SOFT:
		out->type = EVT_RESET_SOFT;
		return true;
	case ISO7816_SESSION_EVT_READY:
		out->type = EVT_READY;
		return true;
	case ISO7816_SESSION_EVT_MODE_UPDATE:
		out->type = EVT_MODE_UPDATE;
		out->mode.f = s->etu; /* the etu this specific event carried */
		return true;
	case ISO7816_SESSION_EVT_IGNORE_1V8:
		out->type = EVT_IGNORE_1V8;
		return true;
	case ISO7816_SESSION_EVT_RX_BYTE:
		out->type = EVT_RX_BYTE;
		out->rx.byte = s->byte;
		out->rx.valid = s->byte_valid;
		return true;
	case ISO7816_SESSION_EVT_TX_BYTE:
		out->type = EVT_TX_BYTE;
		out->tx.byte = s->byte;
		return true;
	case ISO7816_SESSION_EVT_START_CLOCKING:
		out->type = EVT_START_CLOCKING;
		return true;
	case ISO7816_SESSION_EVT_STOP_CLOCKING:
		out->type = EVT_STOP_CLOCKING;
		return true;
	case ISO7816_SESSION_EVT_OVR_HW:
		out->type = EVT_OVR_HW;
		return true;
	case ISO7816_SESSION_EVT_RING_LAP:
		out->type = EVT_RING_LAP;
		return true;
	case ISO7816_SESSION_EVT_NONE:
	default:
		return false;
	}
}

/* Card thread: sleeps on uplink_wake between events instead of busy-polling.
 * iso7816_session_step() is the only call into the transceiver, so this is the one
 * thread allowed near the wire. */
static void uplink_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	struct iso7816_session *s = p1;
	bool was_connected = false;

	while (1) {
		/* Wait for fresh samples (RX DMA), a reset edge, or a staged reply to
		 * wake us — or the idle tick, so the dead-clock/USB checks still run. */
		k_sem_take(&uplink_wake, UPLINK_IDLE_TICK);

		bool connected = apdu_webusb_connected(&apdu_usb);

		if (connected && !was_connected) {
			send_hello();
		}
		was_connected = connected;

		/* Drain everything the ring holds right now: step() decodes one byte /
		 * returns one event per call, so loop until it's empty (EVT_NONE), then
		 * go back to sleep. One wake can cover several buffered characters. */
		enum iso7816_session_evt evt;

		do {
			evt = iso7816_session_step(s);

			struct proto_evt pevt;

			if (session_evt_to_proto(s, evt, &pevt)) {
				encode_and_send(&pevt, s->core_time);
			}
		} while (evt != ISO7816_SESSION_EVT_NONE);
	}
}

/* Bridge thread: blocks at 0% CPU in apdu_webusb_recv() until the browser
 * sends something. Owns the value-level checks proto_decode skips on purpose. */
static void downlink_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	struct iso7816_session *s = p1;

	while (1) {
		uint8_t buf[APDU_WEBUSB_MAX_FRAME];
		size_t len = apdu_webusb_recv(&apdu_usb, buf, sizeof(buf));

		struct proto_cmd cmd;
		if (!proto_decode(buf, len, &cmd)) {
			continue; /* short/truncated/unknown TYPE; nothing to ack */
		}

		switch (cmd.type) {
		case PROTO_CMD_SEND_BYTES:
			iso7816_session_send(s, cmd.send.bytes, cmd.send.len);
			k_sem_give(&uplink_wake); /* reply staged — wake uplink to clock it out */
			break;

		case PROTO_CMD_SET_MODE:
			/* F=0 (or out of range) keeps the current etu; a valid F adopts
			 * it. Either way we ack with the effective etu (protocol-client.md:
			 * "Device replies MODE_UPDATE"). Re-applying an unchanged etu is a
			 * harmless no-op in iso7816_io. */
			if (cmd.set_mode.f >= ETU_MIN && cmd.set_mode.f <= ETU_MAX) {
				current_etu = cmd.set_mode.f;
			}
			iso7816_session_set_pps(s, current_etu);
			k_sem_give(&uplink_wake); /* MODE_UPDATE queued — wake uplink to deliver it */
			break;

		case PROTO_CMD_SET_ATR: {
			uint16_t stored = MIN(cmd.set_atr.len, ATR_MAX);

			iso7816_session_set_atr(s, cmd.set_atr.atr, stored);
			send_atr_set(stored);
			break;
		}
		}
	}
}

int bridge_init(struct iso7816_session *s)
{
	int ret = apdu_webusb_init(&apdu_usb);

	if (ret) {
		LOG_ERR("apdu_webusb_init failed (%d)", ret);
		return ret;
	}

	ret = apdu_webusb_start();
	if (ret) {
		LOG_ERR("apdu_webusb_start failed (%d)", ret);
		return ret;
	}

	k_mutex_init(&encoder_lock);

	/* Arm the one wake sem for both the RST ISR and the RX DMA IRQ (this forwards
	 * to iso7816_io_set_wake), so uplink can sleep on it. Must precede the threads:
	 * uplink blocks on it the moment it starts. */
	iso7816_session_set_wake(s, &uplink_wake);

	/* Downlink first, on purpose: it's higher priority than this (main) thread,
	 * so creating it with K_NO_WAIT preempts main immediately — but its body
	 * blocks straight away in apdu_webusb_recv() (K_FOREVER), handing the CPU
	 * back here to create uplink next. Uplink now blocks on uplink_wake (empty at
	 * start), so the old starvation risk is gone; we keep this order anyway so
	 * downlink is ready before uplink can run. */
	k_thread_create(&downlink_thread_data, downlink_stack, DOWNLINK_STACK_SIZE,
			 downlink_thread, s, NULL, NULL, DOWNLINK_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&downlink_thread_data, "bridge_downlink");

	k_thread_create(&uplink_thread_data, uplink_stack, UPLINK_STACK_SIZE,
			 uplink_thread, s, NULL, NULL, UPLINK_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&uplink_thread_data, "bridge_uplink");

	return 0;
}
