/*
 * Entry point (—): the composition root's launcher.
 *
 * Brings up the stack bottom-up, then gets out of the way. The wire side is a
 * three-layer stack of caller-owned structs:
 *
 *   iso7816_io       SPI1 slave + DMA byte transceiver          (drivers/iso7816-io)
 *   iso7816_session  card-session FSM on top of that io         (drivers/iso7816-io)
 *   bridge           couples the session to the browser (WebUSB) and spawns the
 *                    two pump threads that run the whole thing   (src/bridge.h)
 *
 * main just allocates the io/session handles, inits them in order, and hands the
 * session to bridge_init(). The bridge owns both pump threads (uplink on the card
 * thread, downlink on the bridge thread) — once it returns there is nothing left
 * for main to tick, so the main thread simply exits and the pumps run on.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <iso7816_io.h>
#include <iso7816_session.h>

#include "bridge.h"
#include "card_presence.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/* Power-on line timing (ISO 7816-3 defaults; the reader renegotiates via PPS,
 * after which the bridge feeds a new etu down through set_pps). */
#define ETU_CLOCKS_DEFAULT 372 /* Fi/Di = 372/1, reader clocks per bit */
#define TX_GUARD_ETU       10  /* idle etus before we start driving a reply */

/* Caller-owned handles for the wire stack. Static (not on main's stack): the
 * bridge's pump threads keep using them after main returns. Zeroed by BSS, then
 * initialized by their _init() calls below. */
static struct iso7816_io io;
static struct iso7816_session session;

int main(void)
{
	const struct iso7816_io_config io_cfg = {
		.etu_clocks = ETU_CLOCKS_DEFAULT,
		.tx_guard_etu = TX_GUARD_ETU,
	};

	/* Bottom-up: SPI/DMA transceiver, then the session bound to it (grabs the
	 * RST line and latches the power-on ATR, parks in WAIT_RST). */
	iso7816_io_init(&io, &io_cfg);
	iso7816_session_init(&session, &io);
	card_presence_init();

	/* Bring up WebUSB and spawn the uplink/downlink pumps. After this returns
	 * the bridge runs on its own — main has nothing left to tick. */
	int ret = bridge_init(&session);
	if (ret) {
		LOG_ERR("bridge_init failed (%d); card session is not relaying", ret);
		return ret;
	}

	LOG_INF("simsim up: ISO 7816 T=0 card emulator relaying to WebUSB");
	return 0;
}
