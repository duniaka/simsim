/* Host <-> device protocol bridge (see bridge.h). Sits between the WebUSB
 * transport (drivers/apdu-webusb) and the card/SPI side (sim.c): parses host
 * command frames, builds device event frames, per specs/protocol*.md.
 *
 * Host commands: HELLO + SET_ATR/ATR_SET (other TYPEs get no reply). Device
 * events also include APDU_REQUEST/RESPONSE, emitted from the card side (sim.c). */
#include "bridge.h"

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/byteorder.h>

#ifndef FW_VERSION
#define FW_VERSION "unknown"   /* CMake injects `git describe` */
#endif
#define PROTO_VER 1

#define CMD_APDU_REPLY 0x01    /* host -> device TYPE */
#define CMD_SET_ATR 0x03       /* host -> device TYPE */
#define EVT_HELLO   0x01       /* device -> host TYPE */
#define EVT_APDU_REQUEST  0x07
#define EVT_APDU_RESPONSE 0x08
#define EVT_ATR_SET 0x0C

#define ENV_LEN 21             /* device->host envelope: ID(4) UART_TIME(8) CORE_TIME(8) TYPE(1) */

/* ponytail: single USB-callback writer + one main-thread reader (sim.c); a
 * torn ATR would cost one bad reset. Add a lock if the reader path runs hot. */
static uint8_t atr_buf[64] = { 0x3B, 0x8E, 0x80, 0x1F, 0x02, 0x80, 0x31, 0xE0,
			       0x73, 0xFE, 0x21, 0x1B, 0x66, 0xD0, 0x02, 0x40,
			       0x10, 0x15, 0x00, 0x04 };
static size_t   atr_len = 20;
static uint32_t evt_id;

/* ponytail: latched reply — browser sets it, card uses it for the NEXT command
 * (USB round-trip can't make T=0 timing on the current one). Upgrade to a true
 * wait-for-reply-with-WWT-nulls if you need per-command remote answers. */
static uint8_t reply_buf[261];
static size_t  reply_len;

const uint8_t *bridge_atr(size_t *len)
{
	*len = atr_len;
	return atr_buf;
}

const uint8_t *bridge_reply(size_t *len)
{
	*len = reply_len;
	return reply_buf;
}

/* Write the device->host envelope for `type`; returns bytes written (ENV_LEN). */
static size_t put_envelope(uint8_t *p, uint8_t type)
{
	sys_put_le32(evt_id++, p);
	sys_put_le64(0, p + 4);                          /* UART_TIME: no SPI clock yet */
	sys_put_le64((uint64_t)k_cycle_get_32(), p + 12); /* CORE_TIME (32-bit, widen if wrap matters) */
	p[20] = type;
	return ENV_LEN;
}

/* Envelope + LEN(uint16) + APDU payload, shared by the two APDU_* events. */
static size_t put_apdu_evt(uint8_t *buf, size_t cap, uint8_t type,
			   const uint8_t *apdu, size_t len)
{
	if (cap < ENV_LEN + 2)
		return 0;
	len = MIN(len, cap - (ENV_LEN + 2));     /* clamp payload to the buffer */
	size_t n = put_envelope(buf, type);
	sys_put_le16(len, buf + n);
	memcpy(buf + n + 2, apdu, len);
	return n + 2 + len;
}

size_t bridge_apdu_request(uint8_t *buf, size_t cap, const uint8_t *apdu, size_t len)
{
	return put_apdu_evt(buf, cap, EVT_APDU_REQUEST, apdu, len);
}

size_t bridge_apdu_response(uint8_t *buf, size_t cap, const uint8_t *apdu, size_t len)
{
	return put_apdu_evt(buf, cap, EVT_APDU_RESPONSE, apdu, len);
}

size_t bridge_handle(const uint8_t *cmd, size_t clen, uint8_t *resp, size_t cap)
{
	if (clen == 0) {                                 /* connect -> greet with HELLO */
		size_t fw = strlen(FW_VERSION);
		if (fw > cap - (ENV_LEN + 4))            /* keep the frame inside `resp` */
			fw = cap - (ENV_LEN + 4);
		size_t n = put_envelope(resp, EVT_HELLO);
		sys_put_le16(2 + fw, resp + n);          /* LEN = PROTO_VER(2) + FW */
		sys_put_le16(PROTO_VER, resp + n + 2);
		memcpy(resp + n + 4, FW_VERSION, fw);
		return n + 4 + fw;
	}

	if (clen < 5)                                    /* runt: no envelope */
		return 0;
	uint8_t type = cmd[4];                           /* envelope: ID(4) TYPE(1) */

	if (type == CMD_APDU_REPLY) {
		if (clen < 7)                            /* need LEN field */
			return 0;
		size_t len = sys_get_le16(cmd + 5);
		len = MIN(len, clen - 7);                /* trust boundary: clamp to packet */
		len = MIN(len, sizeof reply_buf);
		memcpy(reply_buf, cmd + 7, len);
		reply_len = len;
		return 0;                                /* no device ack for APDU_REPLY */
	}

	if (type == CMD_SET_ATR) {
		if (clen < 7)                            /* need LEN field */
			return 0;
		size_t len = sys_get_le16(cmd + 5);
		len = MIN(len, clen - 7);                /* trust boundary: clamp to packet */
		len = MIN(len, sizeof atr_buf);
		memcpy(atr_buf, cmd + 7, len);
		atr_len = len;

		size_t n = put_envelope(resp, EVT_ATR_SET);
		sys_put_le16(atr_len, resp + n);         /* LEN = stored ATR byte count */
		return n + 2;
	}

	return 0;                                        /* unhandled TYPE */
}
