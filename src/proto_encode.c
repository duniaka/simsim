/* Device -> host protocol encoder (see proto_encode.h).
 * Pure buffer codec: one event -> one little-endian wire frame, exactly as
 * specs/protocol.md lays out. No hardware, no USB, no session state. */
#include "proto_encode.h"

#include <string.h>

static void put_u16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }

static void put_u32(uint8_t *p, uint32_t v)
{
	p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static void put_u64(uint8_t *p, uint64_t v)
{
	for (int i = 0; i < 8; i++)
		p[i] = (uint8_t)(v >> (8 * i));
}

/* Envelope: ID(u32) + CORE_TIME(u64) + TYPE(u8). */
#define ENV_LEN 13

/* Largest LEN a uint16 HELLO extension can carry minus its 2-byte PROTO_VER. */
#define HELLO_FW_MAX 65533

size_t proto_encode(struct proto_encoder *enc, const struct proto_env *env,
		    const struct proto_evt *evt, uint8_t *buf, size_t cap)
{
	size_t ext; /* extension length for this TYPE */

	switch (evt->type) {
	case 0x01: /* HELLO: LEN(u16) + PROTO_VER(u16) + fw bytes */
		if (evt->hello.fw_len > HELLO_FW_MAX)
			return 0;
		ext = 2 + 2 + evt->hello.fw_len;
		break;
	case 0x05: ext = 2; break; /* MODE_UPDATE: F(u16) */
	case 0x07: ext = 2; break; /* RX_BYTE: BYTE(u8) + VALID(u8) */
	case 0x08: ext = 1; break; /* TX_BYTE: BYTE(u8) */
	case 0x0D: ext = 2; break; /* ATR_SET: LEN(u16) */
	case 0x02: case 0x03: case 0x04: case 0x06:
	case 0x09: case 0x0A: case 0x0B: case 0x0C:
		ext = 0; break; /* no-payload events */
	default:
		return 0; /* unknown TYPE */
	}

	size_t total = ENV_LEN + ext;

	if (total > cap)
		return 0; /* nothing written, counter untouched */

	uint8_t *p = buf;

	put_u32(p, enc->next_id); p += 4;
	put_u64(p, env->core_time); p += 8;
	*p++ = evt->type;

	switch (evt->type) {
	case 0x01:
		put_u16(p, (uint16_t)(2 + evt->hello.fw_len)); p += 2;
		put_u16(p, evt->hello.proto_ver); p += 2;
		memcpy(p, evt->hello.fw, evt->hello.fw_len);
		break;
	case 0x05: put_u16(p, evt->mode.f); break;
	case 0x07: p[0] = evt->rx.byte; p[1] = evt->rx.valid ? 1 : 0; break;
	case 0x08: p[0] = evt->tx.byte; break;
	case 0x0D: put_u16(p, evt->atr_set.stored_len); break;
	default: break; /* no-payload */
	}

	enc->next_id++;
	return total;
}
