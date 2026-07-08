/* Host -> device protocol decoder (see proto_decode.h).
 * Pure buffer codec: one little-endian command frame -> tagged struct, per
 * specs/protocol-client.md. Framing-only: validates that declared LEN fits the
 * input; field values (F range, ATR length) are the dispatcher's job. Zero-copy:
 * payload pointers alias the input buffer. */
#include "proto_decode.h"

static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint32_t get_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Envelope: ID(u32) + TYPE(u8) — no CORE_TIME on the host->device side. */
#define ENV_LEN 5

bool proto_decode(const uint8_t *buf, size_t len, struct proto_cmd *out)
{
	if (len < ENV_LEN)
		return false;

	uint8_t type = buf[ENV_LEN - 1];
	const uint8_t *ext = buf + ENV_LEN;
	size_t avail = len - ENV_LEN;

	switch (type) {
	case PROTO_CMD_SEND_BYTES:
		if (avail < 2 || avail < 2u + get_u16(ext))
			return false;
		out->send.bytes = ext + 2;
		out->send.len = get_u16(ext);
		break;
	case PROTO_CMD_SET_MODE:
		if (avail < 2)
			return false;
		out->set_mode.f = get_u16(ext);
		break;
	case PROTO_CMD_SET_ATR:
		if (avail < 2 || avail < 2u + get_u16(ext))
			return false;
		out->set_atr.atr = ext + 2;
		out->set_atr.len = get_u16(ext);
		break;
	default:
		return false; /* unknown TYPE */
	}

	out->id = get_u32(buf);
	out->type = (enum proto_cmd_type)type;
	return true;
}
