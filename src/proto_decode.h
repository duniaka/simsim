#ifndef PROTO_DECODE_H
#define PROTO_DECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Host -> device protocol decoder (parse half).
 *
 * Pure buffer codec: parses one command frame the browser sent — envelope then a
 * TYPE extension, little-endian, per specs/protocol-client.md — into a tagged
 * struct the bridge dispatches. No hardware, no USB: the bridge does
 * "apdu_webusb_recv() -> proto_decode() -> session call" (SEND_BYTES -> send,
 * SET_MODE -> set_pps, SET_ATR -> set_atr). Unit-tests on an in-RAM buffer.
 *
 * The host envelope is ID (uint32) then TYPE (uint8) — no CORE_TIME; only the
 * device stamps a timeline (see specs/protocol.md), so `struct proto_cmd` has no
 * timestamp by design.
 *
 * Zero-copy: payload pointers in the result alias into the caller's input buffer,
 * so they stay valid only as long as that buffer does — copy before it's reused.
 * proto_decode validates framing (declared LEN fits the input) but NOT values:
 * range/limit checks below are the dispatcher's job, not the codec's.
 */

enum proto_cmd_type {
	PROTO_CMD_SEND_BYTES = 0x01, /* raw bytes to clock onto the I/O line */
	PROTO_CMD_SET_MODE   = 0x02, /* change etu (F); device replies MODE_UPDATE */
	PROTO_CMD_SET_ATR    = 0x03, /* store ATR for the next reset; replies ATR_SET */
};

/* One parsed command. `id` is the host's frame counter; the union member for
 * `type` holds its extension. Byte-slice members point into the input buffer. */
struct proto_cmd {
	uint32_t id;
	enum proto_cmd_type type;
	union {
		/* SEND_BYTES: `len` bytes at `bytes` to clock out, card -> reader. */
		struct { const uint8_t *bytes; size_t len; } send;

		/* SET_MODE: samples per etu. f==0 = keep current; otherwise the
		 * dispatcher must reject values outside 16..512 (default 372) — the
		 * codec passes `f` through unchecked. */
		struct { uint16_t f; } set_mode;

		/* SET_ATR: `len` bytes at `atr`, sent on the next reset. Per spec the
		 * host's LEN must include TS and gets truncated to 33; `len` here is the
		 * unvalidated host-declared count and MAY exceed 33 — the dispatcher
		 * clamps before storing (do not memcpy `len` into a 33-byte buffer). */
		struct { const uint8_t *atr; size_t len; } set_atr;
	};
};

/*
 * Parse one command from buf[0..len) into *out. Returns true on a complete, valid
 * frame (envelope + a known TYPE whose declared LEN fits within len); false if
 * short, truncated, or the TYPE is unknown — *out is then untouched. Framing only:
 * field values (F range, ATR length) are not checked, see the union notes above.
 * Reads exactly one frame; the caller frames one command per recv, so leftover
 * bytes are an error upstream, not multiple commands here.
 */
bool proto_decode(const uint8_t *buf, size_t len, struct proto_cmd *out);

#endif /* PROTO_DECODE_H */
