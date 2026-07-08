#ifndef PROTO_ENCODE_H
#define PROTO_ENCODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Device -> host protocol encoder (serialize half).
 *
 * Pure buffer codec: turns one session event + its payload into the wire frame
 * the browser reads — envelope then a TYPE extension, little-endian, exactly as
 * specs/protocol.md lays out. No hardware, no USB, no session state: hand it the
 * fields, it writes bytes. So it unit-tests on a plain in-RAM buffer, and the
 * bridge is just "session event -> proto_encode() -> apdu_webusb_send()".
 *
 * Wire envelope is ID (uint32) then CORE_TIME (uint64) then TYPE (uint8). The ID
 * counter lives here (caller-owned struct proto_encoder): every frame bumps it,
 * so a gap the host sees means frames were dropped on the USB path. Timestamps
 * are supplied by the caller — the codec owns format, not the clocks.
 */

/* Envelope timestamp the caller fills per frame (ID is added by the encoder).
 * Little-endian on the wire; see specs/protocol.md. */
struct proto_env {
	uint64_t core_time;  /* CPU counter in 20 MHz ticks (50 ns); the only timeline (no SPI clock) */
};

/*
 * One event to serialize. `type` is the protocol TYPE byte (0x01..0x0D); the
 * union member for that type carries its extension fields. Payload pointers are
 * read, never kept. No-payload types (RESET_COLD/SOFT, READY, IGNORE_1V8,
 * START/STOP_CLOCKING, OVR_HW, RING_LAP) use no union member.
 */
struct proto_evt {
	uint8_t type;
	union {
		/* 0x01 HELLO. Wire is LEN(uint16)=2+fw_len, then PROTO_VER(uint16),
		 * then fw_len raw bytes of `fw`. `fw` is the firmware version
		 * (`git describe`), NOT NUL-terminated: pass raw bytes and the exact
		 * count, never strlen()+1. fw_len must be <= 65533 (uint16 LEN minus
		 * the 2-byte PROTO_VER); longer is rejected (proto_encode returns 0). */
		struct { uint16_t proto_ver; const char *fw; size_t fw_len; } hello;

		/* 0x05 MODE_UPDATE. `f` = samples per etu now in effect (372 default),
		 * range 16..512. Ack of SET_MODE / PPS; only the etu changed. */
		struct { uint16_t f; } mode;

		/* 0x07 RX_BYTE, reader -> card. `byte` is the framed value; `valid`
		 * is the even-parity result (emitted as uint8 1/0). On valid==false the
		 * byte is NOT dropped or NAKed — `byte` is still the raw framed value
		 * and goes up as-is; retransmit policy lives in the browser. */
		struct { uint8_t byte; bool valid; } rx;

		/* 0x08 TX_BYTE, card -> reader. `byte` clocked onto the line. */
		struct { uint8_t byte; } tx;

		/* 0x0D ATR_SET. `stored_len` is the count actually stored after the
		 * device clamped SET_ATR to 33 bytes (so it may be < the host's LEN);
		 * this ack is how the host learns the truncated length. */
		struct { uint16_t stored_len; } atr_set;
	};
};

/* Running frame counter, caller-owned. Zero it before first use. */
struct proto_encoder {
	uint32_t next_id;
};

/*
 * Encode one frame into buf[0..cap). Writes the envelope (bumping enc->next_id)
 * then the extension for evt->type, and returns the byte count — or 0 if cap is
 * too small (nothing written, counter untouched), evt->type is unknown, or a
 * length field can't fit (HELLO fw_len > 65533). The whole frame is one
 * contiguous write; apdu_webusb_send() handles packetization.
 */
size_t proto_encode(struct proto_encoder *enc, const struct proto_env *env,
		    const struct proto_evt *evt, uint8_t *buf, size_t cap);

#endif /* PROTO_ENCODE_H */
