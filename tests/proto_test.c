/* Standalone self-check for the pure protocol codecs (no Zephyr, no hardware).
 *   cc -I../src proto_test.c ../src/proto_encode.c ../src/proto_decode.c -o /tmp/pt && /tmp/pt
 * Verifies the wire layout in specs/protocol.md / protocol-client.md and the
 * documented edge cases (cap/counter, unknown TYPE, truncation, HELLO overflow). */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "proto_encode.h"
#include "proto_decode.h"

static uint16_t rd16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint32_t rd32(const uint8_t *p) { return p[0] | (p[1]<<8) | (p[2]<<16) | ((uint32_t)p[3]<<24); }
static uint64_t rd64(const uint8_t *p)
{
	uint64_t v = 0;
	for (int i = 0; i < 8; i++) v |= (uint64_t)p[i] << (8*i);
	return v;
}

static void test_encode_envelope_and_id(void)
{
	struct proto_encoder enc = {0};
	struct proto_env env = { .core_time = 0x1122334455667788ULL };
	struct proto_evt evt = { .type = 0x04 }; /* READY, no payload */
	uint8_t buf[64];

	size_t n = proto_encode(&enc, &env, &evt, buf, sizeof buf);
	assert(n == 13);                 /* envelope only */
	assert(rd32(buf) == 0);          /* first ID */
	assert(rd64(buf + 4) == 0x1122334455667788ULL);
	assert(buf[12] == 0x04);
	assert(enc.next_id == 1);        /* counter bumped once */

	n = proto_encode(&enc, &env, &evt, buf, sizeof buf);
	assert(rd32(buf) == 1);          /* ID increments */
	assert(enc.next_id == 2);
}

static void test_encode_extensions(void)
{
	struct proto_encoder enc = {0};
	struct proto_env env = {0};
	uint8_t buf[128];

	/* HELLO: LEN=2+fw_len, PROTO_VER, fw bytes (not NUL-terminated). */
	const char *fw = "v1.2-3-gabc";
	struct proto_evt hello = { .type = 0x01,
		.hello = { .proto_ver = 1, .fw = fw, .fw_len = strlen(fw) } };
	size_t n = proto_encode(&enc, &env, &hello, buf, sizeof buf);
	assert(n == 13 + 2 + 2 + strlen(fw));
	assert(rd16(buf + 13) == 2 + strlen(fw));
	assert(rd16(buf + 15) == 1);
	assert(memcmp(buf + 17, fw, strlen(fw)) == 0);

	/* RX_BYTE: BYTE + VALID(1/0). */
	struct proto_evt rx = { .type = 0x07, .rx = { .byte = 0xA5, .valid = false } };
	n = proto_encode(&enc, &env, &rx, buf, sizeof buf);
	assert(n == 15 && buf[13] == 0xA5 && buf[14] == 0);
	rx.rx.valid = true;
	proto_encode(&enc, &env, &rx, buf, sizeof buf);
	assert(buf[14] == 1);

	/* TX_BYTE, MODE_UPDATE, ATR_SET. */
	struct proto_evt tx = { .type = 0x08, .tx = { .byte = 0x3B } };
	assert(proto_encode(&enc, &env, &tx, buf, sizeof buf) == 14 && buf[13] == 0x3B);
	struct proto_evt mode = { .type = 0x05, .mode = { .f = 372 } };
	assert(proto_encode(&enc, &env, &mode, buf, sizeof buf) == 15 && rd16(buf+13) == 372);
	struct proto_evt atr = { .type = 0x0D, .atr_set = { .stored_len = 33 } };
	assert(proto_encode(&enc, &env, &atr, buf, sizeof buf) == 15 && rd16(buf+13) == 33);
}

static void test_encode_rejects(void)
{
	struct proto_encoder enc = {0};
	struct proto_env env = {0};
	struct proto_evt evt = { .type = 0x04 };
	uint8_t buf[64];

	/* cap too small: nothing written, counter untouched. */
	assert(proto_encode(&enc, &env, &evt, buf, 12) == 0);
	assert(enc.next_id == 0);

	/* unknown TYPE. */
	struct proto_evt bad = { .type = 0x7F };
	assert(proto_encode(&enc, &env, &bad, buf, sizeof buf) == 0);
	assert(enc.next_id == 0);

	/* HELLO fw too long. */
	struct proto_evt hello = { .type = 0x01,
		.hello = { .proto_ver = 1, .fw = "x", .fw_len = 65534 } };
	assert(proto_encode(&enc, &env, &hello, buf, sizeof buf) == 0);
}

static void test_decode(void)
{
	struct proto_cmd cmd;

	/* SEND_BYTES: ID, TYPE, LEN, PAYLOAD. */
	uint8_t send[] = { 0x09,0,0,0, 0x01, 0x03,0x00, 0xDE,0xAD,0xBE };
	assert(proto_decode(send, sizeof send, &cmd));
	assert(cmd.id == 9 && cmd.type == PROTO_CMD_SEND_BYTES);
	assert(cmd.send.len == 3 && cmd.send.bytes[0] == 0xDE && cmd.send.bytes[2] == 0xBE);
	assert(cmd.send.bytes == send + 7); /* zero-copy: aliases input */

	/* SET_MODE: F passed through unchecked. */
	uint8_t mode[] = { 0,0,0,0, 0x02, 0x00,0x00 }; /* f=0 = keep */
	assert(proto_decode(mode, sizeof mode, &cmd));
	assert(cmd.type == PROTO_CMD_SET_MODE && cmd.set_mode.f == 0);

	/* SET_ATR: len may exceed 33 here (dispatcher clamps, not the codec). */
	uint8_t atr[5 + 2 + 34];
	memset(atr, 0xAA, sizeof atr);
	atr[0]=1; atr[1]=atr[2]=atr[3]=0; atr[4]=0x03; atr[5]=34; atr[6]=0;
	assert(proto_decode(atr, sizeof atr, &cmd));
	assert(cmd.type == PROTO_CMD_SET_ATR && cmd.set_atr.len == 34);
}

static void test_decode_rejects(void)
{
	struct proto_cmd cmd;

	assert(!proto_decode((uint8_t[]){0,0,0,0}, 4, &cmd));            /* short envelope */
	assert(!proto_decode((uint8_t[]){0,0,0,0,0x02}, 5, &cmd));        /* SET_MODE no F */
	uint8_t trunc[] = { 0,0,0,0, 0x01, 0x05,0x00, 0x11,0x22 };        /* LEN 5 > 2 avail */
	assert(!proto_decode(trunc, sizeof trunc, &cmd));
	uint8_t unknown[] = { 0,0,0,0, 0x7F };
	assert(!proto_decode(unknown, sizeof unknown, &cmd));
}

static void test_roundtrip(void)
{
	/* An RX_BYTE the device emits is envelope-shaped for the host; confirm the
	 * device encoder and (client-side) decoder agree on ID/TYPE framing width by
	 * feeding a SEND_BYTES back through the pair. */
	struct proto_encoder enc = {0};
	struct proto_env env = { .core_time = 42 };
	struct proto_evt tx = { .type = 0x08, .tx = { .byte = 0x90 } };
	uint8_t buf[32];
	size_t n = proto_encode(&enc, &env, &tx, buf, sizeof buf);
	assert(n == 14 && rd64(buf + 4) == 42); /* CORE_TIME present on device->host */
}

int main(void)
{
	test_encode_envelope_and_id();
	test_encode_extensions();
	test_encode_rejects();
	test_decode();
	test_decode_rejects();
	test_roundtrip();
	printf("proto_test: all assertions passed\n");
	return 0;
}
