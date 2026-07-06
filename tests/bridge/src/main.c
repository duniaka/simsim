/* Layout checks for the APDU_REQUEST/APDU_RESPONSE event encoders
 * (specs/protocol.md). Run: west twister -T tests -p qemu_cortex_m3 */
#include <string.h>
#include <zephyr/ztest.h>
#include <zephyr/sys/byteorder.h>

#include "bridge.h"

#define ENV 21   /* envelope: ID(4) UART_TIME(8) CORE_TIME(8) TYPE(1) */

ZTEST(bridge, test_apdu_request)
{
	const uint8_t apdu[] = { 0x00, 0xA4, 0x04, 0x00, 0x02 };
	uint8_t buf[64];
	size_t n = bridge_apdu_request(buf, sizeof buf, apdu, sizeof apdu);

	zassert_equal(n, ENV + 2 + sizeof apdu, "frame length");
	zassert_equal(buf[20], 0x07, "TYPE = APDU_REQUEST");
	zassert_equal(sys_get_le16(buf + ENV), sizeof apdu, "LEN");
	zassert_mem_equal(buf + ENV + 2, apdu, sizeof apdu, "payload");
}

ZTEST(bridge, test_apdu_response)
{
	const uint8_t apdu[] = { 0x6D, 0x00 };
	uint8_t buf[64];
	size_t n = bridge_apdu_response(buf, sizeof buf, apdu, sizeof apdu);

	zassert_equal(n, ENV + 2 + sizeof apdu, "frame length");
	zassert_equal(buf[20], 0x08, "TYPE = APDU_RESPONSE");
	zassert_equal(sys_get_le16(buf + ENV), sizeof apdu, "LEN");
	zassert_mem_equal(buf + ENV + 2, apdu, sizeof apdu, "payload");
}

/* payload must clamp to the buffer, never overrun it */
ZTEST(bridge, test_payload_clamped_to_cap)
{
	uint8_t apdu[100];
	memset(apdu, 0xAB, sizeof apdu);
	uint8_t buf[32];
	size_t n = bridge_apdu_request(buf, sizeof buf, apdu, sizeof apdu);

	zassert_equal(n, sizeof buf, "fills exactly to cap");
	zassert_equal(sys_get_le16(buf + ENV), sizeof buf - (ENV + 2), "LEN clamped");
}

ZTEST_SUITE(bridge, NULL, NULL, NULL, NULL, NULL);
