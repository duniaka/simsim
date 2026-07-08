#ifndef BRIDGE_H
#define BRIDGE_H

#include <stddef.h>
#include <stdint.h>

/* Host <-> device protocol bridge over the WebUSB APDU transport.
 * Frames per specs/protocol.md (device->host) and protocol-client.md (host->device).
 * Only HELLO (connect) and SET_ATR/ATR_SET are wired up so far. */

/* apdu_webusb handler. clen==0: emit the HELLO greeting (called once on connect).
 * Otherwise parse one host command frame in `cmd` and write its device reply
 * frame to `resp` (0..cap). Returns the reply length, 0 for none. */
size_t bridge_handle(const uint8_t *cmd, size_t clen, uint8_t *resp, size_t cap);

/* The ATR last stored by a SET_ATR command (a default until one arrives).
 * The SPI/reader side (sim.c) sends this on the next reset. */
const uint8_t *bridge_atr(size_t *len);

/* The reply last stored by an APDU_REPLY command (len 0 until one arrives).
 * The card side (sim.c) uses it in place of the built-in stub. */
const uint8_t *bridge_reply(size_t *len);

/* Build a device->host APDU_REQUEST (0x07) / APDU_RESPONSE (0x08) event frame
 * into `buf` (0..cap): the command the reader sent / the response the device
 * gave. Returns the frame length; the APDU payload is clamped to what fits. */
size_t bridge_apdu_request(uint8_t *buf, size_t cap, const uint8_t *apdu, size_t len);
size_t bridge_apdu_response(uint8_t *buf, size_t cap, const uint8_t *apdu, size_t len);

#endif
