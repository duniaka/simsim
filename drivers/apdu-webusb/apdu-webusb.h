/* WebUSB APDU transport. Enumerates a vendor-class device with a bulk IN/OUT
 * pair; each OUT packet is one command APDU, dispatched to the handler and its
 * response returned on IN. A browser reaches it through navigator.usb (WebUSB). */
#ifndef APDU_WEBUSB_H
#define APDU_WEBUSB_H

#include <stddef.h>
#include <stdint.h>

/* Produce a response for one host packet; returns the response length (bytes
 * written to resp, 0..resp_cap). Called once with clen==0 on connect to fetch
 * an optional greeting to push on IN (return 0 for none). App supplies it at init. */
typedef size_t (*apdu_webusb_handler_t)(const uint8_t *cmd, size_t clen,
					uint8_t *resp, size_t resp_cap);

/* Bring up USB and serve APDUs, dispatching each command to handler.
 * Returns 0 on success, negative errno. */
int apdu_webusb_init(apdu_webusb_handler_t handler);

/* Push one device->host event frame on bulk IN, async from any thread (the
 * card side uses it for APDU_REQUEST/RESPONSE). Returns 0 if sent; negative if
 * dropped (not connected, or a previous event still in flight) — the host sees
 * the frame-counter jump and knows events were lost. */
int apdu_webusb_emit(const uint8_t *data, size_t len);

#endif /* APDU_WEBUSB_H */
