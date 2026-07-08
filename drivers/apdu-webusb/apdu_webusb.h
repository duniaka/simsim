#ifndef APDU_WEBUSB_H
#define APDU_WEBUSB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * WebUSB APDU transport — the app's top edge to the browser.
 *
 * Vendor-class USB device, one bulk OUT + one bulk IN. Same recv/send shape as
 * iso7816_io, but the plumbing underneath is the opposite:
 *   - iso7816_io is a passive slave with no ISR, so it MUST be polled and must not
 *     sleep. Its recv busy-checks a DMA ring.
 *   - USB is fully interrupt-driven: Zephyr's USB stack thread sleeps until the
 *     controller IRQs, then a completion callback runs. So there is nothing to
 *     busy-poll here. recv/send are backed by a queue the IRQ side fills/drains.
 *     recv BLOCKS (sleeps at 0% CPU) until a frame arrives — run it in a
 *     dedicated bridge thread, not the card loop. send is async: it just queues.
 *
 * Moves whole opaque frames, nothing more — does NOT parse protocol frames,
 * that's the layer above (bridge). It DOES own USB packetization: a frame can
 * exceed the 64-byte endpoint (a 255-byte APDU plus headers does), so it
 * reassembles OUT packets into one frame and splits an outgoing frame back into
 * 64-byte packets. Upper layers only ever see whole frames.
 *
 * No caller-owned handle (unlike iso7816_io): the USB peripheral is a hardware
 * singleton wired through Zephyr's static USBD_* DEFINE macros, so a per-instance
 * struct would be fiction, not isolation. Board binding + VID/PID stay in the .c
 * (Kconfig).
 *
 * CPU/threading: run recv in a dedicated bridge thread at LOWER priority than the
 * card (T=0) loop, blocking on the queue — it sleeps at 0% CPU until a host frame
 * and never jitters bit timing. The card loop never recv's; it only send's
 * (async) and reads latched state. Never a spin-poll thread.
 */

/*
 * Largest frame recv will return or send will accept, either direction. Sized for
 * the worst case: a host->device SEND_BYTES carrying a full reply (envelope +
 * ~258 bytes of body + SW) ≈ 265; device->host frames are far smaller (per-byte
 * events). 512 leaves headroom. A frame longer than this is truncated to fit.
 */
#define APDU_WEBUSB_MAX_FRAME 512

/* Bring up USB. Returns 0 on success, negative errno. Call once. */
int apdu_webusb_init(void);

/* Host attached and the interface enabled? Watch its rising edge to know when to
 * greet (emit HELLO) — the poll model has no on-connect callback. */
bool apdu_webusb_connected(void);

/*
 * Wait for the next host frame and return its length (bytes written to `buf`, up
 * to `cap`). BLOCKS until one arrives — sleeps at 0% CPU, no spin. The USB IRQ
 * side reassembles packets and enqueues; this dequeues. Call it from a dedicated
 * bridge thread (lower priority than the card loop), never from the card loop.
 */
size_t apdu_webusb_recv(uint8_t *buf, size_t cap);

/*
 * Queue one frame to go out on bulk IN, async, from any thread. `len` up to
 * APDU_WEBUSB_MAX_FRAME; the transport splits it across 64-byte packets. Returns
 * 0 if queued; negative if dropped — not connected (-ENODEV) or the IN path is
 * still busy (-EBUSY). On a drop the host sees the frame-counter jump and knows
 * it lost one.
 */
int apdu_webusb_send(const uint8_t *frame, size_t len);

#endif /* APDU_WEBUSB_H */
