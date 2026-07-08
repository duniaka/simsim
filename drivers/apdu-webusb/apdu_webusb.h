#ifndef APDU_WEBUSB_H
#define APDU_WEBUSB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/usb/usb_ch9.h>

/*
 * WebUSB APDU transport — the app's top edge to the browser.
 *
 * Vendor-class USB interface, one bulk OUT + one bulk IN. Same recv/send shape as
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
 * Caller-owned handle, like iso7816_io: allocate a `struct apdu_webusb` (static
 * is fine), zero it, pass it to apdu_webusb_init(). Its descriptors, recv queue
 * and connection state live in that memory, not in module globals — every
 * class callback reaches them through Zephyr's per-instance private-data
 * pointer (usbd_class_get_private()), the same mechanism Zephyr's own
 * multi-instance classes use (see subsys/usb/device_next/class/loopback.c).
 *
 * "Caller-owned" does NOT mean unboundedly dynamic, though: Zephyr's USBD stack
 * registers class instances through compile-time-iterable linker sections
 * (USBD_DEFINE_CLASS) — there is no "create a class instance at runtime" call.
 * So this module pre-declares a small pool of CONFIG_APDU_WEBUSB_INSTANCES
 * slots at build time, and apdu_webusb_init() claims one free slot per call
 * (binding your struct as that slot's private data); call it more times than
 * the configured count and it returns -ENOSPC. Bump the Kconfig value to add
 * more interfaces. All bound instances share one physical USB device/UDC and
 * one USB configuration — that part IS a real hardware singleton (one OTG_FS
 * peripheral), not a design choice — but each instance gets its own descriptor
 * set, endpoint pair and recv queue, and Zephyr renumbers bInterfaceNumber and
 * the endpoint addresses automatically once every instance is registered (see
 * apdu_webusb_start()), so instances never collide.
 *
 * Because registration must happen before the device stack initializes,
 * bring-up is two calls: apdu_webusb_init() once per interface, then
 * apdu_webusb_start() exactly once after every instance is init'd. Board
 * binding (which UDC) and VID/PID/strings stay build-time constants in the
 * .c (Kconfig) — they describe the one physical device, not an instance.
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

/* Depth of the host->device recv queue: gives the bridge thread headroom to
 * fall behind by a few frames without the USB IRQ side stalling. */
#define APDU_WEBUSB_RECV_DEPTH 4

/* Device->host IN queue: one bulk-IN transfer is in flight at a time, so frames
 * posted while it's busy wait here instead of being dropped. Depth absorbs a
 * reply/event burst; a sustained overrun still drops (bounded). Device->host
 * frames are small (per-byte events + short acks; a HELLO's git-describe is the
 * largest, well under 64), so these slots are right-sized, not MAX_FRAME. */
#define APDU_WEBUSB_SEND_DEPTH      32
#define APDU_WEBUSB_SEND_FRAME_MAX  64

/* One reassembled host frame, queued by the OUT completion for
 * apdu_webusb_recv() to dequeue on the bridge thread. */
struct apdu_webusb_frame {
	uint16_t len;
	uint8_t data[APDU_WEBUSB_MAX_FRAME];
};

/* One outgoing device->host frame waiting for the IN endpoint (see send_q). */
struct apdu_webusb_send_frame {
	uint16_t len;
	uint8_t data[APDU_WEBUSB_SEND_FRAME_MAX];
};

/*
 * USB descriptor set for one vendor-class bulk interface (one bulk OUT + one
 * bulk IN endpoint). Every apdu_webusb instance owns its own copy: Zephyr's
 * USBD stack overwrites bInterfaceNumber and the endpoint addresses in place
 * once all instances are registered, so a shared/static template would have
 * one instance's numbers stomp another's.
 */
struct apdu_webusb_desc {
	struct usb_if_descriptor if0;
	struct usb_ep_descriptor out_ep;
	struct usb_ep_descriptor in_ep;
	struct usb_desc_header nil_desc;
};

struct usbd_class_data; /* opaque; see zephyr/usb/usbd.h */

/*
 * Caller-owned handle for one vendor-class WebUSB interface. Allocate it
 * (static is fine), zero it, pass to apdu_webusb_init(). All fields are
 * private — read/write only through the API.
 */
struct apdu_webusb {
	struct apdu_webusb_desc desc;
	const struct usb_desc_header *fs_desc[4];
	struct usbd_class_data *cdata; /* set on enable(), used by send()/re-arm */
	struct k_msgq recv_q;
	struct apdu_webusb_frame recv_buf[APDU_WEBUSB_RECV_DEPTH];
	struct k_msgq send_q;  /* device->host frames awaiting the IN endpoint */
	struct apdu_webusb_send_frame send_buf[APDU_WEBUSB_SEND_DEPTH];
	atomic_t enabled;      /* interface enabled (see apdu_webusb_connected) */
	atomic_t tx_in_flight; /* one bulk-IN transfer in flight at a time */
};

/*
 * Claim one of the CONFIG_APDU_WEBUSB_INSTANCES build-time interface slots and
 * bind `aw` to it. Returns 0 on success, -ENOSPC if every slot is already
 * claimed, negative errno on other failure. Call once per interface, before
 * apdu_webusb_start().
 */
int apdu_webusb_init(struct apdu_webusb *aw);

/*
 * Bring up the shared USB device: register every instance's endpoints with the
 * UDC and enable the device. Call exactly once, after every apdu_webusb_init()
 * call has succeeded. Returns 0 on success, negative errno.
 */
int apdu_webusb_start(void);

/* Host attached and this interface enabled? Watch its rising edge to know when
 * to greet (emit HELLO) — the poll model has no on-connect callback. */
bool apdu_webusb_connected(const struct apdu_webusb *aw);

/*
 * Wait for the next host frame on this interface and return its length (bytes
 * written to `buf`, up to `cap`). BLOCKS until one arrives — sleeps at 0% CPU,
 * no spin. The USB IRQ side reassembles packets and enqueues; this dequeues.
 * Call it from a dedicated bridge thread (lower priority than the card loop),
 * never from the card loop.
 */
size_t apdu_webusb_recv(struct apdu_webusb *aw, uint8_t *buf, size_t cap);

/*
 * Queue one frame to go out on this interface's bulk IN, async, from any
 * thread. `len` up to APDU_WEBUSB_SEND_FRAME_MAX (truncated past it); the frame
 * is copied into the send queue and clocked out when the endpoint is free, so a
 * frame posted while a transfer is in flight waits rather than being dropped.
 * Returns 0 if queued; -ENODEV if not connected, -ENOSPC if the send queue is
 * full (a bounded drop). On a drop the host sees the frame-counter jump.
 */
int apdu_webusb_send(struct apdu_webusb *aw, const uint8_t *frame, size_t len);

#endif /* APDU_WEBUSB_H */
