/* WebUSB APDU transport (layer contract: apdu_webusb.h). A vendor-class
 * interface with one bulk OUT + one bulk IN endpoint, folded from Zephyr's
 * samples/subsys/usb/webusb into a single file.
 *
 * ponytail: full-speed only (STM32F411 OTG_FS has no HS), so no HS descriptor
 * set. ponytail: no MS OS 2.0 descriptor — WebUSB works as-is on macOS/Linux
 * Chrome; add msosv2 (see the upstream sample) if you need driverless Windows.
 * ponytail: no WebUSB BOS / landing-page URL — that autodiscovery banner is
 * flaky; connect from the page with navigator.usb.requestDevice() by VID/PID.
 *
 * Framing relies on ordinary USB bulk semantics rather than hand-splitting
 * packets: the UDC/HAL layer already turns one net_buf > 64 bytes into
 * several bus packets (OUT) or accepts them into one buffer (IN), completing
 * only when the whole transfer is done. So arming OUT with an
 * APDU_WEBUSB_MAX_FRAME-sized buffer and letting the transfer end on a short
 * packet (or the transfer filling) IS the reassembly; the only thing we add
 * by hand is a ZLP when an outgoing frame's length lands exactly on a 64-byte
 * boundary, since otherwise the host's read would keep waiting for more.
 *
 * Multi-instance: every apdu_webusb_init() call claims one of the
 * CONFIG_APDU_WEBUSB_INSTANCES class slots defined below and binds the
 * caller's struct apdu_webusb as that slot's private data
 * (usbd_class_get_private()) — every callback below reads/writes the
 * caller's struct, never a module-level global, so instances never share
 * state. The slots themselves must exist at compile time (Zephyr plants each
 * USBD_DEFINE_CLASS instance in a linker-iterable section), which is why the
 * count is a Kconfig, not a runtime parameter.
 */
#include "apdu_webusb.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(apdu_webusb, LOG_LEVEL_INF);

/* ---- device, strings, configuration ------------------------------------
 *
 * Shared by every interface instance apdu_webusb_init() binds: there is one
 * physical OTG_FS peripheral, so exactly one USBD device context, one set of
 * string descriptors and one configuration exist, no matter how many vendor
 * interfaces ride on top of it.
 *
 * VID/PID/strings/power are all Kconfig (drivers/apdu-webusb/Kconfig) — no
 * app-specific value belongs hardcoded in this driver.
 */
USBD_DEVICE_DEFINE(webusb_ctx, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
		   CONFIG_APDU_WEBUSB_VID, CONFIG_APDU_WEBUSB_PID);

USBD_DESC_LANG_DEFINE(webusb_lang);
USBD_DESC_MANUFACTURER_DEFINE(webusb_mfr, CONFIG_APDU_WEBUSB_MANUFACTURER);
USBD_DESC_PRODUCT_DEFINE(webusb_product, CONFIG_APDU_WEBUSB_PRODUCT);
USBD_DESC_CONFIG_DEFINE(webusb_cfg_desc, CONFIG_APDU_WEBUSB_CONFIG_STRING);

USBD_CONFIGURATION_DEFINE(webusb_fs_config, USB_SCD_SELF_POWERED,
			  CONFIG_APDU_WEBUSB_MAX_POWER, &webusb_cfg_desc);

/* ---- bulk APDU vendor function (per-instance state lives in the caller's
 * struct apdu_webusb; see apdu_webusb.h) --------------------------------- */

static void apdu_reset_state(struct apdu_webusb *aw)
{
	aw->cdata = NULL;
	atomic_clear_bit(&aw->enabled, 0);
	atomic_clear_bit(&aw->tx_in_flight, 0);
	k_msgq_purge(&aw->send_q); /* drop stale IN frames so they don't leak into the next session */
}

/* Re-arm the OUT endpoint for the next host frame. */
static void apdu_arm_out(struct usbd_class_data *const c_data)
{
	struct apdu_webusb *aw = usbd_class_get_private(c_data);
	struct net_buf *buf = usbd_ep_buf_alloc(c_data, aw->desc.out_ep.bEndpointAddress,
						APDU_WEBUSB_MAX_FRAME);

	if (!buf || usbd_ep_enqueue(c_data, buf)) {
		LOG_ERR("failed to arm OUT endpoint");
		if (buf) {
			usbd_ep_buf_free(usbd_class_get_ctx(c_data), buf);
		}
	}
}

/* Launch the next queued IN frame if the endpoint is idle. Callable from any
 * producer (apdu_webusb_send) or from the IN-completion callback; the
 * tx_in_flight bit guarantees exactly one transfer is ever set up at a time. */
static void apdu_tx_kick(struct apdu_webusb *aw)
{
	struct usbd_class_data *cdata = aw->cdata;

	if (!atomic_get(&aw->enabled) || !cdata) {
		return;
	}

	if (atomic_test_and_set_bit(&aw->tx_in_flight, 0)) {
		return; /* another context already owns the in-flight slot */
	}

	for (;;) {
		struct apdu_webusb_send_frame frame;

		while (k_msgq_get(&aw->send_q, &frame, K_NO_WAIT) == 0) {
			struct net_buf *buf = usbd_ep_buf_alloc(
				cdata, aw->desc.in_ep.bEndpointAddress, frame.len);

			if (buf) {
				net_buf_add_mem(buf, frame.data, frame.len);
				if (frame.len % 64U == 0U) {
					udc_ep_buf_set_zlp(buf);
				}
				if (usbd_ep_enqueue(cdata, buf) == 0) {
					return; /* launched; its completion kicks the next */
				}
				usbd_ep_buf_free(usbd_class_get_ctx(cdata), buf);
			}
			/* alloc/enqueue failed: drop this frame, try the next */
		}

		/* Queue drained: release the slot, then recover the lost-wakeup race
		 * where a producer enqueued between the last get and this clear. If we
		 * can't re-acquire, whoever holds it now will drain what's left. */
		atomic_clear_bit(&aw->tx_in_flight, 0);
		if (k_msgq_num_used_get(&aw->send_q) == 0 ||
		    atomic_test_and_set_bit(&aw->tx_in_flight, 0)) {
			return;
		}
	}
}

static int apdu_request(struct usbd_class_data *const c_data, struct net_buf *const buf, int err)
{
	struct apdu_webusb *aw = usbd_class_get_private(c_data);
	struct usbd_context *ctx = usbd_class_get_ctx(c_data);
	struct udc_buf_info *bi = udc_get_buf_info(buf);

	if (bi->ep == aw->desc.in_ep.bEndpointAddress) {
		/* our queued send just finished (or failed) -> launch the next one */
		usbd_ep_buf_free(ctx, buf);
		atomic_clear_bit(&aw->tx_in_flight, 0);
		apdu_tx_kick(aw);
		return 0;
	}

	/* OUT completion: reassembled host frame, unless the transfer errored
	 * or the interface was torn down mid-flight. */
	if (!err && atomic_get(&aw->enabled)) {
		struct apdu_webusb_frame frame = {
			.len = MIN(buf->len, APDU_WEBUSB_MAX_FRAME),
		};

		memcpy(frame.data, buf->data, frame.len);
		if (k_msgq_put(&aw->recv_q, &frame, K_NO_WAIT)) {
			LOG_WRN("recv queue full, dropping a host frame");
		}
	}
	usbd_ep_buf_free(ctx, buf);

	if (atomic_get(&aw->enabled)) {
		apdu_arm_out(c_data);
	}

	return 0;
}

static void apdu_enable(struct usbd_class_data *const c_data)
{
	struct apdu_webusb *aw = usbd_class_get_private(c_data);

	if (atomic_test_and_set_bit(&aw->enabled, 0)) {
		return;
	}

	aw->cdata = c_data;
	apdu_arm_out(c_data);
}

static void apdu_disable(struct usbd_class_data *const c_data)
{
	apdu_reset_state(usbd_class_get_private(c_data));
}

static void *apdu_get_desc(struct usbd_class_data *const c_data,
			   const enum usbd_speed speed)
{
	struct apdu_webusb *aw = usbd_class_get_private(c_data);

	ARG_UNUSED(speed);
	return aw->fs_desc;
}

static int apdu_class_init(struct usbd_class_data *c_data)
{
	ARG_UNUSED(c_data);
	return 0;
}

static struct usbd_class_api apdu_api = {
	.request = apdu_request,
	.get_desc = apdu_get_desc,
	.enable = apdu_enable,
	.disable = apdu_disable,
	.init = apdu_class_init,
};

/* ---- compile-time pool of instance slots --------------------------------
 *
 * USBD_DEFINE_CLASS plants each name in a linker-iterable section, so the
 * pool size is fixed at build time by CONFIG_APDU_WEBUSB_INSTANCES. Each
 * slot starts with .priv = NULL and apdu_webusb_init() binds it to a caller's
 * struct apdu_webusb (see apdu_get_desc() above, which reads that struct's
 * own desc/fs_desc — no slot-local descriptor storage is needed here).
 *
 * USBD_DEFINE_CLASS pastes `class_name##_fs` internally, so its argument must
 * already be a bare identifier token by the time it gets there — an argument
 * used next to ## is never macro-expanded first. So the numeric paste has to
 * happen here, in this macro's own body (matching loopback.c), not through a
 * callable helper macro.
 */
#define APDU_DEFINE_SLOT(i, _) USBD_DEFINE_CLASS(apdu_webusb_slot_##i, &apdu_api, NULL, NULL)

LISTIFY(CONFIG_APDU_WEBUSB_INSTANCES, APDU_DEFINE_SLOT, (;));

#define APDU_SLOT_PTR(i, _) &apdu_webusb_slot_##i

static struct usbd_class_data *const apdu_slots[] = {
	LISTIFY(CONFIG_APDU_WEBUSB_INSTANCES, APDU_SLOT_PTR, (,))
};

/* How many of apdu_slots[] are bound to a caller's struct apdu_webusb so far;
 * also drives the device-wide message callback below, which must reset every
 * bound instance, not just one. */
static size_t apdu_slots_used;

static void apdu_usbd_msg_cb(struct usbd_context *const ctx,
			    const struct usbd_msg *const msg)
{
	ARG_UNUSED(ctx);

	/* Suspend/VBUS-removed do not always route through the class disable()
	 * callback above, so clear connection state here too, for every
	 * instance currently bound. */
	if (msg->type == USBD_MSG_SUSPEND || msg->type == USBD_MSG_VBUS_REMOVED) {
		for (size_t i = 0; i < apdu_slots_used; i++) {
			apdu_reset_state(usbd_class_get_private(apdu_slots[i]));
		}
	}
}

/* Fill in aw->desc from the fixed vendor-bulk template and point aw->fs_desc
 * at aw's own copy. bInterfaceNumber and both endpoint addresses below are
 * placeholders: Zephyr's USBD stack overwrites them in place once every
 * instance is registered (usbd_init(), by way of apdu_webusb_start()), so
 * every instance can start from the same template without colliding. */
static void apdu_desc_init(struct apdu_webusb *aw)
{
	aw->desc = (struct apdu_webusb_desc){
		.if0 = {
			.bLength = sizeof(struct usb_if_descriptor),
			.bDescriptorType = USB_DESC_INTERFACE,
			.bInterfaceNumber = 0,
			.bAlternateSetting = 0,
			.bNumEndpoints = 2,
			.bInterfaceClass = USB_BCC_VENDOR,
			.iInterface = 0,
		},
		.out_ep = {
			.bLength = sizeof(struct usb_ep_descriptor),
			.bDescriptorType = USB_DESC_ENDPOINT,
			.bEndpointAddress = 0x01,
			.bmAttributes = USB_EP_TYPE_BULK,
			.wMaxPacketSize = sys_cpu_to_le16(64U),
		},
		.in_ep = {
			.bLength = sizeof(struct usb_ep_descriptor),
			.bDescriptorType = USB_DESC_ENDPOINT,
			.bEndpointAddress = 0x81,
			.bmAttributes = USB_EP_TYPE_BULK,
			.wMaxPacketSize = sys_cpu_to_le16(64U),
		},
		.nil_desc = { .bLength = 0, .bDescriptorType = 0 },
	};

	aw->fs_desc[0] = (const struct usb_desc_header *)&aw->desc.if0;
	aw->fs_desc[1] = (const struct usb_desc_header *)&aw->desc.in_ep;
	aw->fs_desc[2] = (const struct usb_desc_header *)&aw->desc.out_ep;
	aw->fs_desc[3] = (const struct usb_desc_header *)&aw->desc.nil_desc;
}

/* ---- public API -------------------------------------------------------- */

bool apdu_webusb_connected(const struct apdu_webusb *aw)
{
	return atomic_get(&aw->enabled) != 0;
}

size_t apdu_webusb_recv(struct apdu_webusb *aw, uint8_t *buf, size_t cap)
{
	struct apdu_webusb_frame frame;
	size_t n;

	k_msgq_get(&aw->recv_q, &frame, K_FOREVER);

	n = MIN(frame.len, cap);
	memcpy(buf, frame.data, n);
	return n;
}

int apdu_webusb_send(struct apdu_webusb *aw, const uint8_t *frame, size_t len)
{
	struct apdu_webusb_send_frame f;

	if (!atomic_get(&aw->enabled) || !aw->cdata) {
		return -ENODEV;
	}

	/* Copy into the queue and let apdu_tx_kick clock it out when the endpoint is
	 * free, so a frame posted mid-transfer waits instead of being dropped. The
	 * ZLP flag and actual usbd_ep_* work live in apdu_tx_kick (the single point
	 * that touches the IN endpoint, from whichever context drains next). */
	f.len = MIN(len, APDU_WEBUSB_SEND_FRAME_MAX);
	memcpy(f.data, frame, f.len);

	if (k_msgq_put(&aw->send_q, &f, K_NO_WAIT) != 0) {
		return -ENOSPC; /* send queue full: bounded drop (host sees the ID gap) */
	}

	apdu_tx_kick(aw);
	return 0;
}

/* ---- bring-up -------------------------------------------------------- */

int apdu_webusb_init(struct apdu_webusb *aw)
{
	size_t idx = apdu_slots_used;
	int err;

	if (idx >= ARRAY_SIZE(apdu_slots)) {
		LOG_ERR("no free apdu_webusb slot (CONFIG_APDU_WEBUSB_INSTANCES=%d)",
			CONFIG_APDU_WEBUSB_INSTANCES);
		return -ENOSPC;
	}

	memset(aw, 0, sizeof(*aw));
	apdu_desc_init(aw);
	k_msgq_init(&aw->recv_q, (char *)aw->recv_buf, sizeof(struct apdu_webusb_frame),
		   APDU_WEBUSB_RECV_DEPTH);
	k_msgq_init(&aw->send_q, (char *)aw->send_buf, sizeof(struct apdu_webusb_send_frame),
		   APDU_WEBUSB_SEND_DEPTH);

	if (idx == 0) {
		/* One-time device-level bring-up: string descriptors and the
		 * configuration exist once no matter how many instances follow. */
		err = usbd_add_descriptor(&webusb_ctx, &webusb_lang);
		err = err ?: usbd_add_descriptor(&webusb_ctx, &webusb_mfr);
		err = err ?: usbd_add_descriptor(&webusb_ctx, &webusb_product);
		if (err) {
			LOG_ERR("string descriptors failed (%d)", err);
			return err;
		}

		err = usbd_add_configuration(&webusb_ctx, USBD_SPEED_FS, &webusb_fs_config);
		if (err) {
			LOG_ERR("add configuration failed (%d)", err);
			return err;
		}

		err = usbd_msg_register_cb(&webusb_ctx, apdu_usbd_msg_cb);
		if (err) {
			LOG_ERR("msg cb register failed (%d)", err);
			return err;
		}
	}

	apdu_slots[idx]->priv = aw;

	err = usbd_register_class(&webusb_ctx, apdu_slots[idx]->name, USBD_SPEED_FS, 1);
	if (err) {
		LOG_ERR("register class failed (%d)", err);
		apdu_slots[idx]->priv = NULL;
		return err;
	}

	apdu_slots_used++;
	return 0;
}

int apdu_webusb_start(void)
{
	int err;

	usbd_device_set_code_triple(&webusb_ctx, USBD_SPEED_FS, 0, 0, 0);
	usbd_self_powered(&webusb_ctx, true);

	err = usbd_init(&webusb_ctx);
	if (err) {
		LOG_ERR("usbd_init failed (%d)", err);
		return err;
	}

	err = usbd_enable(&webusb_ctx);
	if (err) {
		LOG_ERR("usbd_enable failed (%d)", err);
		return err;
	}

	LOG_INF("WebUSB APDU bridge ready (%u interface(s))", (unsigned)apdu_slots_used);
	return 0;
}
