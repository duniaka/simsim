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
 */
#include "apdu_webusb.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(apdu_webusb, LOG_LEVEL_INF);

/* ---- device, strings, configuration ---------------------------------- */

/* VID/PID/strings/power are all Kconfig (drivers/apdu-webusb/Kconfig) — no
 * app-specific value belongs hardcoded in this driver. */
USBD_DEVICE_DEFINE(webusb_ctx, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
		   CONFIG_APDU_WEBUSB_VID, CONFIG_APDU_WEBUSB_PID);

USBD_DESC_LANG_DEFINE(webusb_lang);
USBD_DESC_MANUFACTURER_DEFINE(webusb_mfr, CONFIG_APDU_WEBUSB_MANUFACTURER);
USBD_DESC_PRODUCT_DEFINE(webusb_product, CONFIG_APDU_WEBUSB_PRODUCT);
USBD_DESC_CONFIG_DEFINE(webusb_cfg_desc, CONFIG_APDU_WEBUSB_CONFIG_STRING);

USBD_CONFIGURATION_DEFINE(webusb_fs_config, USB_SCD_SELF_POWERED,
			  CONFIG_APDU_WEBUSB_MAX_POWER, &webusb_cfg_desc);

/* ---- bulk APDU vendor function --------------------------------------- */

struct apdu_desc {
	struct usb_if_descriptor if0;
	struct usb_ep_descriptor out_ep;
	struct usb_ep_descriptor in_ep;
	struct usb_desc_header nil_desc;
};

static struct apdu_desc apdu_desc = {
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

static const struct usb_desc_header *apdu_fs_desc[] = {
	(struct usb_desc_header *)&apdu_desc.if0,
	(struct usb_desc_header *)&apdu_desc.in_ep,
	(struct usb_desc_header *)&apdu_desc.out_ep,
	(struct usb_desc_header *)&apdu_desc.nil_desc,
};

/* Host frame reassembled by the OUT completion below, queued for
 * apdu_webusb_recv() to dequeue on the bridge thread. Depth 4 gives the
 * bridge thread headroom to fall behind by a few frames without the USB IRQ
 * side stalling. */
struct apdu_webusb_frame {
	uint16_t len;
	uint8_t data[APDU_WEBUSB_MAX_FRAME];
};

#define APDU_WEBUSB_RECV_DEPTH 4

K_MSGQ_DEFINE(apdu_recv_q, sizeof(struct apdu_webusb_frame), APDU_WEBUSB_RECV_DEPTH, 4);

static atomic_t usb_enabled;   /* interface enabled (see apdu_webusb_connected) */
static atomic_t tx_in_flight;  /* one apdu_webusb_send() in flight at a time */
static struct usbd_class_data *apdu_cdata;  /* set on enable, for send()/re-arm */

static void apdu_reset_state(void)
{
	apdu_cdata = NULL;
	atomic_clear_bit(&usb_enabled, 0);
	atomic_clear_bit(&tx_in_flight, 0);
}

static void apdu_usbd_msg_cb(struct usbd_context *const ctx,
			    const struct usbd_msg *const msg)
{
	ARG_UNUSED(ctx);

	/* Suspend/VBUS-removed do not always route through the class disable()
	 * callback below, so clear connection state here too. */
	if (msg->type == USBD_MSG_SUSPEND || msg->type == USBD_MSG_VBUS_REMOVED) {
		apdu_reset_state();
	}
}

/* Re-arm the OUT endpoint for the next host frame. */
static void apdu_arm_out(struct usbd_class_data *const c_data)
{
	struct net_buf *buf = usbd_ep_buf_alloc(c_data, apdu_desc.out_ep.bEndpointAddress,
						APDU_WEBUSB_MAX_FRAME);

	if (!buf || usbd_ep_enqueue(c_data, buf)) {
		LOG_ERR("failed to arm OUT endpoint");
		if (buf) {
			usbd_ep_buf_free(usbd_class_get_ctx(c_data), buf);
		}
	}
}

static int apdu_request(struct usbd_class_data *const c_data, struct net_buf *const buf, int err)
{
	struct usbd_context *ctx = usbd_class_get_ctx(c_data);
	struct udc_buf_info *bi = udc_get_buf_info(buf);

	if (bi->ep == apdu_desc.in_ep.bEndpointAddress) {
		/* our queued send just finished (or failed) -> ready for the next one */
		usbd_ep_buf_free(ctx, buf);
		atomic_clear_bit(&tx_in_flight, 0);
		return 0;
	}

	/* OUT completion: reassembled host frame, unless the transfer errored
	 * or the interface was torn down mid-flight. */
	if (!err && atomic_get(&usb_enabled)) {
		struct apdu_webusb_frame frame = {
			.len = MIN(buf->len, APDU_WEBUSB_MAX_FRAME),
		};

		memcpy(frame.data, buf->data, frame.len);
		if (k_msgq_put(&apdu_recv_q, &frame, K_NO_WAIT)) {
			LOG_WRN("recv queue full, dropping a host frame");
		}
	}
	usbd_ep_buf_free(ctx, buf);

	if (atomic_get(&usb_enabled)) {
		apdu_arm_out(c_data);
	}

	return 0;
}

static void apdu_enable(struct usbd_class_data *const c_data)
{
	if (atomic_test_and_set_bit(&usb_enabled, 0)) {
		return;
	}

	apdu_cdata = c_data;
	apdu_arm_out(c_data);
}

static void apdu_disable(struct usbd_class_data *const c_data)
{
	ARG_UNUSED(c_data);
	apdu_reset_state();
}

static void *apdu_get_desc(struct usbd_class_data *const c_data,
			   const enum usbd_speed speed)
{
	ARG_UNUSED(c_data);
	ARG_UNUSED(speed);
	return apdu_fs_desc;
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

USBD_DEFINE_CLASS(apdu_webusb, &apdu_api, NULL, NULL);

/* ---- public API -------------------------------------------------------- */

bool apdu_webusb_connected(void)
{
	return atomic_get(&usb_enabled) != 0;
}

size_t apdu_webusb_recv(uint8_t *buf, size_t cap)
{
	struct apdu_webusb_frame frame;
	size_t n;

	k_msgq_get(&apdu_recv_q, &frame, K_FOREVER);

	n = MIN(frame.len, cap);
	memcpy(buf, frame.data, n);
	return n;
}

int apdu_webusb_send(const uint8_t *frame, size_t len)
{
	struct net_buf *buf;
	size_t n;

	if (!atomic_get(&usb_enabled) || !apdu_cdata) {
		return -ENODEV;
	}

	if (atomic_test_and_set_bit(&tx_in_flight, 0)) {
		return -EBUSY;
	}

	n = MIN(len, APDU_WEBUSB_MAX_FRAME);
	buf = usbd_ep_buf_alloc(apdu_cdata, apdu_desc.in_ep.bEndpointAddress, n);
	if (!buf) {
		atomic_clear_bit(&tx_in_flight, 0);
		return -ENOMEM;
	}

	net_buf_add_mem(buf, frame, n);
	if (n % 64U == 0U) {
		/* exact multiple of the endpoint MPS: flag a ZLP so the host's
		 * read completes on this transfer instead of waiting for more */
		udc_ep_buf_set_zlp(buf);
	}

	if (usbd_ep_enqueue(apdu_cdata, buf)) {
		usbd_ep_buf_free(usbd_class_get_ctx(apdu_cdata), buf);
		atomic_clear_bit(&tx_in_flight, 0);
		return -EIO;
	}

	return 0;
}

/* ---- bring-up -------------------------------------------------------- */

int apdu_webusb_init(void)
{
	int err;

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

	err = usbd_register_class(&webusb_ctx, "apdu_webusb", USBD_SPEED_FS, 1);
	if (err) {
		LOG_ERR("register class failed (%d)", err);
		return err;
	}

	usbd_device_set_code_triple(&webusb_ctx, USBD_SPEED_FS, 0, 0, 0);
	usbd_self_powered(&webusb_ctx, true);

	err = usbd_msg_register_cb(&webusb_ctx, apdu_usbd_msg_cb);
	if (err) {
		LOG_ERR("msg cb register failed (%d)", err);
		return err;
	}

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

	LOG_INF("WebUSB APDU bridge ready");
	return 0;
}
