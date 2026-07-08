/* WebUSB APDU transport, folded from Zephyr's samples/subsys/usb/webusb into
 * two files so it drops into this app with a single apdu_webusb_init() call.
 *
 * A vendor-class interface exposes a bulk OUT + bulk IN endpoint. Each packet
 * the host writes is one command APDU; it's dispatched to the handler passed to
 * apdu_webusb_init() and the returned response APDU is sent back on IN.
 *
 * ponytail: full-speed only (STM32F411 OTG_FS has no HS), so no HS descriptor
 * set. ponytail: no MS OS 2.0 descriptor — WebUSB works as-is on macOS/Linux
 * Chrome; add msosv2 (see the upstream sample) if you need driverless Windows.
 * ponytail: no WebUSB BOS / landing-page URL — that autodiscovery banner is
 * flaky; connect from the page with navigator.usb.requestDevice() by VID/PID.
 */
#include "apdu-webusb.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(apdu_webusb, LOG_LEVEL_INF);

/* ---- device, strings, configuration ---------------------------------- */

/* VID/PID from Kconfig (APDU_WEBUSB_VID/PID) — see this app's Kconfig. */
USBD_DEVICE_DEFINE(webusb_ctx, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
		   CONFIG_APDU_WEBUSB_VID, CONFIG_APDU_WEBUSB_PID);

USBD_DESC_LANG_DEFINE(webusb_lang);
USBD_DESC_MANUFACTURER_DEFINE(webusb_mfr, "simsim");
USBD_DESC_PRODUCT_DEFINE(webusb_product, "APDU bridge");
USBD_DESC_CONFIG_DEFINE(webusb_cfg_desc, "APDU bridge config");

USBD_CONFIGURATION_DEFINE(webusb_fs_config, USB_SCD_SELF_POWERED, 100,
			  &webusb_cfg_desc);

/* ---- bulk APDU vendor function --------------------------------------- */

NET_BUF_POOL_FIXED_DEFINE(apdu_pool, 1, 0, sizeof(struct udc_buf_info), NULL);
UDC_STATIC_BUF_DEFINE(apdu_buf, 64);

/* Separate buffer for async device->host events so it never collides with the
 * command OUT/IN ping-pong. One event in flight at a time (evt_in_flight). */
NET_BUF_POOL_FIXED_DEFINE(evt_pool, 1, 0, sizeof(struct udc_buf_info), NULL);
UDC_STATIC_BUF_DEFINE(evt_buf, 64);
static atomic_t evt_in_flight;
static struct usbd_class_data *apdu_cdata;  /* set on enable, for async enqueue */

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

static atomic_t apdu_enabled;
static atomic_t blink_active;
static apdu_webusb_handler_t apdu_handler;  /* set by apdu_webusb_init */

static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static void blink_cb(struct k_timer *t)
{
	gpio_pin_toggle_dt(&led0);
}

K_TIMER_DEFINE(blink_timer, blink_cb, NULL);

static void usbd_msg_cb(struct usbd_context *const ctx,
			const struct usbd_msg *const msg)
{
	if (msg->type == USBD_MSG_SUSPEND ||
	    msg->type == USBD_MSG_VBUS_REMOVED) {
		atomic_clear_bit(&apdu_enabled, 0);
		atomic_clear_bit(&blink_active, 0);
		k_timer_stop(&blink_timer);
		gpio_pin_set_dt(&led0, 0);
	}
}

static struct net_buf *apdu_buf_alloc(uint8_t ep)
{
	struct net_buf *buf =
		net_buf_alloc_with_data(&apdu_pool, apdu_buf, 64U, K_NO_WAIT);

	if (!buf) {
		return NULL;
	}

	net_buf_reset(buf);
	udc_get_buf_info(buf)->ep = ep;
	return buf;
}

static int apdu_request(struct usbd_class_data *c_data, struct net_buf *buf, int err)
{
	struct usbd_context *ctx = usbd_class_get_ctx(c_data);
	struct udc_buf_info *bi = udc_get_buf_info(buf);

	if (net_buf_pool_get(buf->pool_id) == &evt_pool) {
		/* async event IN done -> free it and let the next event go */
		usbd_ep_buf_free(ctx, buf);
		atomic_clear_bit(&evt_in_flight, 0);
		return 0;
	}

	if (!atomic_get(&apdu_enabled) || err) {
		usbd_ep_buf_free(ctx, buf);
		return 0;
	}

	if (bi->ep == apdu_desc.in_ep.bEndpointAddress) {
		/* response delivered (greeting or reply) -> Chrome is reading.
		 * Start blink on first IN completion — that's the earliest point
		 * we know Chrome's readLoop is live. */
		if (!atomic_test_and_set_bit(&blink_active, 0)) {
			gpio_pin_set_dt(&led0, 1);
			k_timer_start(&blink_timer, K_MSEC(250), K_MSEC(250));
		}
		/* re-arm OUT for the next command */
		bi->ep = apdu_desc.out_ep.bEndpointAddress;
		net_buf_reset(buf);
	} else {
		/* one command APDU received -> answer it in place, send on IN.
		 * ponytail: one 64-byte packet = one APDU. Reassemble OUT
		 * (accumulate until a short packet) and split IN when an APDU
		 * exceeds the 64-byte endpoint. */
		uint8_t cmd[64];
		uint8_t resp[64];
		size_t clen = MIN(buf->len, sizeof cmd);

		memcpy(cmd, buf->data, clen);
		size_t rlen = apdu_handler ? apdu_handler(cmd, clen, resp, sizeof resp) : 0;
		LOG_INF("APDU %u -> %u bytes", (unsigned)clen, (unsigned)rlen);

		net_buf_reset(buf);
		net_buf_add_mem(buf, resp, MIN(rlen, sizeof resp));
		bi->ep = apdu_desc.in_ep.bEndpointAddress;
	}

	if (usbd_ep_enqueue(c_data, buf)) {
		LOG_ERR("enqueue failed");
		usbd_ep_buf_free(ctx, buf);
	}

	return 0;
}

static void apdu_enable(struct usbd_class_data *const c_data)
{
	struct net_buf *buf;
	uint8_t resp[64];
	size_t rlen;

	if (atomic_test_and_set_bit(&apdu_enabled, 0)) {
		return;
	}

	apdu_cdata = c_data;  /* remember for apdu_webusb_emit */
	gpio_pin_configure_dt(&led0, GPIO_OUTPUT_INACTIVE);

	/* Greet on connect: handler(clen=0) -> device greeting, pushed on IN;
	 * its IN-complete re-arms OUT (see apdu_request). No greeting -> arm OUT. */
	rlen = apdu_handler ? apdu_handler(NULL, 0, resp, sizeof resp) : 0;
	if (rlen) {
		buf = apdu_buf_alloc(apdu_desc.in_ep.bEndpointAddress);
		if (buf) {
			net_buf_add_mem(buf, resp, MIN(rlen, sizeof resp));
		}
	} else {
		buf = apdu_buf_alloc(apdu_desc.out_ep.bEndpointAddress);
	}
	if (!buf || usbd_ep_enqueue(c_data, buf)) {
		LOG_ERR("failed to arm endpoint");
	}
}

static void apdu_disable(struct usbd_class_data *const c_data)
{
	apdu_cdata = NULL;
	atomic_clear_bit(&evt_in_flight, 0);
	atomic_clear_bit(&apdu_enabled, 0);
	atomic_clear_bit(&blink_active, 0);
	k_timer_stop(&blink_timer);
	gpio_pin_set_dt(&led0, 0);
}

static void *apdu_get_desc(struct usbd_class_data *const c_data,
			   const enum usbd_speed speed)
{
	return apdu_fs_desc;
}

static int apdu_class_init(struct usbd_class_data *c_data)
{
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

int apdu_webusb_emit(const uint8_t *data, size_t len)
{
	if (!atomic_get(&apdu_enabled) || !apdu_cdata) {
		return -ENODEV;
	}
	/* ponytail: drop if the previous event hasn't drained (host detects the
	 * ID gap). Queue events if the card ever outruns the USB IN path. */
	if (atomic_test_and_set_bit(&evt_in_flight, 0)) {
		return -EBUSY;
	}

	struct net_buf *buf =
		net_buf_alloc_with_data(&evt_pool, evt_buf, 64U, K_NO_WAIT);
	if (!buf) {
		atomic_clear_bit(&evt_in_flight, 0);
		return -ENOMEM;
	}
	net_buf_reset(buf);
	udc_get_buf_info(buf)->ep = apdu_desc.in_ep.bEndpointAddress;
	/* ponytail: one 64-byte packet per event (matches the OUT/IN ceiling);
	 * split large APDU_REQUEST payloads when reassembly lands. */
	net_buf_add_mem(buf, data, MIN(len, 64U));

	if (usbd_ep_enqueue(apdu_cdata, buf)) {
		usbd_ep_buf_free(usbd_class_get_ctx(apdu_cdata), buf);
		atomic_clear_bit(&evt_in_flight, 0);
		return -EIO;
	}
	return 0;
}

/* ---- bring-up -------------------------------------------------------- */

int apdu_webusb_init(apdu_webusb_handler_t handler)
{
	int err;

	apdu_handler = handler;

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

	err = usbd_msg_register_cb(&webusb_ctx, usbd_msg_cb);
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
