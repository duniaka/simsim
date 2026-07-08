/* PA0 button -> PA7 card-present line (—). The button shorts PA0 to GND when
 * pressed (idle high via internal pull-up otherwise). PA7 mirrors that: driven
 * to GND by default, released to floating (high-Z) while the button is held. */

#include "card_presence.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(card_presence, LOG_LEVEL_INF);

static const struct gpio_dt_spec pres =
	GPIO_DT_SPEC_GET(DT_NODELABEL(card_pres_pin), gpios);
static const struct gpio_dt_spec btn =
	GPIO_DT_SPEC_GET(DT_NODELABEL(card_btn_pin), gpios);

static struct gpio_callback btn_cb;

static void apply(bool pressed)
{
	if (pressed) {
		gpio_pin_configure_dt(&pres, GPIO_INPUT); /* release PA7: floating */
	} else {
		/* pin is ACTIVE_LOW in DT, so ACTIVE == physical low == GND */
		gpio_pin_configure_dt(&pres, GPIO_OUTPUT_ACTIVE);
	}
}

static void btn_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	bool pressed = gpio_pin_get_dt(&btn) > 0;

	LOG_INF("button %s -> pres %s", pressed ? "pressed" : "released",
		pressed ? "floating" : "gnd");
	apply(pressed);
}

void card_presence_init(void)
{
	int ret;

	/* Pull explicitly at configure time (like rst_spec's GPIO_PULL_DOWN in
	 * iso7816_session.c) rather than trusting a DT-encoded pull flag — the
	 * button has no external pull, so this is load-bearing for the idle-high
	 * (released) read. */
	ret = gpio_pin_configure_dt(&btn, GPIO_INPUT | GPIO_PULL_UP);
	if (ret) {
		LOG_ERR("card_btn configure failed (%d)", ret);
	}

	ret = gpio_pin_interrupt_configure_dt(&btn, GPIO_INT_EDGE_BOTH);
	if (ret) {
		LOG_ERR("card_btn interrupt configure failed (%d)", ret);
	}

	gpio_init_callback(&btn_cb, btn_isr, BIT(btn.pin));
	ret = gpio_add_callback(btn.port, &btn_cb);
	if (ret) {
		LOG_ERR("card_btn add_callback failed (%d)", ret);
	}

	bool pressed = gpio_pin_get_dt(&btn) > 0;

	LOG_INF("card_presence init: button reads %s -> pres %s",
		pressed ? "pressed" : "released", pressed ? "floating" : "gnd");
	apply(pressed); /* sync PA7 to whatever the button reads at boot */
}
