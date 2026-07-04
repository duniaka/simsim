/* Layer 0 — reader signals: RST line + card-present contact. */
#include <zephyr/drivers/gpio.h>
#include <stm32f4xx_ll_gpio.h>

#include "reader.h"

static const struct gpio_dt_spec rst_pin       = GPIO_DT_SPEC_GET(DT_NODELABEL(rst_pin), gpios);
static const struct gpio_dt_spec card_pres_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(card_pres_pin), gpios);
static struct gpio_callback      rst_cb;
static volatile bool             rst_event;

static void rst_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	/* debounce the 1.8V probe: only count edges where RST is genuinely high */
	if (LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_4))
		rst_event = true;
}

void reader_init(void)
{
	gpio_pin_configure_dt(&rst_pin, GPIO_INPUT);
	gpio_pin_interrupt_configure_dt(&rst_pin, GPIO_INT_EDGE_RISING);
	gpio_init_callback(&rst_cb, rst_isr, BIT(rst_pin.pin));
	gpio_add_callback(rst_pin.port, &rst_cb);

	gpio_pin_configure_dt(&card_pres_pin, GPIO_INPUT);
}

bool reader_rst_pending(void) { return rst_event; }
void reader_rst_ack(void)     { rst_event = false; }
bool reader_rst_is_high(void) { return LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_4); }
