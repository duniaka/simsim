#include <zephyr/drivers/gpio.h>
#include <zephyr/shell/shell.h>

#include "sim.h"

static const struct gpio_dt_spec card_pres_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(card_pres_pin), gpios);

static int cmd_card_insert(const struct shell *sh, size_t argc, char **argv)
{
	gpio_pin_configure_dt(&card_pres_pin, GPIO_OUTPUT_ACTIVE);
	shell_print(sh, "card inserted (PA7 low)");
	return 0;
}

static int cmd_card_remove(const struct shell *sh, size_t argc, char **argv)
{
	gpio_pin_configure_dt(&card_pres_pin, GPIO_INPUT);
	shell_print(sh, "card removed (PA7 floating)");
	return 0;
}

static int cmd_send_atr(const struct shell *sh, size_t argc, char **argv)
{
	sim_force_atr();
	shell_print(sh, "ATR queued");
	return 0;
}

SHELL_CMD_REGISTER(card_insert, NULL, "Assert card-present (pull PA7 low)", cmd_card_insert);
SHELL_CMD_REGISTER(card_remove, NULL, "Deassert card-present (release PA7)", cmd_card_remove);
SHELL_CMD_REGISTER(send_atr,    NULL, "Force send ATR now",                  cmd_send_atr);
