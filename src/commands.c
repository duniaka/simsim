#include <zephyr/drivers/gpio.h>
#include <zephyr/shell/shell.h>

#include "sim.h"

static const struct gpio_dt_spec card_pres_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(card_pres_pin), gpios);

/* Shell command handlers; registered in main.c via SHELL_CMD_REGISTER. */
int cmd_card_insert(const struct shell *sh, size_t argc, char **argv)
{
	gpio_pin_configure_dt(&card_pres_pin, GPIO_OUTPUT_ACTIVE);
	shell_print(sh, "card inserted (PA7 low)");
	return 0;
}

int cmd_card_remove(const struct shell *sh, size_t argc, char **argv)
{
	gpio_pin_configure_dt(&card_pres_pin, GPIO_INPUT);
	shell_print(sh, "card removed (PA7 floating)");
	return 0;
}

int cmd_send_atr(const struct shell *sh, size_t argc, char **argv)
{
	sim_force_atr();
	shell_print(sh, "ATR queued");
	return 0;
}
