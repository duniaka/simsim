/* Shell command: card_switch — toggle PA7 (card-present) between floating
 * (high-Z input) and driven to GND (output low). Prints the new state. */

#include <zephyr/shell/shell.h>
#include <zephyr/drivers/gpio.h>

static const struct gpio_dt_spec pres =
	GPIO_DT_SPEC_GET(DT_NODELABEL(card_pres_pin), gpios);

static bool grounded; /* false = floating, true = GND */

static int cmd_card_switch(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	grounded = !grounded;
	if (grounded) {
		/* pin is ACTIVE_LOW in DT, so ACTIVE == physical low == GND */
		gpio_pin_configure_dt(&pres, GPIO_OUTPUT_ACTIVE);
	} else {
		gpio_pin_configure_dt(&pres, GPIO_INPUT);
	}

	shell_print(sh, "card switched %s", grounded ? "gnd" : "floating");
	return 0;
}

SHELL_CMD_REGISTER(card_switch, NULL,
		   "toggle PA7 card-present: floating <-> gnd", cmd_card_switch);
