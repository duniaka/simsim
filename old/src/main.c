/* Entry point. Everything happens in the layers below:
 *   reader.c  — RST line + card-present GPIO
 *   spi.c     — oversample/drive the ISO 7816 I/O line via SPI slave + DMA
 *   iso7816.c — T=0 codec: waveform <-> bytes <-> command frames
 *   sim.c     — session state machine orchestrating the above (incl. the
 *               command -> reply stub, until real TPDU handling lands) */
#include <stdio.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/shell/shell.h>

#include "sim.h"
#include "bridge.h"
#include "apdu-webusb.h"

int main(void) {
	get_spi_bitbang_interface(interface);
	usart_spi_bitbang_interface_init();
	usart_spi_bitbang_processor_init(
		interface,
		register_receive_spi_sample,
		send_spi_sample
	);

	iso7816_processor_init(register_receive_apdu, send_apdu);

	printf("Card simulator ready\n");
	while (1)
		sim_step();
}


/* Shell commands for bench bring-up; handlers live in commands.c. */
int cmd_card_insert(const struct shell *sh, size_t argc, char **argv);
int cmd_card_remove(const struct shell *sh, size_t argc, char **argv);
int cmd_send_atr(const struct shell *sh, size_t argc, char **argv);

SHELL_CMD_REGISTER(card_insert, NULL, "Assert card-present (pull PA7 low)", cmd_card_insert);
SHELL_CMD_REGISTER(card_remove, NULL, "Deassert card-present (release PA7)", cmd_card_remove);
SHELL_CMD_REGISTER(send_atr,    NULL, "Force send ATR now",                  cmd_send_atr);
